#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

constexpr uint8_t PAN_CHANNEL = 0;
constexpr uint8_t TILT_CHANNEL = 1;
constexpr uint8_t PRESS_CHANNEL = 2;
constexpr uint8_t DRIVER_ADDRESS = 0x40;
constexpr uint16_t SERVO_FREQUENCY_HZ = 50;
// Start with the pulse range exercised by the bench sketch. Calibrate the
// mounted axes around their neutral positions before widening either range.
constexpr int CENTER_TICKS = 307;
constexpr int PAN_MIN = 287;
constexpr int PAN_MAX = 327;
constexpr int TILT_MIN = 287;
constexpr int TILT_MAX = 327;
constexpr long MAX_STEP = 3;
// Hard limits for the SAFE pose sent by Python (matches SAFE_LIMITS in config.py).
// Wider than the aiming range so the turret can point down at the floor.
constexpr long SAFE_LIMIT_MIN = 205;
constexpr long SAFE_LIMIT_MAX = 410;
// The default stroke goes toward 327, opposite the first move of the bench sweep.
constexpr uint16_t PRESS_HOME_TICKS = 307;
constexpr uint16_t PRESS_TRAVEL_TICKS = 20;
constexpr unsigned long PRESS_STEP_MS = 35;
constexpr unsigned long PRESS_HOME_MS = 350;
constexpr unsigned long PRESS_HOLD_MS = 450;
constexpr unsigned long PRESS_RETRACT_MS = 450;

enum class PressPhase : uint8_t { Idle, Homing, Extending, Holding, Retracting };

Adafruit_PWMServoDriver driver(DRIVER_ADDRESS);
bool driverReady = false;
int panTicks = CENTER_TICKS;
int tiltTicks = CENTER_TICKS;
char command[24];
uint8_t commandLength = 0;
bool overflowed = false;
PressPhase pressPhase = PressPhase::Idle;
uint16_t pressTicks = PRESS_HOME_TICKS;
int pressPosition = PRESS_HOME_TICKS;
unsigned long pressPhaseStarted = 0;
bool pressFailed = false;
bool pressCancelled = false;

void reportDriverError() {
  Serial.print(F("DRIVER_ERROR PCA9685 at 0x"));
  Serial.print(DRIVER_ADDRESS, HEX);
  Serial.print(F(" did not respond"));
  if (!digitalRead(SDA) || !digitalRead(SCL)) {
    Serial.print(F(". Low I2C lines"));
    if (!digitalRead(SDA)) {
      Serial.print(F(" SDA"));
    }
    if (!digitalRead(SCL)) {
      Serial.print(F(" SCL"));
    }
  } else {
    Serial.print(F(". PCA9685 address scan"));
    bool found = false;
    Wire.clearWireTimeoutFlag();
    for (uint8_t address = 0x40; address <= 0x77; address++) {
      Wire.beginTransmission(address);
      if (Wire.endTransmission() == 0) {
        Serial.print(F(" 0x"));
        Serial.print(address, HEX);
        found = true;
      }
      if (Wire.getWireTimeoutFlag()) {
        Wire.clearWireTimeoutFlag();
        Serial.print(F(" timed out"));
        Serial.println();
        return;
      }
    }
    if (!found) {
      Serial.print(F(" found no devices"));
    }
  }
  Serial.println();
}

bool setAxis(uint8_t channel, int &position, int target) {
  if (position == target) {
    return true;
  }
  if (driver.setPWM(channel, 0, target) != 0) {
    return false;
  }
  position = target;
  return true;
}

int savedAxisPosition(uint8_t channel, int minimum, int maximum) {
  const uint16_t ticks = driver.getPWM(channel, true);
  if (driver.getPWM(channel) == 0 && ticks >= minimum && ticks <= maximum) {
    return ticks;
  }
  return CENTER_TICKS;
}

void reportPosition() {
  Serial.print(F("POS "));
  Serial.print(panTicks);
  Serial.print(' ');
  Serial.println(tiltTicks);
}

void startPress(uint16_t target) {
  pressPosition = savedAxisPosition(PRESS_CHANNEL, PRESS_HOME_TICKS - PRESS_TRAVEL_TICKS,
                                    PRESS_HOME_TICKS + PRESS_TRAVEL_TICKS);
  if (driver.setPWM(PRESS_CHANNEL, 0, pressPosition) != 0) {
    driverReady = false;
    Serial.println(F("PRESS_ERROR HOME"));
    return;
  }
  pressTicks = target;
  pressFailed = pressCancelled = false;
  pressPhaseStarted = millis();
  pressPhase = PressPhase::Homing;
  Serial.println(F("PRESS_STARTED"));
}

void retractPress(bool failed) {
  pressFailed |= failed;
  pressPhaseStarted = millis();
  pressPhase = PressPhase::Retracting;
}

void servicePress() {
  if (pressPhase == PressPhase::Idle) {
    return;
  }
  const unsigned long elapsed = millis() - pressPhaseStarted;
  if (pressPhase == PressPhase::Holding) {
    if (elapsed >= PRESS_HOLD_MS) {
      retractPress(false);
    }
    return;
  }

  const int target = pressPhase == PressPhase::Extending ? pressTicks : PRESS_HOME_TICKS;
  if (pressPosition != target) {
    if (elapsed < PRESS_STEP_MS) {
      return;
    }
    const int next = pressPosition + (pressPosition < target ? 1 : -1);
    if (setAxis(PRESS_CHANNEL, pressPosition, next)) {
      pressPhaseStarted = millis();
    } else if (pressPhase == PressPhase::Retracting) {
      pressPhase = PressPhase::Idle;
      driverReady = false;
      Serial.println(F("PRESS_ERROR RETRACT"));
    } else {
      retractPress(true);
    }
    return;
  }

  if (pressPhase == PressPhase::Homing && elapsed >= PRESS_HOME_MS) {
    pressPhaseStarted = millis();
    pressPhase = PressPhase::Extending;
  } else if (pressPhase == PressPhase::Extending) {
    pressPhaseStarted = millis();
    pressPhase = PressPhase::Holding;
  } else if (pressPhase == PressPhase::Retracting && elapsed >= PRESS_RETRACT_MS) {
    pressPhase = PressPhase::Idle;
    if (pressFailed) {
      Serial.println(F("PRESS_ERROR MOTION"));
    } else {
      Serial.println(pressCancelled ? F("PRESS_CANCELLED") : F("PRESS_DONE"));
    }
  }
}

// Parse "<a> <b>" with both values inside [minimum, maximum].
bool parsePair(const char *start, long &a, long &b, long minimum, long maximum) {
  char *end;
  a = strtol(start, &end, 10);
  if (end == start || *end != ' ') {
    return false;
  }
  const char *second = end + 1;
  b = strtol(second, &end, 10);
  return end != second && *end == '\0' && a >= minimum && a <= maximum && b >= minimum && b <= maximum;
}

// SAFE <pan> <tilt>: abandon any press, pull the trigger servo home at once,
// and point the turret at the floor. Accepted even while a press is running.
void handleSafe() {
  long pan, tilt;
  if (!parsePair(command + 5, pan, tilt, SAFE_LIMIT_MIN, SAFE_LIMIT_MAX)) {
    Serial.println(F("BAD_COMMAND"));
    return;
  }
  if (!driverReady) {
    Serial.println(F("DRIVER_ERROR"));
    return;
  }
  pressPhase = PressPhase::Idle;
  pressFailed = pressCancelled = false;
  bool ok = driver.setPWM(PRESS_CHANNEL, 0, PRESS_HOME_TICKS) == 0;
  if (ok) {
    pressPosition = PRESS_HOME_TICKS;
  }
  ok = setAxis(PAN_CHANNEL, panTicks, pan) && ok;
  ok = setAxis(TILT_CHANNEL, tiltTicks, tilt) && ok;
  if (!ok) {
    driverReady = false;
    Serial.println(F("DRIVER_ERROR"));
    return;
  }
  Serial.println(F("SAFE_OK"));
}

void handleCommand() {
  if (strncmp(command, "SAFE ", 5) == 0) {
    handleSafe();
    return;
  }
  if (strcmp(command, "ABORT_PRESS") == 0) {
    if (pressPhase == PressPhase::Homing || pressPhase == PressPhase::Extending ||
        pressPhase == PressPhase::Holding) {
      pressCancelled = true;
      retractPress(false);
    }
    return;
  }
  if (pressPhase != PressPhase::Idle) {
    Serial.println(F("BUSY"));
    return;
  }
  if (strcmp(command, "?") == 0) {
    if (!driverReady && driver.begin()) {
      driver.setPWMFreq(SERVO_FREQUENCY_HZ);
      panTicks = savedAxisPosition(PAN_CHANNEL, PAN_MIN, PAN_MAX);
      tiltTicks = savedAxisPosition(TILT_CHANNEL, TILT_MIN, TILT_MAX);
      driverReady = true;
    }
    if (driverReady) {
      Serial.println(F("PAN_TILT_READY 5"));
    } else {
      reportDriverError();
    }
    return;
  }
  if (!driverReady) {
    Serial.println(F("DRIVER_ERROR"));
    return;
  }
  if (strcmp(command, "POS") == 0) {
    reportPosition();
    return;
  }
  // HOME: leave the safe pose for the center of the aiming range.
  if (strcmp(command, "HOME") == 0) {
    if (!setAxis(PAN_CHANNEL, panTicks, CENTER_TICKS) || !setAxis(TILT_CHANNEL, tiltTicks, CENTER_TICKS)) {
      driverReady = false;
      Serial.println(F("DRIVER_ERROR"));
      return;
    }
    reportPosition();
    return;
  }
  if (strcmp(command, "PRESS +") == 0) {
    startPress(PRESS_HOME_TICKS + PRESS_TRAVEL_TICKS);
    return;
  }
  if (strcmp(command, "PRESS -") == 0) {
    startPress(PRESS_HOME_TICKS - PRESS_TRAVEL_TICKS);
    return;
  }
  if (strncmp(command, "STEP ", 5) != 0) {
    Serial.println(F("BAD_COMMAND"));
    return;
  }

  long pan, tilt;
  if (!parsePair(command + 5, pan, tilt, -MAX_STEP, MAX_STEP)) {
    Serial.println(F("BAD_COMMAND"));
    return;
  }

  const int requestedPan = panTicks + pan;
  const int requestedTilt = tiltTicks + tilt;
  const int nextPan = constrain(requestedPan, PAN_MIN, PAN_MAX);
  const int nextTilt = constrain(requestedTilt, TILT_MIN, TILT_MAX);
  if (!setAxis(PAN_CHANNEL, panTicks, nextPan) || !setAxis(TILT_CHANNEL, tiltTicks, nextTilt)) {
    driverReady = false;
    Serial.println(F("DRIVER_ERROR"));
    return;
  }

  reportPosition();
}


void setup() {
  Serial.begin(115200);
  Wire.setWireTimeout(25000, true);
}


void loop() {
  servicePress();
  while (Serial.available()) {
    const char input = Serial.read();
    if (input == '\n') {
      if (overflowed) {
        Serial.println(F("BAD_COMMAND"));
      } else if (commandLength) {
        command[commandLength] = '\0';
        handleCommand();
      }
      commandLength = 0;
      overflowed = false;
    } else if (input != '\r') {
      if (commandLength < sizeof(command) - 1) {
        command[commandLength++] = input;
      } else {
        overflowed = true;
      }
    }
  }
}
