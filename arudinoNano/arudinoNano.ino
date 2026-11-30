#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

/*
  Standalone test for one servo plugged into PCA9685 channel 0.

  Mechanically disconnected means the servo's three-wire plug stays connected
  to the driver, and its output shaft is free to rotate. Remove the horn
  (the plastic or metal arm screwed to the shaft) and any linkage. Secure
  the servo body on the bench so it does not twist as the shaft turns.

  1. Power the Nano with a USB-C data cable and connect its A4 (SDA) and
     A5 (SCL) to the PCA9685. Connect Nano 5V to driver VCC and share GND.
  2. Feed the external 5V supply into the driver's V+ and GND terminals.
     VCC powers the driver logic. V+ supplies the servo's motor current.
  3. Upload with Arduino IDE. Open Serial Monitor at 115200 baud, then
     press RESET to see the test from the beginning. The shaft can move
     as soon as the sketch starts, including immediately after upload.
*/
// I2C address with the PCA9685 address jumpers in their default state.
constexpr uint8_t DRIVER_ADDRESS = 0x40;
constexpr uint8_t SERVO_CHANNEL = 0;
constexpr uint16_t SERVO_FREQUENCY_HZ = 50;
constexpr unsigned long SETTLE_MS = 700;

// At 50 Hz, one period is 20,000 microseconds (approximately 4.88 us per tick).
// Stay near the nominal 1,500 us center to avoid sweeping into an end stop.
constexpr uint16_t TEST_TICKS[] = {307, 287, 327, 307};

Adafruit_PWMServoDriver driver(DRIVER_ADDRESS);

void setup() {
  Serial.begin(115200);
  // Check that the driver responds on I2C before commanding any movement.
  if (!driver.begin()) {
    Serial.println(F("PCA9685 not found. Check SDA, SCL, VCC, GND, and address."));
    return;
  }

  driver.setPWMFreq(SERVO_FREQUENCY_HZ);
  Serial.println(F("Channel 0: center, small move each way, then center."));
  for (uint16_t ticks : TEST_TICKS) {
    Serial.print(F("Pulse ticks: "));
    Serial.println(ticks);
    // Start each pulse at tick 0 and end it at ticks. Pulse length sets the
    // position. The delay gives the servo time to reach it before the next step.
    driver.setPWM(SERVO_CHANNEL, 0, ticks);
    delay(SETTLE_MS);
  }

  // 4096 in the off slot stops the control pulses. Servo power is still on.
  driver.setPWM(SERVO_CHANNEL, 0, 4096);
  Serial.println(F("Bench test complete. Press Nano RESET to repeat."));
}

void loop() {
  // Run the test once per reset.
}
