#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

/*
  Standalone test for three unloaded bench servos on PCA9685 channels 0, 1, and 2.

  Mechanically disconnected means the servo's three-wire plug stays connected
  to the driver, and its output shaft is free to rotate. Remove the horn
  (the plastic or metal arm screwed to the shaft) and any linkage. Secure
  the servo body on the bench so it does not twist as the shaft turns.

  1. Power the Nano with a USB-C data cable and connect its A4 (SDA) and
     A5 (SCL) to the PCA9685. Connect Nano 5V to driver VCC and share GND.
  2. Feed the external 5V supply into the driver's V+ and GND terminals.
     VCC powers the driver logic. V+ supplies the servo's motor current.
  3. Open Serial Monitor at 115200 baud. The three channels run in
     sequence at startup. Press the Nano's RESET button to repeat.
*/
// I2C address with the PCA9685 address jumpers in their default state.
constexpr uint8_t DRIVER_ADDRESS = 0x40;
constexpr uint8_t TEST_CHANNELS[] = {0, 1, 2};
constexpr uint16_t SERVO_FREQUENCY_HZ = 50;
constexpr unsigned long SETTLE_MS = 700;

// At 50 Hz, one period is 20,000 microseconds (approximately 4.88 us per tick).
// Stay near the nominal 1,500 us center to avoid sweeping into an end stop.
constexpr uint16_t TEST_TICKS[] = {307, 287, 327, 307};

Adafruit_PWMServoDriver driver(DRIVER_ADDRESS);

void setup() {
  Serial.begin(115200);
  // Give Serial Monitor time to reconnect after a reset.
  delay(750);
  Serial.println(F("Started. Checking PCA9685 at I2C address 0x40."));
  Serial.flush();

  // Recover if a wiring issue holds the I2C bus low.
  Wire.setWireTimeout(25000, true);
  // Check that the driver responds on I2C before commanding any movement.
  if (!driver.begin()) {
    Serial.println(F("PCA9685 not found. Check SDA, SCL, VCC, GND, and address."));
    return;
  }

  driver.setPWMFreq(SERVO_FREQUENCY_HZ);
  for (uint8_t channel : TEST_CHANNELS) {
    Serial.print(F("Testing channel "));
    Serial.println(channel);

    for (uint16_t ticks : TEST_TICKS) {
      if (driver.setPWM(channel, 0, ticks) != 0) {
        Serial.println(F("I2C write failed. Stopping the test."));
        driver.setPWM(channel, 0, 4096);
        return;
      }
      Serial.print(F("  Pulse written (ticks): "));
      Serial.println(ticks);
      delay(SETTLE_MS);
    }

    // Stop pulses on this channel before starting the next servo.
    if (driver.setPWM(channel, 0, 4096) != 0) {
      Serial.println(F("Could not stop pulses over I2C. Switch off servo power."));
      return;
    }
    Serial.print(F("Finished channel "));
    Serial.println(channel);
  }

  Serial.println(F("Bench test complete. Press Nano RESET to repeat."));
}

void loop() {
  // Run once per power-up or reset.
}
