// USB-only diagnostic. Send ? at 115200 baud for a status reply.
// The Nano's built-in LED and serial heartbeat run while waiting for requests.
constexpr unsigned long HEARTBEAT_MS = 1200;
constexpr unsigned long BLINK_MS = 150;

unsigned long lastHeartbeat = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  // Check for requests even during an LED blink.
  if (Serial.read() == '?') {
    Serial.println(F("NANO_STATUS_OK"));
  }

  const unsigned long now = millis();
  if (now - lastHeartbeat >= HEARTBEAT_MS) {
    lastHeartbeat = now;
    Serial.print(F("NANO_SERIAL_OK "));
    Serial.println(now);
  }
  digitalWrite(LED_BUILTIN, (now - lastHeartbeat < BLINK_MS) ? HIGH : LOW);
}
