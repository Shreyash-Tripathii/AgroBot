// 3x HC-SR04 on an ESP32-C3, readings sent over its native USB serial port (/dev/ttyACM* on the Pi).
// One line per cycle (~11 Hz): $US,<seq>,<mm1>,<mm2>,<mm3>*<XOR of the chars between $ and *, hex>
// -1 = no echo. Boot messages don't start with "$US" and fail the checksum.
#include <Arduino.h>

constexpr uint8_t TRIG_PIN[3] = {0, 5, 3};     // s1, s2, s3
constexpr uint8_t ECHO_PIN[3] = {1, 6, 4};     // through the 2.2k / 4.7k divider
constexpr uint32_t SLOT_MS = 30;               // one sensor at a time, so they don't hear each other
constexpr uint32_t ECHO_TIMEOUT_US = 25000;    // ~4.3 m

int readMm(int i) {
  digitalWrite(TRIG_PIN[i], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN[i], LOW);
  uint32_t us = pulseIn(ECHO_PIN[i], HIGH, ECHO_TIMEOUT_US);
  return us ? int(us * 343 / 2000) : -1;       // 343 m/s (20 C), there and back
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);                    // never stall the sensor loop when nobody is reading
  for (int i = 0; i < 3; i++) {
    pinMode(TRIG_PIN[i], OUTPUT);
    digitalWrite(TRIG_PIN[i], LOW);
    pinMode(ECHO_PIN[i], INPUT_PULLDOWN);      // unconnected sensor reads -1, not noise
  }
}

void loop() {
  static uint32_t seq = 0;
  int mm[3];
  for (int i = 0; i < 3; i++) {
    uint32_t start = millis();
    mm[i] = readMm(i);
    while (millis() - start < SLOT_MS) delay(1);
  }
  char body[48];
  snprintf(body, sizeof body, "US,%lu,%d,%d,%d", (unsigned long)seq++, mm[0], mm[1], mm[2]);
  uint8_t cs = 0;
  for (const char *p = body; *p; ++p) cs ^= *p;
  Serial.printf("$%s*%02X\r\n", body, cs);
}
