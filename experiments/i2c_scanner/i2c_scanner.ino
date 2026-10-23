// i2c_scanner.ino
//
// First thing to run on a fresh board. Scans the I2C bus on the ESP32's
// default pins and prints every address that answers.
//
// The BNO085 should show up at 0x4A (ADO/SA0 low) or 0x4B (ADO/SA0 high).
// If nothing shows up, the problem is wiring or power, not code.

#include <Wire.h>

const int SDA_PIN = 21;
const int SCL_PIN = 22;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(SDA_PIN, SCL_PIN);
  Serial.println("I2C scanner ready (SDA=21, SCL=22)");
}

void loop() {
  int found = 0;
  Serial.println("Scanning...");

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();

    if (err == 0) {
      Serial.print("  device at 0x");
      if (addr < 16) Serial.print("0");
      Serial.print(addr, HEX);
      if (addr == 0x4A || addr == 0x4B) Serial.print("  <- BNO08x");
      Serial.println();
      found++;
    }
  }

  if (found == 0) {
    Serial.println("  nothing found: check 3V3, GND, SDA, SCL");
  }
  Serial.println();
  delay(3000);
}
