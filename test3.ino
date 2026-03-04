#include <Wire.h>

void setup() {
  Serial.begin(115200);
  while (!Serial) {;}
  Serial.println("\n=== I2C Scanner for Raspberry Pi Pico ===");

  // 指定你使用的 I²C 腳位
  Wire.setSDA(21);
  Wire.setSCL(20);
  Wire.begin();
  Wire.setClock(100000); // 100kHz 比較穩

  Serial.println("Scanning I2C bus on GP21 (SDA), GP20 (SCL)...");
}

void loop() {
  byte error, address;
  int nDevices = 0;

  for (address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("✅ I2C device found at address 0x");
      if (address < 16)
        Serial.print("0");
      Serial.print(address, HEX);
      Serial.println();

      nDevices++;
    } else if (error == 4) {
      Serial.print("⚠️ Unknown error at address 0x");
      if (address < 16)
        Serial.print("0");
      Serial.println(address, HEX);
    }
  }

  if (nDevices == 0)
    Serial.println("❌ No I2C devices found. Check wiring and power!");
  else
    Serial.println("Scan done.\n");

  delay(3000); // 每 3 秒重新掃一次
}
