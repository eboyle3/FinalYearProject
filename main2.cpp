#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_TMP117.h>

TMP117 sensor; // Default I2C address 0x48 on default Wire (P7.0 / P7.1)

void setup() {
  Serial.begin(115200);
  delay(500); // Give Serial and sensor power rails time to stabilize

  // 1. Initialize default I2C (mapped to P7.0 SDA & P7.1 SCL in pins_energia.h)
  Wire.begin();

  // 2. Initialize the TMP117 using the default Wire bus
  if (sensor.begin() == false) {
    Serial.println("TMP117 not detected. Check wiring or I2C address!");
    while (1);
  }

  Serial.println("TMP117 initialized on P7.0 / P7.1!");
}

void loop() {
  if (sensor.dataReady()) {
    Serial.print("Temp: ");
    Serial.print(sensor.readTempC(), 4);
    Serial.println(" °C");
  }
  delay(500);
}