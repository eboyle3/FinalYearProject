#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_TMP117.h>

TMP117 sensor; // Default I2C address 0x48


void setup()
{
  Serial.begin(115200);
  delay(500);

  // 1. Select and initialize eUSCI_B1 (P5.0 = SDA, P5.1 = SCL)
  Wire.setModule(1);
  Wire.begin();

  // Optional verification: P5SEL0 should print 11 (binary) and UCB1CTLW0 should end in 0
  Serial.print("P5SEL0: "); Serial.println(P5SEL0, BIN);
  Serial.print("UCB1CTLW0: 0x"); Serial.println(UCB1CTLW0, HEX);

  // Initialize the SparkFun TMP117 on the active Wire bus
  if (sensor.begin() == false)
  {
    Serial.println("TMP117 not detected on P5.0/P5.1. Check wiring or I2C address!");
    while (1);
  }

  Serial.println("TMP117 initialized successfully on P5.0 / P5.1!");
}

void loop()
{
  if (sensor.dataReady())
  {
    Serial.print("Temperature: ");
    Serial.print(sensor.readTempC(), 4);
    Serial.print(" °C  |  ");
    Serial.print(sensor.readTempF(), 4);
    Serial.println(" °F");
  }
  delay(500);
}