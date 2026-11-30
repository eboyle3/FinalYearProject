#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_TMP117.h>

TMP117 sensor; // Default I2C address 0x48

// Switch P7.0 (SDA) and P7.1 (SCL) to Secondary Peripheral Mode (eUSCI_B2)
void enableP7_I2C() {
  // Set P7.0 (BIT0) and P7.1 (BIT1) to Secondary Module Function (SEL1 = 1, SEL0 = 0)
  P7SEL0 &= ~(BIT0 | BIT1);
  P7SEL1 |=  (BIT0 | BIT1);

  // Unlock GPIO pins from power-on high-impedance mode
  PM5CTL0 &= ~LOCKLPM5;
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // 1. Initialize the eUSCI_B2 I2C peripheral
  Wire.setModule(0);
  Wire.begin();

  // 2. Force P7.0 and P7.1 into eUSCI_B2 I2C mode
  enableP7_I2C();

  // Verify register state (P7SEL1 should print 11 in binary)
  Serial.print("P7SEL0: "); Serial.println(P7SEL0, BIN);
  Serial.print("P7SEL1: "); Serial.println(P7SEL1, BIN);

  // 3. Initialize the SparkFun TMP117
  if (sensor.begin() == false) {
    Serial.println("TMP117 not detected. Check wiring or I2C address!");
    while (1);
  }

  Serial.println("TMP117 initialized successfully!");
}

void loop() {
  if (sensor.dataReady()) {
    Serial.print("Temperature: ");
    Serial.print(sensor.readTempC(), 4);
    Serial.print(" °C  |  ");
    Serial.print(sensor.readTempF(), 4);
    Serial.println(" °F");
  }
  delay(500);
}