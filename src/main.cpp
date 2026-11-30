#include <Arduino.h>
#include <SparkFun_TMP117.h>
#include <Wire.h>

#define SDA_PIN P5_0            // SDA pin connected to P5.0
#define SCL_PIN P5_1            // SCL pin connected to P5.1
#define TMP_INT_PIN P6_2        // TMP117 interrupt pin connected to P6.2
#define BUZZER_PIN P8_1         // Buzzer pin connected to 8.1
#define TH_H 25.0               // High temperature threshold in Celsius
#define TH_L 20.0               // Low temperature threshold in Celsius
#define TEMP_BUFFER_SIZE 5      // Number of previous temperature readings to store

double temperatureC;
double tempBuffer[TEMP_BUFFER_SIZE];
volatile bool alertTriggered = false; // Must be volatile when modified in an ISR
bool sensorReady;

TMP117 sensor;

void alert();                   // Interrupt service routine for TMP117 alert pin.
void readTemperature();         // Function to read and print the temperature from the TMP117.
void handleAlertSequence();     // Function to handle the alert sequence when the TMP117 triggers an alert.
void clearAlertLatch();         // Function to clear the alert latch.

/*
============================
====== Setup Function ======
============================
*/
void setup()
{
  Serial.begin(9600);
  Serial.println("TMP117 Temperature Sensor Test beginning...");
  
  // Select and initialize eUSCI_B1 (P7.0 = SDA, P7.1 = SCL).
  // Wire.setModule(0);
  // Select and initialize eUSCI_B1 (P5.0 = SDA, P5.1 = SCL).
  Wire.setModule(1);
  Wire.begin();

  sensorReady = sensor.begin();
  if (!sensorReady)
  {
    Serial.println("Sensor not found.");
    while (1);
  }

  sensor.setAlertFunctionMode(0); // 0 = alert mode; 1 = therm mode.
  sensor.setHighLimit(TH_H);      // Set high limit to 25.0 °C.
  sensor.setLowLimit(TH_L);       // Set low limit to 20.0 °C.

  // Clear any existing alert flags before enabling the MSP430 interrupt.
  sensor.getHighLowAlert();

  pinMode(TMP_INT_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Attach interrupt to the TMP117 alert pin.
  attachInterrupt(digitalPinToInterrupt(TMP_INT_PIN), alert, FALLING);

  Serial.println("Setup complete. Ready to monitor temperature...");
}

/*
================================
====== Main Loop Function ======
================================
*/
void loop()
{
  readTemperature();
  
  if (alertTriggered)// Check if the ISR flagged an alert.
  {
    alertTriggered = false;
    handleAlertSequence();
  }
  delay(1000);
}

/*
==================================
====== Function Definitions ======
==================================
*/
void readTemperature()
{
  temperatureC = sensor.readTempC();
  Serial.print("Temperature: ");
  Serial.print(temperatureC, 4);
  Serial.println("°C");
}

void handleAlertSequence()
{
  for (int i = 0; i < 200; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(5);
    digitalWrite(BUZZER_PIN, LOW);
    delay(5);
  }
  clearAlertLatch();
  Serial.println("Alert sequence completed.");
}

void clearAlertLatch()
{
  sensor.getHighLowAlert();
  pinMode(TMP_INT_PIN, INPUT_PULLUP);
  digitalWrite(TMP_INT_PIN, HIGH);
}

void alert()
{
  alertTriggered = true;
}

template <typename T, size_t Capacity>
struct RingBuffer
{
  int index = 0;                        // Index of the next position to be written to (initially 0).
  int size = 0;                         // Number of valid temperature readings stored (initially 0).
  bool full = false;                    // Tracks if buffer is at maximum capacity.
  int maximumSize;
  T buffer[Capacity];                   // Initialise a buffer of configured size.

  RingBuffer(int maxSize)
  {
    maximumSize = maxSize;
  }

  bool isBufferFull()
  {
    return full;
  }

  void insertElement(T element)
  {
    buffer[index] = element;
    index = (index + 1) % maximumSize;
    if (size < maximumSize)
    {
      size++;
    }
    else
    {
      full = true;
    }
  }
};