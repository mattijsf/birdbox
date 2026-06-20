#include <SoftwareSerial.h>

#define RX_PIN 0
#define TX_PIN 4
#define SENSOR_PIN A3 
#define BUTTON_PIN 2

const uint8_t EMA_WEIGHT = 64; 
const int LIGHT_SPIKE_THRESHOLD = 25; 

SoftwareSerial debugSerial(RX_PIN, TX_PIN);

int baselineLight = 0;

// ADC multi-sampling (8 iteraties, 2ms interval)
int getStableLight() {
  long total = 0;
  analogRead(SENSOR_PIN); 
  for (int i = 0; i < 8; i++) {
    total += analogRead(SENSOR_PIN);
    delay(2); 
  }
  return total / 8;
}

void setup() {
  pinMode(SENSOR_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  debugSerial.begin(9600);
  baselineLight = getStableLight();
  
  // Print CSV header row for spreadsheet import
  debugSerial.println("timestamp_ms,current_light,baseline,upper_bound,lower_bound,button_pressed");
}

void loop() {
  int currentLight = getStableLight();
  
  int dynamicThreshold = LIGHT_SPIKE_THRESHOLD + (baselineLight / 32);
  
  int upperBoundary = baselineLight + dynamicThreshold;
  int lowerBoundary = baselineLight - dynamicThreshold;

  int buttonMarker = (digitalRead(BUTTON_PIN) == LOW) ? 1023 : 0;

  // CSV format with explicit timestamp
  debugSerial.print(millis());
  debugSerial.print(",");
  debugSerial.print(currentLight);
  debugSerial.print(",");
  debugSerial.print(baselineLight);
  debugSerial.print(",");
  debugSerial.print(upperBoundary);
  debugSerial.print(",");
  debugSerial.print(lowerBoundary);
  debugSerial.print(",");
  debugSerial.println(buttonMarker);

  // EMA filter (32-bit cast)
  baselineLight = ((long)baselineLight * (EMA_WEIGHT - 1) + currentLight) / EMA_WEIGHT;
  
  // 50ms interval (20Hz telemetrie frequentie)
  delay(50); 
}