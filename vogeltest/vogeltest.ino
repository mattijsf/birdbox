#include <SoftwareSerial.h>

#define RX_PIN 0
#define TX_PIN 1
#define BUSY_PIN 2
#define SENSOR_PIN A3 
#define LED_PIN 4

const uint8_t CMD_SET_VOLUME = 0x06;
const uint8_t CMD_PLAY_FOLDER = 0x0F;

const uint8_t TARGET_FOLDER = 1;
const uint16_t FOLDER_TRACKS = 10; 

const uint8_t VOLUME = 15;
const unsigned long BOOT_DELAY_MS = 1000;
const int LIGHT_SPIKE_THRESHOLD = 100;
const unsigned long COOLDOWN_MS = 1000;

int baselineLight = 0;
unsigned long lastTrackEndTime = 0;
bool isFirstPlay = true;

SoftwareSerial mySerial(RX_PIN, TX_PIN);

void sendCommand(uint8_t command, uint16_t dat) {
  uint8_t cmd[10] = {0x7E, 0xFF, 0x06, command, 0x00, (uint8_t)(dat >> 8), (uint8_t)(dat & 0xFF), 0x00, 0x00, 0xEF};
  uint16_t checksum = 0xFFFF - (cmd[1] + cmd[2] + cmd[3] + cmd[4] + cmd[5] + cmd[6]) + 1;
  cmd[7] = (uint8_t)(checksum >> 8);
  cmd[8] = (uint8_t)(checksum & 0xFF);
  
  for (int i = 0; i < 10; i++) {
    mySerial.write(cmd[i]);
  }
}

void setVolume(uint8_t vol) {
  sendCommand(CMD_SET_VOLUME, vol);
}

void playFromFolder(uint8_t folder, uint8_t track) {
  uint16_t payload = (folder << 8) | track;
  sendCommand(CMD_PLAY_FOLDER, payload);
}

bool attemptToPlay(uint8_t folder, uint8_t track) {
  uint8_t attempts = 0;
  bool isPlaying = false;

  while (isPlaying == false && attempts < 20) {
    digitalWrite(LED_PIN, HIGH);
    
    playFromFolder(folder, track); 
    
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
    
    if (digitalRead(BUSY_PIN) == LOW) {
      isPlaying = true;
    } else {
      attempts++;
    }
  }
  return isPlaying;
}

void waitForTrackEnd() {
  digitalWrite(LED_PIN, HIGH);
  while (digitalRead(BUSY_PIN) == LOW) {
    asm("nop");
  }
  digitalWrite(LED_PIN, LOW);
  
  lastTrackEndTime = millis();
  isFirstPlay = false;
  delay(500);
}

bool isCooldownFinished() {
  if (isFirstPlay) {
    return true;
  }
  return (millis() - lastTrackEndTime >= COOLDOWN_MS);
}

void setup() {
  pinMode(SENSOR_PIN, INPUT);
  pinMode(BUSY_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  
  digitalWrite(LED_PIN, LOW);
  mySerial.begin(9600);
  
  delay(BOOT_DELAY_MS); 
  setVolume(VOLUME);
  delay(100);
  
  baselineLight = analogRead(SENSOR_PIN);
  
  randomSeed(analogRead(A0) + micros());
}

void loop() {
  if (digitalRead(BUSY_PIN) == HIGH) {
    int currentLight = analogRead(SENSOR_PIN);
    
    // Initial threshold evaluation
    if (abs(currentLight - baselineLight) > LIGHT_SPIKE_THRESHOLD) {
      
      // DEBOUNCE: Wait 10ms and take a second reading to filter out electrical noise
      delay(10);
      int verifyLight = analogRead(SENSOR_PIN);
      
      // Second threshold evaluation (The Double-Check)
      if (abs(verifyLight - baselineLight) > LIGHT_SPIKE_THRESHOLD) {
        
        if (isCooldownFinished()) {
          
          uint8_t randomTrack = random(1, FOLDER_TRACKS + 1);
          
          if (attemptToPlay(TARGET_FOLDER, randomTrack)) {
            waitForTrackEnd();
            baselineLight = analogRead(SENSOR_PIN);
          }
        }
      }
    }
    
    baselineLight = (baselineLight * 15 + currentLight) / 16;
    delay(50);
  }
}