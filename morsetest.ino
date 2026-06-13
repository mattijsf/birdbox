#include <SoftwareSerial.h>

// Hardware pin mapping
#define RX_PIN 0
#define TX_PIN 1
#define BUSY_PIN 2
#define BUTTON_PIN 3
#define LED_PIN 4

// DFPlayer Mini UART command bytes
const uint8_t CMD_SET_VOLUME = 0x06;
const uint8_t CMD_PLAY_TRACK = 0x03;
const uint8_t CMD_QUERY_TRACKS = 0x48;
const uint16_t DAT_EMPTY = 0x0000;

// Output amplitude limit (Range: 0x00 - 0x1E)
const uint8_t VOLUME = 20;

// Input debounce and action threshold timer (milliseconds)
const unsigned long COOLDOWN_MS = 5000;

// DFPlayer Mini UART bus stabilization timeout post-power-on (milliseconds)
const unsigned long BOOT_DELAY_MS = 10;

// State tracking variables
uint16_t totalTracks = 0;
unsigned long lastTrackEndTime = 0;
bool isFirstPlay = true;

SoftwareSerial mySerial(RX_PIN, TX_PIN);

// Checksum calculation and 10-byte frame transmission
void sendCommand(uint8_t command, uint16_t dat) {
  uint8_t cmd[10] = {0x7E, 0xFF, 0x06, command, 0x00, (uint8_t)(dat >> 8), (uint8_t)(dat & 0xFF), 0x00, 0x00, 0xEF};
  uint16_t checksum = 0xFFFF - (cmd[1] + cmd[2] + cmd[3] + cmd[4] + cmd[5] + cmd[6]) + 1;
  cmd[7] = (uint8_t)(checksum >> 8);
  cmd[8] = (uint8_t)(checksum & 0xFF);
  
  for (int i = 0; i < 10; i++) {
    mySerial.write(cmd[i]);
  }
}

// Volume configuration transmission 
void setVolume(uint8_t vol) {
  sendCommand(CMD_SET_VOLUME, vol);
}

// Target FAT index transmission
void playTrack(uint16_t trackNumber) {
  sendCommand(CMD_PLAY_TRACK, trackNumber);
}

// UART polling loop for internal SD indexing status
void waitForPlayerBoot() {
  digitalWrite(LED_PIN, HIGH);
  
  // Hardware stabilization buffer
  delay(BOOT_DELAY_MS); 
  
  bool isReady = false;
  
  while (isReady == false) {
    // RX buffer clear
    while(mySerial.available()) {
      mySerial.read();
    }

    sendCommand(CMD_QUERY_TRACKS, DAT_EMPTY);
    
    uint8_t response[10];
    uint8_t index = 0;
    unsigned long startTime = millis();

    // 500ms timeout frame read
    while (index < 10 && (millis() - startTime < 500)) {
      if (mySerial.available()) {
        response[index] = mySerial.read();
        index++;
      }
    }

    // Frame header and command byte validation
    if (index == 10 && response[0] == 0x7E && response[3] == 0x48) {
      totalTracks = (response[5] << 8) | response[6];
      
      // Verification of populated FAT table
      if (totalTracks > 0) {
        isReady = true;
      }
    }
    
    // Polling rate limit
    if (isReady == false) {
      delay(200); 
    }
  }
  
  digitalWrite(LED_PIN, LOW);
}

// Evaluates delta between current uptime and previous track termination
bool isCooldownFinished() {
  if (isFirstPlay) {
    return true;
  }
  return (millis() - lastTrackEndTime >= COOLDOWN_MS);
}

// Playback command transmission and BUSY_PIN state evaluation
bool attemptToPlay(uint16_t trackNumber) {
  uint8_t attempts = 0;
  bool isPlaying = false;

  while (isPlaying == false && attempts < 20) {
    digitalWrite(LED_PIN, HIGH);
    
    playTrack(trackNumber); 
    
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
    
    // LOW indicates active playback
    if (digitalRead(BUSY_PIN) == LOW) {
      isPlaying = true;
    } else {
      attempts++;
    }
  }
  return isPlaying;
}

// Execution block pending BUSY_PIN HIGH state
void waitForTrackEnd() {
  digitalWrite(LED_PIN, HIGH);
  
  // Trap cycle
  while (digitalRead(BUSY_PIN) == LOW) {
    asm("nop");
  }
  
  digitalWrite(LED_PIN, LOW);
  
  // State variable update
  lastTrackEndTime = millis();
  isFirstPlay = false;
  
  // Post-playback debounce
  delay(500);
}

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUSY_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  
  digitalWrite(LED_PIN, LOW);
  
  mySerial.begin(9600);
  
  // Initialization block
  waitForPlayerBoot();
  
  setVolume(VOLUME);
  delay(100);
}

void loop() {
  // Input and hardware state evaluation
  if (digitalRead(BUTTON_PIN) == LOW && digitalRead(BUSY_PIN) == HIGH) {
    
    // Timer threshold evaluation
    if (isCooldownFinished()) {
      
      randomSeed(micros());
      uint16_t randomTrack = random(1, totalTracks + 1);
      
      // Execution and trap sequence
      if (attemptToPlay(randomTrack)) {
        waitForTrackEnd();
      }
    }
  }
}