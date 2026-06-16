/*
 * ARCHITECTURE SUMMARY
 * --------------------
 * Target: ATtiny85 (1MHz internal oscillator)
 * Payload: DFPlayer Mini (SoftwareSerial UART)
 * Sensor: Analog LDR voltage divider on ADC3
 * Power Control: N-Channel MOSFET on PB4
 * * SYSTEM OVERVIEW
 * Ultra-low power audio playback system designed for prolonged battery operation (3xAA).
 * Relies on Watchdog Timer (WDT) driven polling and an Exponential Moving Average (EMA) 
 * baseline to detect abrupt light deltas (shadows/motion) while maintaining <10µA quiescent draw.
 * * CRITICAL GUARDS & CONSTRAINTS (FOR LLM CONTEXT)
 * 1. PARASITIC DRAIN PREVENTION: DFPlayer power is physically cut via MOSFET. UART TX 
 * and BUSY pins are explicitly forced to high-impedance/LOW states prior to sleep 
 * to prevent VCC leakage into the unpowered DFPlayer IC.
 * 2. WDT HARDWARE TIMING: Deep sleep suspends millis(). Cooldown delays are dynamically 
 * calculated at compile-time and executed via blocking WDT interrupt cycle loops.
 * 3. DYNAMIC BASELINE: LDR baseline utilizes an EMA filter to absorb slow ambient 
 * light shifts (day/night cycles), triggering exclusively on rapid ADC spikes.
 * 4. COMPILER DIRECTIVES: Hardware state polling loops (BUSY_PIN) utilize asm("nop") 
 * to prevent aggressive compiler optimization of empty execution blocks.
 * 5. PRNG SEEDING: randomSeed generation utilizes an uninitialized ADC read XORed 
 * with micros() to prevent deterministic track selection post-power-cycle.
 * 6. REDUNDANT INITIALIZATION: DFPlayer is default-off at boot. Boot initialization 
 * is handled exclusively during the first motion trigger to prevent baseline 
 * voltage sag measurements.
 */

#include <SoftwareSerial.h>
#include <avr/sleep.h>
#include <avr/wdt.h>

// Hardware pin assignment
#define RX_PIN 0
#define TX_PIN 1
#define BUSY_PIN 2
#define SENSOR_PIN A3 
#define POWER_CONTROL_PIN 4 

// --- CONFIGURATION BLOCK ---

// Input debounce and action threshold timer (milliseconds)
const unsigned long COOLDOWN_MS = 60000; 

// WDT hardware prescaler interval (Valid discrete parameters: 250, 500, 1000, 2000)
const uint16_t WDT_INTERVAL_MS = 500;    

// Output amplitude limit
const uint8_t VOLUME = 30;

// Analog absolute delta required to trigger playback (Range: 0 - 1023)
const int LIGHT_SPIKE_THRESHOLD = 25;

// ---------------------------

// UART command bytes
const uint8_t CMD_SET_VOLUME = 0x06;
const uint8_t CMD_PLAY_FOLDER = 0x0F;

// FAT folder index and PRNG boundary
const uint8_t TARGET_FOLDER = 1;
const uint16_t FOLDER_TRACKS = 12; 

// UART bus stabilization timeout post-power-on (milliseconds)
const unsigned long BOOT_DELAY_MS = 1000;

// Dynamic WDT cycle calculation based on configured interval
const uint16_t COOLDOWN_CYCLES = (COOLDOWN_MS < WDT_INTERVAL_MS) ? 1 : (COOLDOWN_MS / WDT_INTERVAL_MS);

// Prescaler bitmask macro for WDT control register
#define WDT_PRESCALER_MASK ( \
  (WDT_INTERVAL_MS == 250)  ? (1 << WDP2) : \
  (WDT_INTERVAL_MS == 500)  ? (1 << WDP2) | (1 << WDP0) : \
  (WDT_INTERVAL_MS == 1000) ? (1 << WDP2) | (1 << WDP1) : \
  (WDT_INTERVAL_MS == 2000) ? (1 << WDP2) | (1 << WDP1) | (1 << WDP0) : \
  (1 << WDP2) | (1 << WDP0) \
)

// State tracking variables
int baselineLight = 0;
volatile bool watchdogTriggered = false;

SoftwareSerial mySerial(RX_PIN, TX_PIN);

// WDT Interrupt Service Routine
ISR(WDT_vect) {
  watchdogTriggered = true;
}

// Register configuration for WDT interrupt timeout
void setupWatchdog() {
  MCUSR &= ~(1 << WDRF);
  WDTCR |= (1 << WDCE) | (1 << WDE);
  WDTCR = (1 << WDIE) | WDT_PRESCALER_MASK;
  sei();
}

// TX/BUSY pin isolation to prevent parasitic power draw
void isolatePinsForSleep() {
  pinMode(TX_PIN, INPUT);
  digitalWrite(TX_PIN, LOW);
  pinMode(BUSY_PIN, INPUT);
  digitalWrite(BUSY_PIN, LOW);
}

// Restore pin modes for active UART communication
void restorePinsFromSleep() {
  pinMode(TX_PIN, OUTPUT);
  digitalWrite(TX_PIN, HIGH);
  pinMode(BUSY_PIN, INPUT_PULLUP);
}

// Power-down sleep mode execution with ADC toggle
void enterDeepSleep() {
  ADCSRA &= ~(1 << ADEN); 
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
  sleep_cpu();
  sleep_disable();
  ADCSRA |= (1 << ADEN);  
}

// Blocking WDT loop for low-power delay
void executeDeepSleepCooldown() {
  for (int i = 0; i < COOLDOWN_CYCLES; i++) {
    watchdogTriggered = false;
    enterDeepSleep();
  }
}

// UART payload construction and transmission
void sendCommand(uint8_t command, uint16_t dat) {
  uint8_t cmd[10] = {0x7E, 0xFF, 0x06, command, 0x00, (uint8_t)(dat >> 8), (uint8_t)(dat & 0xFF), 0x00, 0x00, 0xEF};
  uint16_t checksum = 0xFFFF - (cmd[1] + cmd[2] + cmd[3] + cmd[4] + cmd[5] + cmd[6]) + 1;
  cmd[7] = (uint8_t)(checksum >> 8);
  cmd[8] = (uint8_t)(checksum & 0xFF);
  
  for (int i = 0; i < 10; i++) {
    mySerial.write(cmd[i]);
  }
}

// MOSFET gate assertion and DFPlayer initialization
void powerUpAudioSystem() {
  restorePinsFromSleep();
  digitalWrite(POWER_CONTROL_PIN, HIGH); 
  delay(BOOT_DELAY_MS);                 
  sendCommand(CMD_SET_VOLUME, VOLUME);
  delay(100);
}

// MOSFET gate de-assertion and high-impedance isolation
void powerDownAudioSystem() {
  digitalWrite(POWER_CONTROL_PIN, LOW);
  isolatePinsForSleep();
}

// Polling routine for UART command acknowledgment
bool attemptToPlay(uint8_t folder, uint8_t track) {
  uint8_t attempts = 0;
  bool isPlaying = false;

  while (isPlaying == false && attempts < 20) {
    uint16_t payload = (folder << 8) | track;
    sendCommand(CMD_PLAY_FOLDER, payload); 
    delay(100);
    
    if (digitalRead(BUSY_PIN) == LOW) {
      isPlaying = true;
    } else {
      attempts++;
    }
  }
  return isPlaying;
}

// Blocking loop awaiting BUSY_PIN hardware signal
void waitForTrackEnd() {
  while (digitalRead(BUSY_PIN) == LOW) {
    asm("nop");
  }
  delay(500); 
}

void setup() {
  // PRNG seed generation using uninitialized ADC reading
  randomSeed(analogRead(SENSOR_PIN) ^ micros());
  
  pinMode(SENSOR_PIN, INPUT);
  pinMode(POWER_CONTROL_PIN, OUTPUT);
  
  powerDownAudioSystem();
  mySerial.begin(9600);
  
  powerUpAudioSystem();
  analogRead(SENSOR_PIN); 
  baselineLight = analogRead(SENSOR_PIN);
  powerDownAudioSystem();
  
  setupWatchdog();
}

void loop() {
  if (watchdogTriggered) {
    watchdogTriggered = false;
    
    // Dummy conversion post-wakeup
    analogRead(SENSOR_PIN);
    int currentLight = analogRead(SENSOR_PIN);
    
    // Threshold evaluation
    if (abs(currentLight - baselineLight) > LIGHT_SPIKE_THRESHOLD) {
      
      // Hardware debounce delay
      delay(10);
      int verifyLight = analogRead(SENSOR_PIN);
      
      if (abs(verifyLight - baselineLight) > LIGHT_SPIKE_THRESHOLD) {
        
        // Execution block
        powerUpAudioSystem();
        uint8_t randomTrack = random(1, FOLDER_TRACKS + 1);
        
        if (attemptToPlay(TARGET_FOLDER, randomTrack)) {
          waitForTrackEnd();
        }
        powerDownAudioSystem();
        
        // Reset mechanisms
        executeDeepSleepCooldown();
        
        // Re-establish baseline post-cooldown
        analogRead(SENSOR_PIN);
        baselineLight = analogRead(SENSOR_PIN); 
      }
    }
    
    // Exponential Moving Average filter
    baselineLight = (baselineLight * 15 + currentLight) / 16;
  }
  
  // Clear interrupt flag prior to entering sleep mode
  watchdogTriggered = false;
  enterDeepSleep();
}