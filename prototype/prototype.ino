#include <SoftwareSerial.h>
#include <avr/sleep.h>
#include <avr/wdt.h>

#define RX_PIN 0
#define TX_PIN 1
#define BUSY_PIN 2
#define SENSOR_PIN A3 
#define POWER_CONTROL_PIN 4 

const uint8_t VOLUME = 20;
const unsigned long BOOT_DELAY_MS = 1000;
const unsigned long COOLDOWN_MS = 10000;

const uint16_t WDT_INTERVAL_MS = 1000;    
const uint8_t EMA_WEIGHT = 32; 

const uint8_t CMD_SET_VOLUME = 0x06;
const uint8_t CMD_PLAY_FOLDER = 0x0F;

const uint8_t TARGET_FOLDER = 1;
const uint16_t FOLDER_TRACKS = 10; 

const uint16_t COOLDOWN_CYCLES = (COOLDOWN_MS < WDT_INTERVAL_MS) ? 1 : (COOLDOWN_MS / WDT_INTERVAL_MS);

#define WDT_PRESCALER_MASK ( \
  (WDT_INTERVAL_MS == 250)  ? (1 << WDP2) : \
  (WDT_INTERVAL_MS == 500)  ? (1 << WDP2) | (1 << WDP0) : \
  (WDT_INTERVAL_MS == 1000) ? (1 << WDP2) | (1 << WDP1) : \
  (WDT_INTERVAL_MS == 2000) ? (1 << WDP2) | (1 << WDP1) | (1 << WDP0) : \
  (1 << WDP2) | (1 << WDP0) \
)

int baselineLight = 0;
long baselineAccumulator = 0;
int8_t cusumPos = 0;
int8_t cusumNeg = 0;
volatile bool watchdogTriggered = false;

SoftwareSerial mySerial(RX_PIN, TX_PIN);

ISR(WDT_vect) {
  watchdogTriggered = true;
}

void setupWatchdog() {
  // cli() (Clear Interrupts) pauzeert tijdelijk alle achtergrondprocessen.
  // Dit is cruciaal: de onderstaande WDTCR-instellingen MOETEN binnen 4 kloktikken 
  // worden weggeschreven. Als een interrupt dit onderbreekt, loopt de chip vast.
  cli();
  MCUSR &= ~(1 << WDRF);
  WDTCR |= (1 << WDCE) | (1 << WDE);
  WDTCR = (1 << WDIE) | WDT_PRESCALER_MASK;
  // sei() (Set Interrupts) zet alle achtergrondprocessen weer netjes aan.
  sei();
}

void isolatePinsForSleep() {
  pinMode(TX_PIN, INPUT);
  digitalWrite(TX_PIN, LOW);
  pinMode(BUSY_PIN, INPUT);
  digitalWrite(BUSY_PIN, LOW);
}

void restorePinsFromSleep() {
  pinMode(TX_PIN, OUTPUT);
  digitalWrite(TX_PIN, HIGH);
  pinMode(BUSY_PIN, INPUT_PULLUP);
}

void enterDeepSleep() {
  ADCSRA &= ~(1 << ADEN); 
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
  sleep_cpu();
  sleep_disable();
  ADCSRA |= (1 << ADEN);  
}


void sendCommand(uint8_t command, uint16_t dat) {
  uint8_t cmd[10] = {0x7E, 0xFF, 0x06, command, 0x00, (uint8_t)(dat >> 8), (uint8_t)(dat & 0xFF), 0x00, 0x00, 0xEF};
  uint16_t checksum = 0xFFFF - (cmd[1] + cmd[2] + cmd[3] + cmd[4] + cmd[5] + cmd[6]) + 1;
  cmd[7] = (uint8_t)(checksum >> 8);
  cmd[8] = (uint8_t)(checksum & 0xFF);
  
  for (int i = 0; i < 10; i++) {
    mySerial.write(cmd[i]);
  }
}

void powerUpAudioSystem() {
  restorePinsFromSleep();
  digitalWrite(POWER_CONTROL_PIN, HIGH); 
  delay(BOOT_DELAY_MS);                 
  sendCommand(CMD_SET_VOLUME, VOLUME);
  delay(100);
}

void powerDownAudioSystem() {
  digitalWrite(POWER_CONTROL_PIN, LOW);
  isolatePinsForSleep();
}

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

void waitForTrackEnd() {
  while (digitalRead(BUSY_PIN) == LOW) {
    asm("nop");
  }
  delay(500); 
}

int getStableLight() {
  long total = 0;
  analogRead(SENSOR_PIN); 
  for (int i = 0; i < 4; i++) {
    total += analogRead(SENSOR_PIN);
    delay(1); 
  }
  return total / 4;
}

void setup() {
  randomSeed(analogRead(SENSOR_PIN) ^ micros());
  
  pinMode(SENSOR_PIN, INPUT);
  pinMode(POWER_CONTROL_PIN, OUTPUT);
  
  mySerial.begin(9600);
  
  powerDownAudioSystem();
  baselineLight = getStableLight();
  baselineAccumulator = (long)baselineLight * EMA_WEIGHT;
  cusumPos = 0;
  cusumNeg = 0;
  
  setupWatchdog();
}

void loop() {
  if (watchdogTriggered) {
    watchdogTriggered = false;
    
    delay(5);
    
    // 1. Meet de huidige lichtwaarde (gemiddelde van 4 snelle metingen om ADC-ruis te dempen).
    int currentLight = getStableLight();
    
    // 2. CUSUM (Cumulative Sum) bewegingsdetectie.
    //    In plaats van één drempelwaarde vergelijken we de optelsom van kleine afwijkingen.
    //    Dit vangt zowel plotselinge als geleidelijke veranderingen, terwijl losse ruis-spikes
    //    worden gefilterd doordat de "allowance" ze absorbeert.
    
    // Regime-afhankelijke parameters (integer rekenen, geschikt voor ATTiny85):
    //   - Donker  (0-20):  heel gevoelig, weinig ruis
    //   - Schemer (20-100): gemiddelde gevoeligheid  
    //   - Licht   (100+):  proportioneel, hogere ruistolerantie
    int8_t allowance;
    int8_t cusumThreshold;
    
    if (baselineLight <= 20) {
      allowance = 1;
      cusumThreshold = 4;
    } else if (baselineLight <= 100) {
      allowance = 2;
      cusumThreshold = 6;
    } else {
      allowance = 1 + (baselineLight / 200);
      cusumThreshold = 3 + (baselineLight / 50);
    }
    
    // 4. CUSUM update: tel positieve en negatieve afwijkingen apart op.
    //    De "allowance" is de verwachte ruis — alles daaronder wordt genegeerd.
    int diff = currentLight - baselineLight;
    
    int newPos = cusumPos + diff - allowance;
    cusumPos = (newPos > 0) ? (int8_t)newPos : 0;
    
    int newNeg = cusumNeg - diff - allowance;
    cusumNeg = (newNeg > 0) ? (int8_t)newNeg : 0;
    
    // 5. Trigger als de cumulatieve afwijking de drempel overschrijdt.
    if (cusumPos >= cusumThreshold || cusumNeg >= cusumThreshold) {
      
      // Beweging gedetecteerd! Speel een willekeurig geluid af.
      powerUpAudioSystem();
      uint8_t randomTrack = random(1, FOLDER_TRACKS + 1);
      
      if (attemptToPlay(TARGET_FOLDER, randomTrack)) {
        waitForTrackEnd();
      }
      powerDownAudioSystem();
      
      // Cooldown: slaap COOLDOWN_CYCLES keer via de watchdog.
      // Gedurende deze tijd (COOLDOWN_MS) wordt er NIET gemeten of gedetecteerd.
      // Dit voorkomt herhaal-triggers en bespaart maximaal batterij.
      for (uint16_t i = 0; i < COOLDOWN_CYCLES; i++) {
        watchdogTriggered = false;
        enterDeepSleep();
      }
      
      // Na de cooldown: neem een verse baseline zodat het licht-niveau
      // van ná de beweging (bijv. licht is inmiddels aan) correct wordt overgenomen.
      delay(5);
      baselineLight = getStableLight();
      baselineAccumulator = (long)baselineLight * EMA_WEIGHT;
      cusumPos = 0;
      cusumNeg = 0;
      
      watchdogTriggered = false;
      enterDeepSleep();
      return;
    }
    
    // 6. Geen beweging: werk het basislicht langzaam bij via EMA (Exponential Moving Average).
    //    De accumulator bewaart fractie-resten zodat het basislicht zich naadloos aanpast
    //    aan langzame veranderingen (zonsondergang, licht dimmen) zonder afrondingsfouten.
    baselineAccumulator = baselineAccumulator - baselineLight + currentLight;
    baselineLight = baselineAccumulator / EMA_WEIGHT;
  }
  
  watchdogTriggered = false;
  enterDeepSleep();
}