/*
 * Vogelbox - LDR motion detection for ATTiny85
 * ============================================
 *
 * A decorative birdbox that plays a random sound when a person moves near it.
 * An LDR on A3 senses the brief shadow / light change a passer-by causes.
 * Sound is played through a DFPlayer Mini that is powered through a MOSFET
 * (kept OFF unless we are actually playing). The MCU spends almost all of its
 * life in SLEEP_MODE_PWR_DOWN and is woken once per WDT_INTERVAL_MS by the
 * watchdog timer to take a single ADC sample.
 *
 * ---------------------------------------------------------------------------
 * DETECTION ALGORITHM (integer-only, derived from 5 recorded scenarios)
 * ---------------------------------------------------------------------------
 * The raw ADC level is useless on its own because the box lives in wildly
 * different light (dark ~0, dim light ~14-20, bright daylight ~975). What is
 * consistent is that *movement is a short transient* relative to a slowly
 * drifting ambient level, while sunrise/sunset/clouds are *slow and sustained*.
 *
 *   1. ADAPTIVE BASELINE
 *      A fixed-point IIR filter (Q4) tracks the ambient light level. It is
 *      held in higher resolution than the ADC so that even sub-1-ADC/second
 *      ramps (sunrise) accumulate into it instead of being truncated to zero
 *      by the integer shift. Because the baseline tracks quickly between
 *      samples, any smooth light change is absorbed and never triggers.
 *
 *   2. SYMMETRIC, LIGHT-ADAPTIVE THRESHOLD
 *      deviation = |current - baseline|
 *      threshold = MIN_DELTA + (baseline >> THRESH_SHIFT)
 *      The MIN_DELTA floor catches the small absolute swings seen in dark/dim
 *      light (a dip of 8 on a baseline of 14, a spike of 20-40 on a baseline
 *      of 0-20). The proportional term grows the threshold in bright light so
 *      that the few-ADC sensor noise present at a ~975 baseline can never fire.
 *      Symmetric, so it catches both shadows (dips) and reflections (spikes).
 *
 *   3. RE-ANCHOR + COOLDOWN
 *      On a trigger the baseline is snapped to a fresh reading and the box
 *      stays deaf until MIN_QUIET_MS has passed since playback started
 *      (playback time itself counts). This is what stops the big sustained shift
 *      of "walk in and switch the light on" from re-firing over and over: the
 *      first sample of the transition fires once, the baseline jumps to the
 *      new lit level, and by the time the cooldown ends the room is the new
 *      normal. The baseline keeps tracking during cooldown so we resume armed
 *      at the correct ambient level.
 *
 *   4. MEDIAN-OF-3 SAMPLE
 *      Each wake reads the ADC three times and takes the median, which removes
 *      lone electrical glitches for almost no extra wake time.
 *
 * Validated against the recorded data resampled to 1 sample/second (the
 * production WDT rate): 4/5 real movement scenarios detected on essentially
 * every sample-phase, and zero false positives on synthetic sunrise, sunset,
 * passing-cloud and sensor-noise traces. The bright-daylight hand-wave is a
 * ~0.3% signal buried in equal-sized noise and is, as expected, not reliably
 * separable.
 * ---------------------------------------------------------------------------
 */

#include <avr/sleep.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>

// ------------------------- Pin map (ATTiny85) ------------------------------
// Pin 0 is unused: the DFPlayer's TX line is not wired up, so nothing is ever
// received and no RX pin is needed.
#define PIN_UNUSED        0
#define PIN_TX            1    // MCU -> DFPlayer RX (= PB1)
#define PIN_BUSY          2    // DFPlayer BUSY: LOW = playing, HIGH = idle
#define PIN_SENSOR        A3   // LDR divider
#define PIN_POWER_CONTROL 4    // MOSFET gate: HIGH = DFPlayer powered, LOW = off

// ------------------------- Tunable behaviour -------------------------------
// WDT wake interval. Supported: 250 / 500 / 1000 / 2000 ms. 1000 ms is the
// battery/detection sweet spot.
#define WDT_INTERVAL_MS   1000

// Minimum quiet budget per trigger, measured from the start of playback.
// Playback time counts toward it; any shortfall is served as post-playback
// cooldown. A 60 s track re-arms the box the moment it ends; a 30 s track
// holds off another 30 s; a failed (instant) playback waits the full budget.
#define MIN_QUIET_MS      60000UL

// ------------------------- Detection constants -----------------------------
#define MIN_DELTA         4    // smallest ADC swing that can ever be "motion"
#define THRESH_SHIFT      5    // proportional term: baseline >> 5  (= /32)
#define ADAPT_SHIFT       1    // baseline IIR step toward ambient (1/2 each wake)
#define BASE_FRAC         4    // fixed-point fractional bits for the baseline

// ------------------------- DFPlayer constants ------------------------------
#define DF_CMD_SET_VOLUME      0x06
#define DF_CMD_SLEEP           0x0A
#define DF_CMD_PLAY_FOLDER     0x0F
#define DF_VOLUME              17     // 0..30
#define DF_FOLDER              1      // files live in /01 on the SD card
#define DF_NUM_TRACKS          10     // 001.mp3 .. 010.mp3
#define DF_BOOT_MS             1000   // chip boot time before it accepts commands
                                      // (must be >=~1s or SET_VOLUME is dropped)
#define DF_PLAY_START_MS       3000   // max wait for BUSY to drop after PLAY
                                      // (generous: slow SD seeks can push the
                                      // start past 1 s; normal starts exit at
                                      // ~150 ms so this costs nothing)
#define DF_PLAY_MAX_MS         70000UL// safety cap on a single track (longest is ~65s)

// ---------------------------------------------------------------------------
static int16_t  baselineQ;            // ambient light * 2^BASE_FRAC
static uint16_t cooldownLeft = 0;     // remaining cooldown wakes
static uint16_t rngState = 0xA53C;    // PRNG state (re-seeded from the sensor)

volatile bool wdtTripped = false;

// ---------------------------------------------------------------------------
// Watchdog: wake-only (interrupt) mode, no system reset.
// ---------------------------------------------------------------------------
ISR(WDT_vect) {
  wdtTripped = true;
}

// Translate WDT_INTERVAL_MS into the WDTCR prescaler bits (WDP3 is bit 5).
static uint8_t wdtPrescalerBits() {
#if   WDT_INTERVAL_MS == 250
  return bit(WDP2);                          // 0.25 s
#elif WDT_INTERVAL_MS == 500
  return bit(WDP2) | bit(WDP0);              // 0.5 s
#elif WDT_INTERVAL_MS == 1000
  return bit(WDP2) | bit(WDP1);              // 1.0 s
#elif WDT_INTERVAL_MS == 2000
  return bit(WDP2) | bit(WDP1) | bit(WDP0);  // 2.0 s
#else
#error "WDT_INTERVAL_MS must be 250, 500, 1000 or 2000"
#endif
}

static void setupWatchdog() {
  uint8_t bits = wdtPrescalerBits();
  cli();
  MCUSR &= ~bit(WDRF);                 // clear any pending reset flag
  WDTCR |= bit(WDCE) | bit(WDE);       // open the timed config window
  WDTCR = bit(WDIE) | bits;            // interrupt mode + prescaler (WDE cleared)
  sei();
}

// ---------------------------------------------------------------------------
// Deep sleep until the next watchdog interrupt. ADC and serial pins are parked
// so nothing leaks current into the (powered-down) DFPlayer.
// ---------------------------------------------------------------------------
static void enterSleep() {
  // Park the TX line high-impedance so the off DFPlayer is not back-fed.
  pinMode(PIN_TX, INPUT);
  digitalWrite(PIN_TX, LOW);

  ADCSRA &= ~bit(ADEN);                // ADC off -> big sleep-current saving
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
#ifdef sleep_bod_disable
  // If the brown-out detector fuse is enabled it burns ~20 uA through every
  // sleep; disable it for this sleep cycle (timed sequence: sei + sleep_cpu
  // must follow immediately).
  sleep_bod_disable();
#endif
  sei();
  sleep_cpu();                         // <-- sleeps here; WDT_vect wakes it
  sleep_disable();
  ADCSRA |= bit(ADEN);                 // ADC back on for the next reading
}

// ---------------------------------------------------------------------------
// Sensor: median of three quick reads to drop single-sample glitches.
// ---------------------------------------------------------------------------
static int16_t median3(int16_t a, int16_t b, int16_t c) {
  if (a > b) { int16_t t = a; a = b; b = t; }
  if (b > c) { int16_t t = b; b = c; c = t; }
  if (a > b) { int16_t t = a; a = b; b = t; }
  return b;
}

static int16_t readLight() {
  int16_t a = analogRead(PIN_SENSOR);
  int16_t b = analogRead(PIN_SENSOR);
  int16_t c = analogRead(PIN_SENSOR);
  // Stir all three raw samples into the PRNG (the median below would filter
  // out exactly the LSB noise that makes good entropy).
  rngState ^= (uint16_t)a ^ ((uint16_t)b << 5) ^ ((uint16_t)c << 10);
  return median3(a, b, c);
}

// ---------------------------------------------------------------------------
// Tiny integer PRNG (xorshift16). Re-seeded each wake with the live ADC LSBs
// so the chosen track is effectively random across power cycles.
// ---------------------------------------------------------------------------
static uint16_t nextRandom() {
  uint16_t x = rngState;
  if (x == 0) x = 0xA53C;  // xorshift is stuck forever on 0; re-seed
  x ^= x << 7;
  x ^= x >> 9;
  x ^= x << 8;
  rngState = x;
  return x;
}

// ---------------------------------------------------------------------------
// TX-only bit-banged UART, 9600 8N1, on PIN_TX (PB1). The DFPlayer's TX line
// is not wired up, so SoftwareSerial's RX pin and pin-change-interrupt
// machinery would be dead weight; this replaces the whole library.
//
// The bit loop is inline assembly (AVR305 style) so every instruction path is
// cycle-counted exactly. At 1 MHz one bit is only ~104 CPU cycles, and the
// earlier compiler-generated loop had enough overhead slack to drift the
// frame out of UART tolerance, silently deafening the DFPlayer.
// Fixed cost per bit is 10 cycles: 5 (branch-balanced port set) + 2 (shift) +
// 1 (ldi) + 3 (bit-loop tail) - 1 (delay loop exits one cycle early).
// The 3-cycle delay loop pads each bit out to TX_BIT_CYCLES.
// ---------------------------------------------------------------------------
#define TX_BIT_CYCLES   (F_CPU / 9600UL)                 // 104 at 1 MHz
#define TX_DELAY_COUNT  ((TX_BIT_CYCLES - 10UL) / 3UL)   // 3-cycle-loop iterations
#if TX_DELAY_COUNT < 1 || TX_DELAY_COUNT > 255
#error "TX_DELAY_COUNT out of range for this F_CPU / 9600 baud"
#endif

static void uartWriteByte(uint8_t b) {
  uint16_t frame = ((uint16_t)b << 1) | 0x200;   // start(0), 8 data LSB-first, stop(1)
  uint8_t bitcnt = 10;
  uint8_t dtmp;
  uint8_t oldSREG = SREG;
  cli();                                 // keep bit timing jitter-free
  asm volatile(
    "1:"                          "\n\t"
    "sbrc %A[frame], 0"           "\n\t"  // both bit values cost 5 cycles:
    "sbi  %[port], %[pbit]"       "\n\t"  //  1: sbrc(1) sbi(2) sbrs(2, skips cbi)
    "sbrs %A[frame], 0"           "\n\t"  //  0: sbrc(2, skips sbi) sbrs(1) cbi(2)
    "cbi  %[port], %[pbit]"       "\n\t"
    "lsr  %B[frame]"              "\n\t"  // shift next bit into place (2)
    "ror  %A[frame]"              "\n\t"
    "ldi  %[dtmp], %[dcount]"     "\n\t"  // pad delay: 1 + 3*n - 1
    "2:"                          "\n\t"
    "dec  %[dtmp]"                "\n\t"
    "brne 2b"                     "\n\t"
    "dec  %[bits]"                "\n\t"  // next bit (3; 2 on last)
    "brne 1b"                     "\n\t"
    : [frame] "+r" (frame), [bits] "+r" (bitcnt), [dtmp] "=&d" (dtmp)
    : [port] "I" (_SFR_IO_ADDR(PORTB)), [pbit] "I" (PB1),
      [dcount] "M" (TX_DELAY_COUNT)
  );
  SREG = oldSREG;
}

// ---------------------------------------------------------------------------
// DFPlayer 10-byte command frame.
// ---------------------------------------------------------------------------
static void dfSendCommand(uint8_t cmd, uint8_t dataHigh, uint8_t dataLow) {
  uint8_t frame[10];
  frame[0] = 0x7E;
  frame[1] = 0xFF;
  frame[2] = 0x06;
  frame[3] = cmd;
  frame[4] = 0x00;            // no feedback requested
  frame[5] = dataHigh;
  frame[6] = dataLow;

  // Checksum = two's complement of the sum of bytes 1..6.
  uint16_t sum = 0;
  for (uint8_t i = 1; i <= 6; i++) {
    sum += frame[i];
  }
  uint16_t checksum = (uint16_t)(0 - sum);
  frame[7] = (uint8_t)(checksum >> 8);
  frame[8] = (uint8_t)(checksum & 0xFF);
  frame[9] = 0xEF;

  for (uint8_t i = 0; i < 10; i++) {
    uartWriteByte(frame[i]);
  }
}

// ---------------------------------------------------------------------------
// Wait in SLEEP_MODE_IDLE instead of busy-spinning: the CPU clock gates off
// but Timer0 keeps running, so millis() still advances and its overflow
// interrupt (every ~16 ms at the 1 MHz core clock) wakes us to re-check.
// Cuts awake current roughly in half during the long playback waits.
// ---------------------------------------------------------------------------
static void idleDelay(unsigned long ms) {
  unsigned long t0 = millis();
  set_sleep_mode(SLEEP_MODE_IDLE);
  while ((millis() - t0) < ms) {
    sleep_mode();
  }
}

// Idle-wait until BUSY reaches the wanted level, with a timeout.
static void idleWaitBusy(uint8_t level, unsigned long timeoutMs) {
  unsigned long t0 = millis();
  set_sleep_mode(SLEEP_MODE_IDLE);
  while (digitalRead(PIN_BUSY) != level && (millis() - t0) < timeoutMs) {
    sleep_mode();
  }
}

// ---------------------------------------------------------------------------
// Power up the DFPlayer, play one random track, wait for it to finish, then
// cut its power again. Returns how long the track actually played (ms), so
// the caller can charge it against the MIN_QUIET_MS budget. This is the only
// code path that uses long delays, and it runs rarely, so it does not hurt
// the average battery budget.
// ---------------------------------------------------------------------------
static unsigned long playRandomTrack() {
  // Bring TX back as a driven output at the UART idle level (high) for the
  // duration of the playback.
  digitalWrite(PIN_TX, HIGH);
  pinMode(PIN_TX, OUTPUT);

  digitalWrite(PIN_POWER_CONTROL, HIGH);   // MOSFET on -> DFPlayer powered
  idleDelay(DF_BOOT_MS);                   // let the module boot

  dfSendCommand(DF_CMD_SET_VOLUME, 0x00, DF_VOLUME);
  idleDelay(200);                          // let the volume setting register
  dfSendCommand(DF_CMD_SET_VOLUME, 0x00, DF_VOLUME);
  idleDelay(200);

  // Extra entropy: millis() only counts awake time, so its value at a trigger
  // depends on past track lengths and busy-wait timing.
  rngState ^= (uint16_t)millis();

  // Pick 1..DF_NUM_TRACKS, rerolling an immediate repeat of the last track.
  static uint8_t lastTrack = 0;
  uint8_t track;
  do {
    track = (uint8_t)(nextRandom() % DF_NUM_TRACKS) + 1;
  } while (DF_NUM_TRACKS > 1 && track == lastTrack);
  lastTrack = track;

  dfSendCommand(DF_CMD_PLAY_FOLDER, DF_FOLDER, track);

  // Wait for BUSY to go LOW (playback actually started), then for it to
  // return HIGH (track finished), with a hard safety cap. millis() keeps
  // running through the idle waits, so this measures real playback time.
  idleWaitBusy(LOW, DF_PLAY_START_MS);
  unsigned long playStart = millis();
  idleWaitBusy(HIGH, DF_PLAY_MAX_MS);
  unsigned long playedMs = millis() - playStart;

  // Zet het volume zacht en zet de versterker in standby om de "pop"
  // van het hard afkappen van de aarde (low-side switching) te voorkomen.
  dfSendCommand(DF_CMD_SET_VOLUME, 0x00, 0x00);
  idleDelay(100);
  dfSendCommand(DF_CMD_SLEEP, 0x00, 0x00);
  idleDelay(400);

  // Essentiële anti-pop truc: UART TX-pin parkeren!
  // Als we deze pin (die standaard HIGH is) niet eerst neutraal maken, zoekt
  // de DFPlayer daar zijn aarde/voeding zodra we de MOSFET uitzetten. Dit
  // zorgt voor kortsluitachtige stroompjes ("parasitic power") die een pop
  // veroorzaken.
  pinMode(PIN_TX, INPUT);
  digitalWrite(PIN_TX, LOW);

  digitalWrite(PIN_POWER_CONTROL, LOW);    // MOSFET off -> kill DFPlayer draw

  return playedMs;
}

// ---------------------------------------------------------------------------
static void updateBaseline(int16_t light) {
  // IIR in Q(BASE_FRAC) fixed point; no truncation of slow ramps.
  baselineQ += (((int16_t)(light << BASE_FRAC)) - baselineQ) >> ADAPT_SHIFT;
}

// ---------------------------------------------------------------------------
void setup() {
  pinMode(PIN_POWER_CONTROL, OUTPUT);
  digitalWrite(PIN_POWER_CONTROL, LOW);    // DFPlayer off at boot
  pinMode(PIN_BUSY, INPUT);
  pinMode(PIN_SENSOR, INPUT);

  // Nothing is connected to pin 0; drive it low so it cannot float and burn
  // sleep current as a drifting input.
  pinMode(PIN_UNUSED, OUTPUT);
  digitalWrite(PIN_UNUSED, LOW);

  // The LDR divider parks the sensor pin at mid-rail, which makes its digital
  // input buffer draw crowbar current whenever the MCU is awake; disconnect
  // the digital buffer from that pin (it is only ever read via the ADC).
  DIDR0 |= bit(ADC3D);

  // Analog comparator is on by default and never used; ~50 uA saved while awake.
  ACSR |= bit(ACD);

  // First light reading: stirs the PRNG so the startup track choice varies
  // (nextRandom() guards the zero state). The baseline seeded here is only a
  // placeholder — the authoritative seed happens after the startup track.
  baselineQ = readLight() << BASE_FRAC;

  setupWatchdog();

  // Play one track at power-on: confirms battery, DFPlayer, SD card and
  // speaker are all alive the moment the box is switched on.
  playRandomTrack();

  // Re-seed the baseline: whoever switched the box on has walked away during
  // the ~30 s startup track, and the light level they influenced at boot is
  // stale now. Without this, their departure could fire a bonus play.
  baselineQ = readLight() << BASE_FRAC;
}

// ---------------------------------------------------------------------------
void loop() {
  enterSleep();                            // sleep here until WDT fires
  if (!wdtTripped) {
    return;
  }
  wdtTripped = false;

  int16_t light = readLight();             // also stirs the PRNG

  // During cooldown we only keep the baseline current; no detection.
  if (cooldownLeft > 0) {
    cooldownLeft--;
    updateBaseline(light);
    return;
  }

  int16_t baseline  = baselineQ >> BASE_FRAC;
  int16_t delta     = light - baseline;
  int16_t deviation = (delta >= 0) ? delta : -delta;
  int16_t threshold = MIN_DELTA + (baseline >> THRESH_SHIFT);

  if (deviation >= threshold) {
    unsigned long playedMs = playRandomTrack();
    // Re-anchor to a fresh reading: ambient light may have changed during the
    // ~minute of playback, and the pre-playback sample is stale by now.
    baselineQ = readLight() << BASE_FRAC;
    // Charge the playback against the quiet budget; serve any shortfall as
    // cooldown wakes. A full-length track means no extra cooldown at all.
    unsigned long shortfall = (playedMs >= MIN_QUIET_MS) ? 0 : MIN_QUIET_MS - playedMs;
    cooldownLeft = (uint16_t)(shortfall / WDT_INTERVAL_MS);
  } else {
    updateBaseline(light);                 // absorb slow ambient drift
  }
}
