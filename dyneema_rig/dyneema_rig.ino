/*
 * dyneema_rig.ino — capstan rope test rig controller (Arduino Nano, ATmega328P @ 16 MHz)
 *
 * Hardware (all five signals are on AVR port D; direct register access is used)
 *   D2  HX711 DT   PD2          D5  DIR+  (DM542T)  PD5
 *   D3  HX711 SCK  PD3          D6  ENA+  (HIGH = motor de-energised)  PD6
 *   D4  PUL+  (DM542T)  PD4
 *   Signal minus terminals -> Arduino GND. DM542T 1600 pulse/rev, 50:1 gearbox,
 *   drum r = 11.2395 mm (CAD: 22.479 mm dia). `reff` is the *rope centreline* radius,
 *   drum r + rope dia / 2; default assumes 0.8 mm Dyneema. Change with `SET reff`.
 *   Board: arduino:avr:nano (new / Optiboot bootloader). Timer1 is used for stepping.
 *
 * Design notes
 *   - Steps come from a 20 kHz Timer1 interrupt running a 32-bit phase accumulator, so
 *     step timing never depends on loop(), serial traffic or HX711 reads.
 *     Max step rate 10 kHz (~8.8 mm/s of line). No AccelStepper / HX711 libraries.
 *   - The HX711 is polled (non-blocking): it is read only when DT is low (data ready).
 *     All force-dependent logic runs once per new sample.
 *   - Safety (every sample, every mode): hard force cutoff (HARD_FMAX_N, compile-time,
 *     not changeable over serial), load-cell timeout / saturation, negative-force
 *     sanity check, travel limit per test, reduced tightening speed under load,
 *     setpoint validation, hardware watchdog.
 *   - On a fault the motor stops instantly and STAYS ENERGISED (holding). The 50:1
 *     planetary will back-drive under load if de-energised, so `OFF` releases the
 *     rope uncontrollably — use `MOVE -x` to unload instead.
 *   - Tare/calibration live in EEPROM and are NEVER re-done at boot (a reset under
 *     load must not zero a loaded cell). An active HOLD is also stored, and resumed
 *     after a reset if the measured force shows the motor kept holding the load.
 *
 * Serial protocol: 115200 8N1, '\n' terminated ASCII. See PROTOCOL.md.
 *   Device lines end with "*HH" = XOR of all chars before '*', two hex digits.
 *   Host commands may optionally end with "*HH" too (verified if present).
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "rig_types.h"

// ----------------------------------------------------------------- constants
#define FW_VERSION "1.4.0-nano"

static const float HARD_FMAX_N     = 1200.0f;  // absolute cutoff — compile-time only
static const float STEPS_PER_REV   = 1600.0f * 50.0f; // driver microsteps * gearbox
static const float DRUM_RADIUS_MM  = 22.479f / 2.0f;  // bare drum surface, from CAD
static const float DEFAULT_ROPE_MM = 0.8f;            // rope dia assumed by the default reff
static const uint32_t ISR_HZ       = 20000UL;  // step ISR rate (max step rate = ISR_HZ/2)
static const float MAX_SPS         = 9990.0f;  // must stay < ISR_HZ/2
static const float PHASE_PER_SPS   = 4294967296.0f / (float)ISR_HZ;
static const uint16_t HX_TIMEOUT_MS = 500;     // no sample for this long -> fault
static const float LOADED_N        = 100.0f;   // above this, tightening speed <= vload
static const float NEG_FAULT_N     = -50.0f;   // force below this while active -> fault
static const uint8_t AVG_SAMPLES   = 20;       // samples averaged by TARE / CAL
// Ramps run until the rope is torn, not to the first force drop (a slipping knot drops
// the force too, then reloads as the line keeps winding). Torn = force below
// max(TORN_MIN_N, TORN_FRAC * peak) continuously for TORN_MS.
static const float TORN_MIN_N      = 10.0f;
static const float TORN_FRAC       = 0.05f;
static const uint16_t TORN_MS      = 2000;

// Pins. Arduino numbers for pinMode; port-D bit numbers for fast access (Nano D0-D7 = PD0-PD7).
#define HX_DT_PIN 2
#define HX_SCK_PIN 3
#define PUL_PIN 4
#define DIR_PIN 5
#define ENA_PIN 6
#define DT_B  PD2
#define SCK_B PD3
#define PUL_B PD4
#define DIR_B PD5
// With a constant bit number these compile to single SBI / CBI / SBIC instructions, which
// are atomic, so the step ISR and the main loop can share PORTD without racing.
#define pdSet(b) (PORTD |= _BV(b))
#define pdClr(b) (PORTD &= (uint8_t)~_BV(b))
#define pdIn(b)  ((PIND & _BV(b)) != 0)

// ----------------------------------------------------------------- persistent config
struct Config {
  uint16_t magic;
  uint8_t  ver;
  uint8_t  calValid;    // 1 once TARE + CAL have both been done
  int32_t  offset;      // HX711 raw counts at zero load
  float    scale;       // raw counts per newton (sign handles cell orientation)
  float    reff;        // effective winding radius of rope centreline, mm
  uint8_t  dirInv;      // 1 = flip which motor direction tightens
  uint8_t  streamDiv;   // emit a data line every N load-cell samples
  float    fmax;        // soft force limit, N (<= HARD_FMAX_N); tests end here
  float    kp;          // hold gain, (mm/s) per N of error
  float    ki;          // hold integral gain, (mm/s) per (N*s)
  float    vhold;       // max |speed| in HOLD / RAMPF, mm/s
  float    vload;       // max tightening speed when F > LOADED_N, mm/s
  float    accel;       // mm/s^2
  float    maxTravel;   // max line travel from test start, mm
  float    brkDrop;     // break when F < peak*(1-brkDrop)
  float    brkMin;      // ...and peak above this, N
};
static const uint16_t CFG_MAGIC = 0xD7E1;
static const uint8_t  CFG_VER   = 2;
static const int CFG_ADDR = 0;

struct ResumeRec {      // active HOLD, persisted so a reset doesn't end a creep test
  uint16_t magic;
  uint8_t  active;
  float    target;      // N
  float    rate;        // N/s
};
static const uint16_t RES_MAGIC = 0x4E1D;
static const int RES_ADDR = 128;

Config cfg;

static void cfgDefaults() {
  cfg.magic = CFG_MAGIC; cfg.ver = CFG_VER; cfg.calValid = 0;
  cfg.offset = 0; cfg.scale = 2000.0f; cfg.reff = DRUM_RADIUS_MM + DEFAULT_ROPE_MM / 2.0f; cfg.dirInv = 0;
  cfg.streamDiv = 1; cfg.fmax = 1100.0f;
  cfg.kp = 0.005f; cfg.ki = 0.0f; cfg.vhold = 2.0f; cfg.vload = 2.0f;
  cfg.accel = 20.0f; cfg.maxTravel = 150.0f; cfg.brkDrop = 0.5f; cfg.brkMin = 50.0f;
}

// Reset diagnostics (see diagBoot below). In .noinit RAM: survives watchdog and reset-pin
// resets (Optiboot leaves it alone), not power-off.
struct Diag {
  uint32_t magic, boots, upMs, prevUpMs;
  uint16_t crumb, prevCrumb;
};
__attribute__((section(".noinit"))) static volatile Diag diag;
static const uint32_t DIAG_MAGIC = 0x0D1A6002;
static const char* rstName = "?";
#define CRUMB(n) (diag.crumb = (n))

// Optiboot clears MCUSR but hands the reset cause to the sketch in r2. Grab it before the
// C runtime touches r2, and stop the watchdog early (it stays armed after a WDT reset).
__attribute__((section(".noinit"))) static uint8_t bootR2;
extern "C" void earlyInit0() __attribute__((naked, used, section(".init0")));
extern "C" void earlyInit0() { __asm__ __volatile__("sts %0, r2\n" : "=m"(bootR2) :); }
__attribute__((section(".noinit"))) static uint8_t resetFlags;   // .bss is cleared after .init3
extern "C" void earlyInit3() __attribute__((naked, used, section(".init3")));
extern "C" void earlyInit3() { resetFlags = MCUSR | bootR2; MCUSR = 0; wdt_disable(); }

// ----------------------------------------------------------------- step generator (ISR)
volatile uint32_t isrInc = 0;      // phase increment per tick
volatile int8_t   isrDirReq = 1;   // +1 tighten, -1 loosen (logical)
volatile int32_t  isrPos = 0;      // logical steps, + = line wound in
static uint32_t isrPhase = 0;
static volatile int8_t isrDirCur = 1;
static bool     isrPulHigh = false;

__attribute__((always_inline)) static inline void writeDirPin(int8_t logicalDir) {
  if ((logicalDir > 0) ^ (cfg.dirInv != 0)) pdSet(DIR_B); else pdClr(DIR_B);
}

ISR(TIMER1_COMPA_vect) {
  if (isrPulHigh) {                // finish the pulse started last tick (50 us wide)
    pdClr(PUL_B);
    isrPulHigh = false;
    return;                        // a carry can never occur on the tick after a carry
  }
  int8_t d = isrDirReq;
  if (d != isrDirCur) {            // change DIR, then wait >= 1 tick (50 us setup) to step
    writeDirPin(d);
    isrDirCur = d;
    return;
  }
  uint32_t p = isrPhase + isrInc;
  if (p < isrPhase) {              // accumulator overflow -> one step
    pdSet(PUL_B);
    isrPulHigh = true;
    isrPos += isrDirCur;
  }
  isrPhase = p;
}

// Driver inputs are opto LEDs (~7-16 mA); AVR pins are rated for 20 mA. Output starts LOW.
static void driverPinInit(uint8_t pin) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }

static void stepperInit() {
  driverPinInit(PUL_PIN);
  driverPinInit(DIR_PIN);
  writeDirPin(1);
  // Timer1, CTC mode (TOP = OCR1A), no prescaler: 16 MHz / 800 = 20 kHz.
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS10);
  TCNT1 = 0;
  OCR1A = (uint16_t)(F_CPU / ISR_HZ - 1);
  TIFR1 = _BV(OCF1A);
  TIMSK1 = _BV(OCIE1A);
  interrupts();
}

static int32_t readPos() { int32_t p; ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { p = isrPos; } return p; }
static void writePos(int32_t p) { ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { isrPos = p; } }

// ----------------------------------------------------------------- motion state (main loop)
static float vCur = 0;      // commanded speed now, steps/s (signed)
static float vTgt = 0;      // target speed, steps/s (signed)
static uint32_t lastMotionUs = 0;

static float stepsPerMm() { return STEPS_PER_REV / (2.0f * (float)M_PI * cfg.reff); }

static void applySpeed(float sps) {
  if (sps > MAX_SPS) sps = MAX_SPS;
  if (sps < -MAX_SPS) sps = -MAX_SPS;
  uint32_t inc = (uint32_t)(fabs(sps) * PHASE_PER_SPS);
  int8_t d = (sps > 0) ? 1 : (sps < 0 ? -1 : isrDirReq);
  noInterrupts(); isrInc = inc; isrDirReq = d; interrupts();
}

static void hardStop() { vCur = vTgt = 0; applySpeed(0); }

// ----------------------------------------------------------------- HX711 (non-blocking poll)
static inline bool hxReady() { return !pdIn(DT_B); }

static int32_t hxRead() {
  // 24 data bits + 1 pulse => channel A, gain 128. SCK high time kept ~1-2 us with
  // interrupts masked per bit (HX711 powers down if SCK stays high > 60 us).
  // On AVR delayMicroseconds(1) returns at once, so DT used to be sampled ~0.3 us after
  // SCK rose. That lost the MSB whenever DOUT had to rise for it (any negative reading,
  // e.g. -38 read as 8388570 -> false OVERFORCE). _delay_us is cycle-exact: wait 2 us.
  uint32_t v = 0;
  for (uint8_t i = 0; i < 25; i++) {
    noInterrupts();
    pdSet(SCK_B);
    _delay_us(2);
    uint8_t b = pdIn(DT_B) ? 1 : 0;
    pdClr(SCK_B);
    interrupts();
    if (i < 24) v = (v << 1) | b;
    _delay_us(1);
  }
  if (v & 0x800000UL) v |= 0xFF000000UL;   // sign-extend 24 -> 32
  return (int32_t)v;
}

// ----------------------------------------------------------------- modes / test state
// Mode / Fault enums live in rig_types.h (Arduino's prototype generator needs them early)
static const char* const MODE_NAMES[] = {"IDLE","MOVE","HOLD","RAMP","RAMPF","CYCLE","INCR","TARE","CAL"};
static const char* const FAULT_NAMES[] = {"NONE","OVERFORCE","HX_TIMEOUT","HX_SATURATED","NEG_FORCE","TRAVEL"};

static Mode mode = M_IDLE;
static Fault faultCode = F_NONE;     // latched until CLR
static bool motorEnabled = true;

static float force = 0;              // latest force, N
static int32_t rawLast = 0;
static bool haveSample = false;
static uint32_t lastSampleMs = 0;
static uint32_t sampleSeq = 0;
static uint16_t ratecount = 0;
static uint32_t rateT0 = 0;
static float sampleHz = 0;

static int32_t testStartPos = 0;     // travel limit reference
static float peakF = 0;              // break detection
static float peakPosMm = 0;
static float slipRef = 0;           // ramps: highest force since the last SLIP event
static bool tornTiming = false;     // ramps: force is below the torn floor ...
static uint32_t tornT0 = 0;         // ... since this time

// MOVE
static int32_t moveTarget = 0;
static float moveSps = 0;
// HOLD / RAMPF (force control)
static float spTarget = 0, spCur = 0, spRate = 0, holdI = 0;
static uint32_t lastCtrlMs = 0;
// RAMP
static float rampSps = 0;
// INCR (force step: change tension by a set amount, then stop)
static float incTarget = 0;
static int8_t incDir = 0;           // +1 adding force, -1 removing
// CYCLE
static float cyLo = 0, cyHi = 0, cySps = 0, cyDwellS = 0;
static uint16_t cyN = 0, cyDone = 0;
static bool cyUp = true, cyDwelling = false;
static uint32_t cyDwellT0 = 0;
static float cyPeak = 0, cyValley = 0, cyUpPeak = 0;
static int32_t cyPhaseStartPos = 0, cyLastUpTravel = 0;
// TARE / CAL averaging
static int64_t avgSum = 0;
static uint8_t avgN = 0;
static float calKnownN = 0;

static uint8_t streamCnt = 0;
static uint32_t lastDataMs = 0;
// Bench mode: run the motor with no load cell fitted (MOVE only; never persisted, so a
// reboot always returns to normal load-cell supervision).
static bool noCell = false;
static void emitData(float f, int32_t raw);
static bool resumePending = false;   // decide on HOLD resume once samples arrive
static uint8_t resumeWait = 0;
static ResumeRec resumeRec;

// ----------------------------------------------------------------- output (checksummed lines)
static char obuf[112];
static uint32_t hxBad = 0;            // rejected HX711 reads (stuck DT line, frozen value)
static uint8_t olen = 0;

static void oBegin(char type) { olen = 0; obuf[olen++] = type; }
static void oStr(const char* s) {
  if (olen < sizeof(obuf) - 5) obuf[olen++] = ',';
  while (*s && olen < sizeof(obuf) - 5) obuf[olen++] = *s++;
}
static void oStrP(const __FlashStringHelper* fs) {
  const char* p = (const char*)fs;
  if (olen < sizeof(obuf) - 5) obuf[olen++] = ',';
  char c;
  while ((c = pgm_read_byte(p++)) && olen < sizeof(obuf) - 5) obuf[olen++] = c;
}
static void oLong(long v) { char t[12]; ltoa(v, t, 10); oStr(t); }
static void oULong(unsigned long v) { char t[12]; ultoa(v, t, 10); oStr(t); }
static void oFloat(float v, uint8_t dec) {
  char t[16];
  if (isnan(v) || isinf(v)) { oStr("nan"); return; }
  dtostrf(v, 1, dec, t);
  oStr(t);
}
static void oEnd() {
  uint8_t cs = 0;
  for (uint8_t i = 0; i < olen; i++) cs ^= (uint8_t)obuf[i];
  static const char hex[] = "0123456789ABCDEF";
  obuf[olen++] = '*';
  obuf[olen++] = hex[cs >> 4];
  obuf[olen++] = hex[cs & 15];
  obuf[olen++] = '\n';
  // The Nano's UART (CH340 bridge) drains at 115200 whether or not a host has the port open,
  // so a blocking write is bounded (~87 us/char, < 10 ms/line) and cannot deadlock. The
  // core's 64-byte TX buffer is smaller than a data line, so lines are written, not dropped.
  // Step timing is unaffected: it runs in the Timer1 interrupt.
  uint16_t c = diag.crumb;
  CRUMB(c | 0x200);                    // 0x2xx: inside Serial.write
  Serial.write((const uint8_t*)obuf, olen);
  CRUMB(c);
}

static void ev(const __FlashStringHelper* name) { oBegin('E'); oULong(millis()); oStrP(name); }

static void sendOk(const char* cmd) { oBegin('K'); oStr(cmd); oEnd(); }
static void sendErr(const char* cmd, const __FlashStringHelper* why) {
  oBegin('X'); oStr(cmd); oStrP(why); oEnd();
}

// ----------------------------------------------------------------- run timer on an SSD1306 OLED
// Shows the time since the current test started, for lining video up with the data. It runs
// on the same millis() clock as the `ms` field of D lines, and the RUN event carries t0, so
// run time of any sample = ms - t0, the number on the screen. The timer starts in beginTest()
// (RAMP, RAMPF, INCR, CYCLE, a fresh HOLD, a resumed HOLD) and freezes when the test ends.
//
// No display library and no frame buffer (RAM is tight): a polled TWI driver streams the
// frame in short chunks, one per loop() pass, so a redraw never blocks the loop for more than
// ~0.5 ms. Every wait has a timeout; a missing or failing display is retried every 2 s and
// can never stall control or trip the watchdog.
#define OLED_ADDR 0x3C          // 7-bit address (0x3D on some modules)
#define OLED_H    32            // 32 for 0.91" 128x32 modules, 64 for 0.96" 128x64
static const uint8_t  OLED_W = 128;
static const uint16_t OLED_BYTES = (uint16_t)OLED_W * (OLED_H / 8);
static const uint8_t  OLED_CHUNK = 16;            // data bytes per I2C transaction
static const uint8_t  FONT_XS = 3;                // horizontal scale of the 5x7 font
static const uint8_t  FONT_YS = (OLED_H - 4) / 7; // vertical scale: 4 (128x32) or 8 (128x64)
static const uint8_t  FONT_Y0 = (OLED_H - 7 * FONT_YS) / 2;

// 5x7 glyphs, one byte per column, bit 0 = top row. Digits 0-9, then ':' and '.' (2 columns).
static const uint8_t FONT_DIG[10][5] PROGMEM = {
  {0x3E,0x41,0x41,0x41,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46},
  {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
  {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, {0x36,0x49,0x49,0x49,0x36},
  {0x06,0x49,0x49,0x29,0x1E}};
static const uint8_t FONT_COLON[2] PROGMEM = {0x36, 0x36};
static const uint8_t FONT_DOT[2]   PROGMEM = {0x60, 0x60};

static bool     runActive = false;
static uint32_t runT0 = 0;          // millis() at test start
static uint32_t runFrozenMs = 0;    // elapsed time shown while no test runs
static bool     oledOk = false;
static uint32_t oledRetryMs = 0;
static uint16_t oledPos = OLED_BYTES;   // next frame byte to send; OLED_BYTES = frame done
static bool     oledDirty = true;       // redraw requested
static uint32_t oledNextMs = 0;         // when the shown text next changes (while running)
static char     oledTxt[9];
static uint8_t  oledX0 = 0;             // left edge of the centred text

static bool twiWait() {
  uint16_t t0 = (uint16_t)micros();
  while (!(TWCR & _BV(TWINT))) if ((uint16_t)((uint16_t)micros() - t0) > 1000) return false;
  return true;
}
static bool twiBegin(uint8_t ctrl) {     // START, address+W, control byte (0x00 cmd / 0x40 data)
  TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
  if (!twiWait()) return false;
  uint8_t st = TWSR & 0xF8;
  if (st != 0x08 && st != 0x10) return false;
  TWDR = OLED_ADDR << 1; TWCR = _BV(TWINT) | _BV(TWEN);
  if (!twiWait() || (TWSR & 0xF8) != 0x18) return false;    // no ACK: no display
  TWDR = ctrl; TWCR = _BV(TWINT) | _BV(TWEN);
  return twiWait() && (TWSR & 0xF8) == 0x28;
}
static bool twiByte(uint8_t b) {
  TWDR = b; TWCR = _BV(TWINT) | _BV(TWEN);
  return twiWait() && (TWSR & 0xF8) == 0x28;
}
static bool twiEnd() {
  TWCR = _BV(TWINT) | _BV(TWSTO) | _BV(TWEN);
  uint16_t t0 = (uint16_t)micros();
  while (TWCR & _BV(TWSTO)) if ((uint16_t)((uint16_t)micros() - t0) > 1000) return false;
  return true;
}

static bool oledCmds(const uint8_t* list, uint8_t n) {   // list in PROGMEM
  bool ok = twiBegin(0x00);
  for (uint8_t i = 0; ok && i < n; i++) ok = twiByte(pgm_read_byte(list + i));
  return twiEnd() && ok;
}

static const uint8_t OLED_INIT[] PROGMEM = {
  0xAE, 0xD5, 0x80, 0xA8, OLED_H - 1, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00,
  0xA1, 0xC8, 0xDA, (OLED_H == 32 ? 0x02 : 0x12), 0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40,
  0xA4, 0xA6, 0xAF};
static const uint8_t OLED_WINDOW[] PROGMEM = {0x21, 0, OLED_W - 1, 0x22, 0, OLED_H / 8 - 1};

static void oledFail() {
  TWCR = 0;                                // release the bus; retried from oledTask()
  if (oledOk) { ev(F("OLED")); oStr("LOST"); oEnd(); }
  oledOk = false; oledRetryMs = millis(); oledPos = OLED_BYTES;
}

static bool oledInit() {
  PORTC |= _BV(PC4) | _BV(PC5);            // weak pull-ups on SDA/SCL (modules have their own)
  TWSR = 0; TWBR = (uint8_t)((F_CPU / 400000UL - 16) / 2);   // 400 kHz
  TWCR = _BV(TWEN);
  if (!oledCmds(OLED_INIT, sizeof OLED_INIT)) { TWCR = 0; return false; }
  oledOk = true; oledDirty = true; oledPos = OLED_BYTES;
  return true;
}

static uint8_t put2(char* s, uint8_t i, uint32_t v) { s[i] = '0' + v / 10; s[i + 1] = '0' + v % 10; return i + 2; }

// "MM:SS.t" below an hour, then "H:MM:SS" / "HH:MM:SS" (capped at 99:59:59).
static void fmtRunTime(uint32_t ms, char* s) {
  uint8_t i = 0;
  uint32_t sec = ms / 1000;
  if (sec < 3600) {
    i = put2(s, i, sec / 60); s[i++] = ':'; i = put2(s, i, sec % 60);
    s[i++] = '.'; s[i++] = '0' + (ms % 1000) / 100;
  } else {
    if (sec > 359999UL) sec = 359999UL;
    uint32_t h = sec / 3600;
    if (h >= 10) s[i++] = '0' + h / 10;
    s[i++] = '0' + h % 10; s[i++] = ':';
    i = put2(s, i, (sec / 60) % 60); s[i++] = ':'; i = put2(s, i, sec % 60);
  }
  s[i] = 0;
}

static uint8_t glyphCols(char c) { return (c >= '0' && c <= '9') ? 5 : 2; }

// Column x of the frame as a 7-bit font column (bit 0 = top glyph row).
static uint8_t oledFontCol(uint8_t x) {
  if (x < oledX0) return 0;
  uint8_t gx = (x - oledX0) / FONT_XS;     // position in font columns
  for (const char* p = oledTxt; *p; p++) {
    uint8_t w = glyphCols(*p);
    if (gx < w) {
      if (*p >= '0' && *p <= '9') return pgm_read_byte(&FONT_DIG[*p - '0'][gx]);
      return pgm_read_byte((*p == ':' ? FONT_COLON : FONT_DOT) + gx);
    }
    if (gx == w) return 0;                 // 1-column gap between glyphs
    gx -= w + 1;
  }
  return 0;
}

static uint32_t runElapsedMs() { return runActive ? millis() - runT0 : runFrozenMs; }

static void runStart(Mode m) {
  runT0 = millis(); runActive = true; oledDirty = true;
  ev(F("RUN")); oStr(MODE_NAMES[m]); oULong(runT0); oEnd();
}
static void runStop() {
  if (!runActive) return;
  runFrozenMs = millis() - runT0; runActive = false; oledDirty = true;
}

static void oledTask() {
  uint32_t now = millis();
  if (!oledOk) {
    if (now - oledRetryMs >= 2000) {
      oledRetryMs = now;
      if (oledInit()) { ev(F("OLED")); oStr("OK"); oEnd(); }
    }
    return;
  }
  if (oledPos >= OLED_BYTES) {               // between frames: start one when the text changes
    if (!oledDirty && !(runActive && (int32_t)(now - oledNextMs) >= 0)) return;
    oledDirty = false;
    uint32_t e = runElapsedMs();
    fmtRunTime(e, oledTxt);
    uint32_t stepMs = (e < 3600000UL) ? 100 : 1000;   // tenths, then whole seconds
    oledNextMs = now + (stepMs - e % stepMs);
    uint8_t w = 0;
    for (const char* p = oledTxt; *p; p++) w += (glyphCols(*p) + 1) * FONT_XS;
    w -= FONT_XS;                            // no gap after the last glyph
    oledX0 = (OLED_W - w) / 2;
    if (!oledCmds(OLED_WINDOW, sizeof OLED_WINDOW)) { oledFail(); return; }
    oledPos = 0;
    return;
  }
  bool ok = twiBegin(0x40);
  for (uint8_t i = 0; ok && i < OLED_CHUNK; i++, oledPos++) {
    uint8_t page = oledPos / OLED_W, x = oledPos % OLED_W;
    uint8_t col = oledFontCol(x), b = 0;
    for (uint8_t bit = 0; bit < 8; bit++) {
      uint8_t y = page * 8 + bit;
      if (y < FONT_Y0) continue;
      uint8_t gy = (y - FONT_Y0) / FONT_YS;
      if (gy < 7 && (col >> gy) & 1) b |= _BV(bit);
    }
    ok = twiByte(b);
  }
  if (!twiEnd() || !ok) oledFail();
}

// ----------------------------------------------------------------- persistence helpers
static void saveCfg() { EEPROM.put(CFG_ADDR, cfg); }
static void setResume(bool active, float target, float rate) {
  ResumeRec r; r.magic = RES_MAGIC; r.active = active ? 1 : 0; r.target = target; r.rate = rate;
  ResumeRec old; EEPROM.get(RES_ADDR, old);
  if (memcmp(&old, &r, sizeof r) != 0) EEPROM.put(RES_ADDR, r);   // avoid needless wear
}

// ----------------------------------------------------------------- mode transitions
static void enterIdle(const __FlashStringHelper* reason) {
  vTgt = 0;                                // decelerate to stop
  if (mode == M_HOLD || mode == M_RAMPF) setResume(false, 0, 0);
  Mode prev = mode;
  mode = M_IDLE;
  runStop();
  if (reason) {
    ev(F("END")); oStr(MODE_NAMES[prev]); oStrP(reason);
    oFloat(peakF, 2); oFloat(peakPosMm, 4); oEnd();
  }
}

static void fault(Fault f) {
  hardStop();
  if (mode == M_HOLD || mode == M_RAMPF) setResume(false, 0, 0);
  Mode prev = mode;
  mode = M_IDLE;
  runStop();
  faultCode = f;
  ev(F("FAULT")); oStr(FAULT_NAMES[f]); oStr(MODE_NAMES[prev]);
  oFloat(force, 2); oFloat(readPos() / stepsPerMm(), 4); oEnd();
}

static void beginTest(Mode m) {
  runStart(m);
  testStartPos = readPos();
  peakF = force; peakPosMm = testStartPos / stepsPerMm();
  slipRef = force; tornTiming = false;
}

// ----------------------------------------------------------------- control, per load-cell sample
static void onSample(int32_t raw) {
  uint32_t now = millis();
  rawLast = raw;
  lastSampleMs = now;
  haveSample = true;
  sampleSeq++;
  ratecount++;
  if (now - rateT0 >= 2000) { sampleHz = ratecount * 1000.0f / (now - rateT0); ratecount = 0; rateT0 = now; }

  force = (float)(raw - cfg.offset) / cfg.scale;
  int32_t pos = readPos();
  float spm = stepsPerMm();

  // ---- safety checks (all modes) -------------------------------------------------
  if (raw >= 0x7FFFFF || raw <= -0x800000L) { if (faultCode != F_HX_SAT) fault(F_HX_SAT); }
  else if (force > HARD_FMAX_N && (faultCode == F_NONE || vCur > 0)) fault(F_OVERFORCE);
  else if (mode >= M_HOLD && mode <= M_INCR) {
    if (force < NEG_FAULT_N) fault(F_NEGFORCE);
    else if (labs(pos - testStartPos) > (int32_t)(cfg.maxTravel * spm)) fault(F_TRAVEL);
  }

  // ---- peak tracking & break detection for force tests --------------------------
  if (mode == M_RAMP || mode == M_RAMPF) {
    // Ramps pull until the rope is torn. A drop of brkdrop from the local peak is only
    // logged as SLIP (knot slip / partial failure); the test goes on.
    if (force > peakF) { peakF = force; peakPosMm = pos / spm; }
    if (force > slipRef) slipRef = force;
    if (slipRef > cfg.brkMin && force < slipRef * (1.0f - cfg.brkDrop)) {
      ev(F("SLIP")); oStr(MODE_NAMES[mode]); oFloat(slipRef, 2); oFloat(force, 2);
      oFloat(pos / spm, 4); oEnd();
      slipRef = force;
    }
    float floorN = max(TORN_MIN_N, TORN_FRAC * peakF);
    if (peakF > cfg.brkMin && force < floorN) {
      if (!tornTiming) { tornTiming = true; tornT0 = now; }
      else if (now - tornT0 >= TORN_MS) {
        hardStop();
        ev(F("BREAK")); oStr(MODE_NAMES[mode]); oFloat(peakF, 2); oFloat(peakPosMm, 4);
        oFloat(force, 2); oEnd();
        enterIdle(F("BREAK"));
      }
    } else {
      tornTiming = false;
    }
  } else if (mode == M_HOLD || mode == M_INCR) {
    if (force > peakF) { peakF = force; peakPosMm = pos / spm; }
    // Compare against min(peak, setpoint) so that deliberately lowering a HOLD setpoint
    // is not mistaken for a rupture.
    float ref = min(peakF, spCur);
    if (ref > cfg.brkMin && force < ref * (1.0f - cfg.brkDrop)) {
      hardStop();
      ev(F("BREAK")); oStr(MODE_NAMES[mode]); oFloat(peakF, 2); oFloat(peakPosMm, 4);
      oFloat(force, 2); oEnd();
      enterIdle(F("BREAK"));
    }
  }

  float dt = (now - lastCtrlMs) * 0.001f;
  if (dt > 0.5f) dt = 0.5f;
  lastCtrlMs = now;

  switch (mode) {
    case M_HOLD:
    case M_RAMPF:
    case M_INCR: {
      // setpoint slews toward target at spRate (RAMPF: target is fmax)
      float step = spRate * dt;
      if (spCur < spTarget) spCur = min(spCur + step, spTarget);
      else if (spCur > spTarget) spCur = max(spCur - step, spTarget);
      float e = spCur - force;
      float vmax = cfg.vhold;
      float v = cfg.kp * e + holdI;
      bool sat = (v > vmax) || (v < -vmax);
      if (!sat || (v > 0 && e < 0) || (v < 0 && e > 0)) holdI += cfg.ki * e * dt;   // anti-windup
      holdI = constrain(holdI, -vmax, vmax);
      v = constrain(cfg.kp * e + holdI, -vmax, vmax);
      vTgt = v * spm;
      if (mode == M_RAMPF && force >= cfg.fmax) { hardStop(); enterIdle(F("FLIMIT")); }
      // INCR: the setpoint runs past the target (like RAMPF) so the force keeps moving at the
      // set rate instead of creeping in asymptotically; stop the moment it reaches the target.
      if (mode == M_INCR && (incDir > 0 ? force >= incTarget : force <= incTarget)) {
        hardStop(); enterIdle(F("DONE"));
      }
      break;
    }
    case M_RAMP:
      vTgt = rampSps;
      if (force >= cfg.fmax) { hardStop(); enterIdle(F("FLIMIT")); }
      break;
    case M_CYCLE: {
      if (cyDwelling) {
        vTgt = 0;
        if (now - cyDwellT0 >= (uint32_t)(cyDwellS * 1000.0f)) cyDwelling = false;
        else break;
      }
      if (cyUp) {
        if (force > cyUpPeak) cyUpPeak = force;
        if (force > cyPeak) cyPeak = force;
        // rupture while loading
        if (cyUpPeak > cfg.brkMin && force < cyUpPeak * (1.0f - cfg.brkDrop)) {
          hardStop();
          ev(F("BREAK")); oStr("CYCLE"); oFloat(cyUpPeak, 2); oFloat(pos / spm, 4);
          oFloat(force, 2); oEnd();
          enterIdle(F("BREAK"));
          break;
        }
        // rope gone slack/broken at the bottom: this up-stroke has travelled far more than the last
        int32_t trav = pos - cyPhaseStartPos;
        if (cyLastUpTravel > 0 && trav > 3 * cyLastUpTravel + (int32_t)(2.0f * spm)) {
          hardStop(); enterIdle(F("STALL")); break;
        }
        if (force >= cyHi) {
          cyLastUpTravel = trav;
          cyUp = false; cyValley = force; cyPhaseStartPos = pos;
          if (cyDwellS > 0) { cyDwelling = true; cyDwellT0 = now; vTgt = 0; break; }
        }
        vTgt = cySps;
      } else {
        if (force < cyValley) cyValley = force;
        if (force <= cyLo) {
          cyDone++;
          ev(F("CYCLE")); oULong(cyDone); oFloat(cyPeak, 2); oFloat(cyValley, 2);
          oFloat(pos / spm, 4); oEnd();
          if (cyN > 0 && cyDone >= cyN) { hardStop(); enterIdle(F("DONE")); break; }
          cyUp = true; cyPeak = force; cyUpPeak = force; cyPhaseStartPos = pos;
          if (cyDwellS > 0) { cyDwelling = true; cyDwellT0 = now; vTgt = 0; break; }
          vTgt = cySps;
        } else {
          vTgt = -cySps;
        }
      }
      break;
    }
    case M_TARE:
    case M_CAL:
      avgSum += raw;
      if (++avgN >= AVG_SAMPLES) {
        int32_t avg = (int32_t)(avgSum / avgN);
        if (mode == M_TARE) {
          cfg.offset = avg;
          saveCfg();
          ev(F("TARED")); oLong(avg); oEnd();
        } else {
          float s = (float)(avg - cfg.offset) / calKnownN;
          if (fabs(s) < 1.0f) {
            ev(F("CALFAIL")); oStr("signal too small"); oEnd();
          } else {
            cfg.scale = s; cfg.calValid = 1; saveCfg();
            ev(F("CALIBRATED")); oFloat(s, 3); oEnd();
          }
        }
        mode = M_IDLE;
        force = (float)(raw - cfg.offset) / cfg.scale;
      }
      break;
    default: break;
  }

  // ---- HOLD resume after reset ---------------------------------------------------
  if (resumePending && ++resumeWait >= 5) {
    resumePending = false;
    float t = resumeRec.target;
    if (cfg.calValid && faultCode == F_NONE && t > cfg.brkMin && fabs(force - t) < 0.2f * t) {
      mode = M_HOLD; spTarget = t; spRate = resumeRec.rate; spCur = force; holdI = 0;
      beginTest(M_HOLD); peakF = max(force, t);
      ev(F("RESUME")); oFloat(t, 2); oFloat(force, 2); oEnd();
    } else {
      setResume(false, 0, 0);
      ev(F("NORESUME")); oFloat(t, 2); oFloat(force, 2); oEnd();
    }
  }

  // ---- data line --------------------------------------------------------------
  if (++streamCnt >= cfg.streamDiv) {
    streamCnt = 0;
    emitData(force, raw);
  }
}

// One data line. Also used as a 10 Hz heartbeat (force = nan) while no load-cell
// samples arrive, so the host still sees position, mode and faults.
static void emitData(float f, int32_t raw) {
  float spm = stepsPerMm();
  float sp = (mode == M_HOLD || mode == M_RAMPF) ? spCur
           : mode == M_INCR ? incTarget
           : (mode == M_CYCLE ? (cyUp ? cyHi : cyLo) : 0.0f);
  lastDataMs = millis();
  oBegin('D');
  oULong(lastDataMs); oULong(sampleSeq); oFloat(f, 2); oLong(raw);
  oFloat(readPos() / spm, 4); oFloat(vCur / spm, 4);
  oStr(noCell ? "BENCH" : MODE_NAMES[mode]); oFloat(sp, 1); oStr(FAULT_NAMES[faultCode]);
  oEnd();
}

// ----------------------------------------------------------------- motion update (1 kHz)
static void motionUpdate() {
  uint32_t nowUs = micros();
  uint32_t dus = nowUs - lastMotionUs;
  if (dus < 1000) return;
  lastMotionUs = nowUs;
  float dt = dus * 1e-6f;
  if (dt > 0.01f) dt = 0.01f;
  float spm = stepsPerMm();

  if (mode == M_MOVE) {
    int32_t rem = moveTarget - readPos();
    if (rem == 0) { vTgt = 0; if (fabs(vCur) < 1.0f) { hardStop(); mode = M_IDLE; ev(F("END")); oStr("MOVE"); oStr("DONE"); oEnd(); } }
    else {
      float vStop = sqrtf(2.0f * cfg.accel * spm * fabs((float)rem));
      float v = min(moveSps, vStop);
      if (v < 20.0f) v = 20.0f;                  // creep in the last few steps
      vTgt = (rem > 0) ? v : -v;
    }
  }

  float t = vTgt;
  if (!motorEnabled) t = 0;
  if (faultCode != F_NONE && t > 0) t = 0;                       // latched fault: loosen only
  if (t > 0 && force > LOADED_N) t = min(t, cfg.vload * spm);    // gentle under load
  if (t > MAX_SPS) t = MAX_SPS;
  if (t < -MAX_SPS) t = -MAX_SPS;

  float dv = cfg.accel * spm * dt;
  if (vCur < t) vCur = min(vCur + dv, t);
  else if (vCur > t) vCur = max(vCur - dv, t);
  applySpeed(vCur);
}

// ----------------------------------------------------------------- commands
static char ibuf[64];
static uint8_t ilen = 0;
static bool iOverflow = false;

static uint8_t hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 255;
}

static bool needCal(const char* cmd) {
  if (!cfg.calValid) { sendErr(cmd, F("not calibrated (TARE then CAL)")); return false; }
  return true;
}
static bool needReady(const char* cmd) {
  if (faultCode != F_NONE) { sendErr(cmd, F("fault latched, send CLR")); return false; }
  if (!motorEnabled) { sendErr(cmd, F("motor off, send ON")); return false; }
  if (noCell) { sendErr(cmd, F("bench mode (no load cell): only MOVE allowed, send NOCELL 0")); return false; }
  if (!haveSample) { sendErr(cmd, F("no load cell data")); return false; }
  if (mode == M_TARE || mode == M_CAL) { sendErr(cmd, F("busy")); return false; }
  return true;
}

static void printParams() {
  oBegin('P'); oStr("fw"); oStr(FW_VERSION); oEnd();
  oBegin('P'); oStr("hardfmax"); oFloat(HARD_FMAX_N, 1); oEnd();
  oBegin('P'); oStr("fmax"); oFloat(cfg.fmax, 1); oEnd();
  oBegin('P'); oStr("kp"); oFloat(cfg.kp, 5); oEnd();
  oBegin('P'); oStr("ki"); oFloat(cfg.ki, 5); oEnd();
  oBegin('P'); oStr("vhold"); oFloat(cfg.vhold, 3); oEnd();
  oBegin('P'); oStr("vload"); oFloat(cfg.vload, 3); oEnd();
  oBegin('P'); oStr("accel"); oFloat(cfg.accel, 2); oEnd();
  oBegin('P'); oStr("travel"); oFloat(cfg.maxTravel, 1); oEnd();
  oBegin('P'); oStr("brkdrop"); oFloat(cfg.brkDrop, 3); oEnd();
  oBegin('P'); oStr("brkmin"); oFloat(cfg.brkMin, 1); oEnd();
  oBegin('P'); oStr("reff"); oFloat(cfg.reff, 4); oEnd();
  oBegin('P'); oStr("dirinv"); oLong(cfg.dirInv); oEnd();
  oBegin('P'); oStr("stream"); oLong(cfg.streamDiv); oEnd();
  oBegin('P'); oStr("offset"); oLong(cfg.offset); oEnd();
  oBegin('P'); oStr("scale"); oFloat(cfg.scale, 3); oEnd();
  oBegin('P'); oStr("calvalid"); oLong(cfg.calValid); oEnd();
  oBegin('P'); oStr("stepspermm"); oFloat(stepsPerMm(), 3); oEnd();
  oBegin('P'); oStr("hz"); oFloat(sampleHz, 1); oEnd();
  oBegin('P'); oStr("txdrop"); oStr("0"); oEnd();         // kept for the dashboard; never drops
  oBegin('P'); oStr("hxbad"); oULong(hxBad); oEnd();
  oBegin('P'); oStr("rst"); oStr(rstName); oEnd();
  oBegin('P'); oStr("boots"); oULong(diag.boots); oEnd();
  oBegin('P'); oStr("prevcrumb"); oULong(diag.prevCrumb); oEnd();
  oBegin('P'); oStr("prevupms"); oULong(diag.prevUpMs); oEnd();
  oBegin('P'); oStr("mode"); oStr(MODE_NAMES[mode]); oEnd();
  oBegin('P'); oStr("fault"); oStr(FAULT_NAMES[faultCode]); oEnd();
  oBegin('P'); oStr("motor"); oStr(motorEnabled ? "ON" : "OFF"); oEnd();
  oBegin('P'); oStr("nocell"); oLong(noCell ? 1 : 0); oEnd();
  oBegin('P'); oStr("oled"); oStr(oledOk ? "OK" : "NONE"); oEnd();
}

static bool setParam(const char* key, float v) {
  bool idle = (mode == M_IDLE);
  if (!strcmp(key, "FMAX"))   { if (v < 10 || v > HARD_FMAX_N) return false; cfg.fmax = v; return true; }
  if (!strcmp(key, "KP"))     { if (v < 0 || v > 1) return false; cfg.kp = v; return true; }
  if (!strcmp(key, "KI"))     { if (v < 0 || v > 1) return false; cfg.ki = v; return true; }
  if (!strcmp(key, "VHOLD"))  { if (v <= 0 || v > 8) return false; cfg.vhold = v; return true; }
  if (!strcmp(key, "VLOAD"))  { if (v <= 0 || v > 8) return false; cfg.vload = v; return true; }
  if (!strcmp(key, "ACCEL"))  { if (v < 0.5f || v > 500) return false; cfg.accel = v; return true; }
  if (!strcmp(key, "TRAVEL")) { if (v < 1 || v > 2000) return false; cfg.maxTravel = v; return true; }
  if (!strcmp(key, "BRKDROP")){ if (v < 0.05f || v > 0.95f) return false; cfg.brkDrop = v; return true; }
  if (!strcmp(key, "BRKMIN")) { if (v < 1 || v > HARD_FMAX_N) return false; cfg.brkMin = v; return true; }
  if (!strcmp(key, "STREAM")) { if (v < 1 || v > 100) return false; cfg.streamDiv = (uint8_t)v; return true; }
  // geometry/direction only while stopped
  if (!strcmp(key, "REFF"))   { if (!idle || v < 5 || v > 50) return false; cfg.reff = v; return true; }
  if (!strcmp(key, "DIRINV")) {
    if (!idle || fabs(vCur) > 0) return false;
    noInterrupts();
    cfg.dirInv = v != 0;
    writeDirPin(isrDirCur);
    interrupts();
    return true;
  }
  return false;
}

static void handleCommand(char* line) {
  // optional "*HH" checksum
  char* star = strrchr(line, '*');
  if (star) {
    uint8_t cs = 0;
    for (char* p = line; p < star; p++) cs ^= (uint8_t)*p;
    uint8_t h = hexVal(star[1]), l = hexVal(star[2]);
    if (h == 255 || l == 255 || ((h << 4) | l) != cs) { sendErr("?", F("checksum")); return; }
    *star = 0;
  }
  // uppercase + tokenise on spaces/commas
  for (char* p = line; *p; p++) *p = toupper(*p);
  char* tok[7]; uint8_t n = 0;
  char* save;
  for (char* t = strtok_r(line, " ,\t\r", &save); t && n < 7; t = strtok_r(NULL, " ,\t\r", &save)) tok[n++] = t;
  if (n == 0) return;
  const char* c = tok[0];
  float a1 = n > 1 ? atof(tok[1]) : 0, a2 = n > 2 ? atof(tok[2]) : 0;
  float a3 = n > 3 ? atof(tok[3]) : 0, a4 = n > 4 ? atof(tok[4]) : 0, a5 = n > 5 ? atof(tok[5]) : 0;
  float spm = stepsPerMm();

  if (!strcmp(c, "PING")) { sendOk(c); return; }
  if (!strcmp(c, "STOP")) {          // stop any motion/test, keep holding position
    if (mode == M_TARE || mode == M_CAL) mode = M_IDLE;
    if (mode != M_IDLE) enterIdle(F("STOPPED"));
    vTgt = 0;
    sendOk(c); return;
  }
  if (!strcmp(c, "ESTOP")) {         // instant stop, no deceleration
    hardStop();
    if (mode != M_IDLE) enterIdle(F("ESTOP"));
    sendOk(c); return;
  }
  if (!strcmp(c, "OFF")) {           // de-energise: gearbox WILL back-drive under load
    hardStop();
    if (mode != M_IDLE) enterIdle(F("MOTOR_OFF"));
    digitalWrite(ENA_PIN, HIGH); motorEnabled = false;
    sendOk(c); return;
  }
  if (!strcmp(c, "ON")) { hardStop(); digitalWrite(ENA_PIN, LOW); motorEnabled = true; sendOk(c); return; }
  if (!strcmp(c, "CLR")) {
    faultCode = F_NONE;
    sendOk(c); return;
  }
  if (!strcmp(c, "NOCELL")) {        // NOCELL 1|0 — bench mode without a load cell
    if (mode != M_IDLE || fabs(vCur) > 0) { sendErr(c, F("stop first")); return; }
    noCell = (n > 1 && a1 != 0);
    if (noCell && faultCode == F_HX_TIMEOUT) faultCode = F_NONE;
    if (!noCell) lastSampleMs = millis();      // restart the load-cell timeout cleanly
    ev(F("NOCELL")); oLong(noCell ? 1 : 0); oEnd();
    sendOk(c); return;
  }
  if (!strcmp(c, "GET")) { printParams(); sendOk(c); return; }
  if (!strcmp(c, "SAVE")) {          // EEPROM write blocks the loop briefly: idle only
    if (mode != M_IDLE) { sendErr(c, F("stop first")); return; }
    saveCfg(); sendOk(c); return;
  }
  if (!strcmp(c, "DEFAULTS")) {      // keeps tare/calibration
    if (mode != M_IDLE) { sendErr(c, F("stop first")); return; }
    int32_t o = cfg.offset; float s = cfg.scale; uint8_t cv = cfg.calValid;
    cfgDefaults(); cfg.offset = o; cfg.scale = s; cfg.calValid = cv;
    sendOk(c); return;
  }
  if (!strcmp(c, "SET")) {
    if (n < 3 || !setParam(tok[1], a2)) { sendErr(c, F("bad key/value or not idle")); return; }
    sendOk(c); return;
  }
  if (!strcmp(c, "ZERO")) {
    if (mode != M_IDLE || fabs(vCur) > 0) { sendErr(c, F("stop first")); return; }
    writePos(0); sendOk(c); return;
  }
  if (!strcmp(c, "TARE")) {
    if (mode != M_IDLE || fabs(vCur) > 0) { sendErr(c, F("stop first")); return; }
    if (!haveSample) { sendErr(c, F("no load cell data")); return; }
    avgSum = 0; avgN = 0; mode = M_TARE; sendOk(c); return;
  }
  if (!strcmp(c, "CAL")) {
    if (mode != M_IDLE || fabs(vCur) > 0) { sendErr(c, F("stop first")); return; }
    if (!haveSample) { sendErr(c, F("no load cell data")); return; }
    if (n < 2 || a1 < 10) { sendErr(c, F("usage: CAL <known_N >= 10>")); return; }
    calKnownN = a1; avgSum = 0; avgN = 0; mode = M_CAL; sendOk(c); return;
  }
  if (!strcmp(c, "FLIPCAL")) {       // reverse the force sign (cell mounted the other way round)
    if (mode != M_IDLE || fabs(vCur) > 0) { sendErr(c, F("stop first")); return; }
    cfg.scale = -cfg.scale; saveCfg();
    ev(F("CALIBRATED")); oFloat(cfg.scale, 3); oEnd();
    sendOk(c); return;
  }
  if (!strcmp(c, "TRESET")) {        // zero the OLED run timer
    if (runActive) runStart(mode);   // mid-test: count again from now; new RUN event carries t0
    else { runFrozenMs = 0; oledDirty = true; }   // idle: show 00:00.0 until the next test
    sendOk(c); return;
  }
  if (!strcmp(c, "MOVE")) {          // MOVE <mm> [mm/s]  (+ = tighten)
    if (n < 2) { sendErr(c, F("usage: MOVE <mm> [mm/s]")); return; }
    if (!motorEnabled) { sendErr(c, F("motor off, send ON")); return; }
    if (!haveSample && !noCell) { sendErr(c, F("no load cell data (NOCELL 1 for bench mode)")); return; }
    if (mode == M_TARE || mode == M_CAL) { sendErr(c, F("busy")); return; }
    if (faultCode != F_NONE && a1 > 0) { sendErr(c, F("fault latched: only loosening (negative) moves")); return; }
    if (mode != M_IDLE && mode != M_MOVE) { sendErr(c, F("test running, STOP first")); return; }
    float v = n > 2 ? a2 : 2.0f;
    if (v <= 0 || v > 8.0f) { sendErr(c, F("speed 0..8 mm/s")); return; }
    if (fabs(a1) > cfg.maxTravel) { sendErr(c, F("exceeds travel limit")); return; }
    moveTarget = readPos() + (int32_t)lround(a1 * spm);
    moveSps = v * spm;
    mode = M_MOVE; sendOk(c); return;
  }
  if (!strcmp(c, "HOLD")) {          // HOLD <N> [N/s]
    if (!needReady(c) || !needCal(c)) return;
    if (mode != M_IDLE && mode != M_HOLD) { sendErr(c, F("test running, STOP first")); return; }
    if (n < 2 || a1 < 1 || a1 > cfg.fmax) { sendErr(c, F("setpoint out of range (1..fmax)")); return; }
    float r = n > 2 ? a2 : 20.0f;
    if (r <= 0 || r > 500) { sendErr(c, F("rate 0..500 N/s")); return; }
    bool fresh = (mode != M_HOLD);
    spTarget = a1; spRate = r;
    if (fresh) { spCur = force; holdI = 0; beginTest(M_HOLD); }
    peakF = force;                     // a new (possibly lower) target resets the break reference
    mode = M_HOLD;
    setResume(true, spTarget, spRate);
    sendOk(c); return;
  }
  if (!strcmp(c, "RAMP")) {          // RAMP <mm/min>  constant displacement rate to break / fmax
    if (!needReady(c) || !needCal(c)) return;
    if (mode != M_IDLE) { sendErr(c, F("test running, STOP first")); return; }
    if (n < 2 || a1 <= 0 || a1 > 120) { sendErr(c, F("rate 0..120 mm/min")); return; }
    rampSps = a1 / 60.0f * spm;
    beginTest(M_RAMP); mode = M_RAMP; sendOk(c); return;
  }
  if (!strcmp(c, "RAMPF")) {         // RAMPF <N/s>  constant force rate to break / fmax
    if (!needReady(c) || !needCal(c)) return;
    if (mode != M_IDLE) { sendErr(c, F("test running, STOP first")); return; }
    if (n < 2 || a1 <= 0 || a1 > 200) { sendErr(c, F("rate 0..200 N/s")); return; }
    spTarget = cfg.fmax + 1.0f; spRate = a1; spCur = force; holdI = 0;
    beginTest(M_RAMPF); mode = M_RAMPF; sendOk(c); return;
  }
  if (!strcmp(c, "INCR")) {          // INCR <dN> [N/s]  change tension by dN from now, then stop
    if (!needReady(c) || !needCal(c)) return;
    if (mode != M_IDLE) { sendErr(c, F("test running, STOP first")); return; }
    if (n < 2 || fabs(a1) < 1) { sendErr(c, F("usage: INCR <dN, |dN| >= 1> [N/s]")); return; }
    float t = force + a1;
    if (t < 1 || t > cfg.fmax) { sendErr(c, F("target out of range (1..fmax)")); return; }
    float r = n > 2 ? a2 : 20.0f;
    if (r <= 0 || r > 200) { sendErr(c, F("rate 0..200 N/s")); return; }
    incTarget = t; incDir = (a1 > 0) ? 1 : -1;
    spTarget = (incDir > 0) ? cfg.fmax + 1.0f : 0.0f;   // run past the target; stop on reaching it
    spRate = r; spCur = force; holdI = 0;
    beginTest(M_INCR); mode = M_INCR;
    ev(F("INCR")); oFloat(force, 2); oFloat(incTarget, 2); oEnd();
    sendOk(c); return;
  }
  if (!strcmp(c, "CYCLE")) {         // CYCLE <lo N> <hi N> <mm/min> <count, 0=inf> [dwell s]
    if (!needReady(c) || !needCal(c)) return;
    if (mode != M_IDLE) { sendErr(c, F("test running, STOP first")); return; }
    if (n < 5) { sendErr(c, F("usage: CYCLE lo hi mm/min count [dwell_s]")); return; }
    if (a1 < 0 || a2 <= a1 + 5 || a2 > cfg.fmax) { sendErr(c, F("need 0 <= lo < hi-5, hi <= fmax")); return; }
    if (a3 <= 0 || a3 > 120) { sendErr(c, F("rate 0..120 mm/min")); return; }
    if (a4 < 0 || a4 > 60000) { sendErr(c, F("count 0..60000")); return; }
    cyLo = a1; cyHi = a2; cySps = a3 / 60.0f * spm; cyN = (uint16_t)a4; cyDwellS = n > 5 ? max(a5, 0.0f) : 0;
    cyDone = 0; cyUp = true; cyDwelling = false; cyPeak = force; cyValley = force; cyUpPeak = force;
    cyLastUpTravel = 0;
    beginTest(M_CYCLE); cyPhaseStartPos = testStartPos;
    mode = M_CYCLE; sendOk(c); return;
  }
  sendErr(c, F("unknown command"));
}

static void serialPoll() {
  uint8_t budget = 32;                       // bound time spent per loop
  while (Serial.available() && budget--) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (iOverflow) { sendErr("?", F("line too long")); }
      else if (ilen > 0) { ibuf[ilen] = 0; handleCommand(ibuf); }
      ilen = 0; iOverflow = false;
    } else if (ilen < sizeof(ibuf) - 1) {
      ibuf[ilen++] = ch;
    } else {
      iOverflow = true;
    }
  }
}

// ----------------------------------------------------------------- reset diagnostics
// Lives in .noinit RAM, which survives watchdog and reset-pin resets (not power-off). Each
// section of loop() leaves a "breadcrumb"; after a reset, GET reports where the previous
// run was and how long it had been up.

static void diagBoot() {
  if (diag.magic != DIAG_MAGIC || (resetFlags & _BV(PORF))) {   // power-up: RAM is garbage
    diag.magic = DIAG_MAGIC; diag.boots = 0; diag.crumb = 0; diag.upMs = 0;
  }
  diag.prevCrumb = diag.crumb;
  diag.prevUpMs = diag.upMs;
  diag.boots++;
  diag.upMs = 0;
  CRUMB(100);
}

// The old (pre-2018) Nano bootloader and Nano clones flashed with it hang in a watchdog
// reset loop; this firmware needs the new (Optiboot) bootloader, FQBN arduino:avr:nano.

// Nano EEPROM written by the old load-cell-only stand-in sketch (nano_loadcell.ino). If it
// is present, keep its tare/calibration so the cell doesn't have to be recalibrated.
struct LcCfg { uint16_t magic; int32_t offset; float scale; uint8_t calValid; };
static const uint16_t LC_MAGIC = 0x4C43;

// ----------------------------------------------------------------- setup / loop
void setup() {
  // Motor stays ENERGISED through boot: if we reset under load, holding is safer than
  // letting the gearbox back-drive and dump the load. (While the bootloader runs all pins
  // float, which the DM542T also reads as ENA off = energised.)
  driverPinInit(ENA_PIN);                                 // LOW = enabled
  pinMode(HX_SCK_PIN, OUTPUT); pdClr(SCK_B);
  pinMode(HX_DT_PIN, INPUT_PULLUP);    // a disconnected DT reads high -> HX_TIMEOUT, not fake data

  diagBoot();
  // Reset cause from MCUSR (via Optiboot's r2): WDRF, BORF, PORF, EXTRF.
  rstName = (resetFlags & _BV(WDRF)) ? "WDT" : (resetFlags & _BV(PORF)) ? "POWERON"
          : (resetFlags & _BV(BORF)) ? "BROWNOUT" : "PIN";

  CRUMB(101);
  EEPROM.get(CFG_ADDR, cfg);
  if (cfg.magic != CFG_MAGIC || cfg.ver != CFG_VER) {
    CRUMB(102);
    LcCfg lc; EEPROM.get(CFG_ADDR, lc);
    cfgDefaults();
    if (lc.magic == LC_MAGIC && lc.calValid == 1 && fabs(lc.scale) >= 1.0f) {
      cfg.offset = lc.offset; cfg.scale = lc.scale; cfg.calValid = 1;
    }
    saveCfg();
  }
  CRUMB(103);
  if (cfg.fmax > HARD_FMAX_N) cfg.fmax = HARD_FMAX_N;

  stepperInit();
  Serial.begin(115200);
  // No waiting for a host: after a reset mid-test we must resume control immediately.
  // Opening the port with DTR asserted resets a Nano, and the host's first command is
  // usually swallowed by the bootloader, so announce ourselves and send the parameters
  // unprompted. `GET` reports rst/boots, and the dashboard notices dev_ms going back.
  CRUMB(104);

  oledInit();                              // optional; absent display is retried in loop()
  oledRetryMs = millis();

  EEPROM.get(RES_ADDR, resumeRec);
  resumePending = (resumeRec.magic == RES_MAGIC && resumeRec.active == 1);

  ev(F("BOOT")); oStr(FW_VERSION); oStr(rstName); oLong(cfg.calValid); oEnd();
  CRUMB(105);
  printParams();
  lastSampleMs = millis(); rateT0 = millis(); lastCtrlMs = millis(); lastMotionUs = micros();
  CRUMB(106);
  wdt_enable(WDTO_500MS);
  CRUMB(107);
}

void loop() {
  CRUMB(1);
  diag.upMs = millis();
  wdt_reset();
  CRUMB(2);
  serialPoll();
  CRUMB(3);
  // A real HX711 converts at <= 80 Hz and drives DOUT high right after the 25th clock.
  // A disconnected/unpowered module with DT stuck low would otherwise "read" 0 N forever
  // and never trip the timeout, so such reads are rejected (and counted) instead.
  static uint32_t lastTryUs = 0;
  static int32_t prevRaw = 0;
  static uint16_t sameCount = 0;
  if (hxReady() && micros() - lastTryUs >= 2000) {
    lastTryUs = micros();
    int32_t raw = hxRead();
    bool doutReleased = pdIn(DT_B);
    sameCount = (raw == prevRaw) ? sameCount + 1 : 0;
    prevRaw = raw;
    CRUMB(4);
    if (doutReleased && sameCount < 50) onSample(raw);   // real noise never repeats 50x
    else hxBad++;
  }
  CRUMB(5);
  motionUpdate();
  CRUMB(6);
  if (!noCell && millis() - lastSampleMs > HX_TIMEOUT_MS && faultCode != F_HX_TIMEOUT) {
    fault(F_HX_TIMEOUT);
    lastSampleMs = millis();                 // re-report at most every HX_TIMEOUT_MS
  }
  CRUMB(7);
  if (millis() - lastDataMs >= 100 && millis() - lastSampleMs > 150) {
    emitData(NAN, 0);                        // heartbeat while the load cell is silent
  }
  CRUMB(8);
  oledTask();                                // run timer display, <= ~0.5 ms per pass
  CRUMB(9);
}
