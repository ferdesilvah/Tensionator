/*
 * nano_loadcell.ino — TEMPORARY load-cell-only firmware for an Arduino Nano (ATmega328P).
 *
 * Stand-in while the UNO R4 is out of action: reads the HX711 and speaks enough of the
 * rig's line protocol (dashboard/rig_protocol.py) that the unmodified dashboard shows force,
 * and its Setup tab's Tare / Calibrate / Get all / Save buttons work. There is NO motor:
 * motion and test commands are refused with an X error line.
 *
 * Wiring:  HX711 VCC -> 5V, GND -> GND, SCK -> D2, DT -> D3.
 *
 * Lines sent (each ends in *HH, XOR checksum of everything before '*'):
 *   D,ms,seq,force_N,raw,0.0000,0.0000,IDLE,0.0,fault     one per HX711 sample
 *   E,ms,BOOT,nano-lc-0.1,PIN,calvalid  /  E,ms,TARED,offset  /  E,ms,CALIBRATED,scale
 *   P,key,value    K,CMD    X,CMD,reason
 * force_N = (raw - offset) / scale, same convention as the R4 firmware.
 */
#include <EEPROM.h>

#define FW_VERSION "nano-lc-0.1"
#define SCK_PIN 2
#define DT_PIN  3

static const uint8_t  AVG_SAMPLES  = 20;     // samples averaged by TARE / CAL (as on the R4)
static const uint16_t TIMEOUT_MS   = 500;    // no valid sample this long -> HX_TIMEOUT
static const uint16_t CFG_MAGIC    = 0x4C43; // "LC"

struct Cfg { uint16_t magic; int32_t offset; float scale; uint8_t calValid; };
static Cfg cfg;

static uint32_t seq = 0, lastSampleMs = 0, lastStaleMs = 0;
static int32_t  raw = 0, lastRaw = 0x7FFFFFFF;
static uint8_t  sameCount = 0;
static bool     haveSample = false;
static const char* fault = "NONE";

static enum { M_IDLE, M_TARE, M_CAL } mode = M_IDLE;
static int64_t avgSum = 0;
static uint8_t avgN = 0;
static float   calKnownN = 0;

// ------------------------------------------------------------------ output framing
static char    obuf[96];
static uint8_t olen;
static void oBegin(char t) { olen = 0; obuf[olen++] = t; }
static void oRaw(const char* s) { while (*s && olen < sizeof(obuf) - 4) obuf[olen++] = *s++; }
static void oStr(const char* s) { oRaw(","); oRaw(s); }
static void oLong(long v) { char b[12]; ltoa(v, b, 10); oStr(b); }
static void oFloat(float v, uint8_t dp) {
  char b[20];
  dtostrf(v, 1, dp, b);
  char* p = b; while (*p == ' ') p++;
  oStr(p);
}
static void oEnd() {
  uint8_t cs = 0;
  for (uint8_t i = 0; i < olen; i++) cs ^= (uint8_t)obuf[i];
  static const char hex[] = "0123456789ABCDEF";
  obuf[olen++] = '*'; obuf[olen++] = hex[cs >> 4]; obuf[olen++] = hex[cs & 15];
  Serial.write((const uint8_t*)obuf, olen);
  Serial.write('\n');
}
static void ev(const char* name) { oBegin('E'); oLong(millis()); oStr(name); }
static void sendOk(const char* c) { oBegin('K'); oStr(c); oEnd(); }
static void sendErr(const char* c, const char* why) { oBegin('X'); oStr(c); oStr(why); oEnd(); }

// ------------------------------------------------------------------ config
static void saveCfg() { EEPROM.put(0, cfg); }
static void loadCfg() {
  EEPROM.get(0, cfg);
  if (cfg.magic != CFG_MAGIC || !(fabs(cfg.scale) >= 1.0f) || isnan(cfg.scale)) {
    cfg.magic = CFG_MAGIC; cfg.offset = 0; cfg.scale = 2000.0f; cfg.calValid = 0;
  }
}
static void printParams() {
  oBegin('P'); oStr("fw"); oStr(FW_VERSION); oEnd();
  oBegin('P'); oStr("offset"); oLong(cfg.offset); oEnd();
  oBegin('P'); oStr("scale"); oFloat(cfg.scale, 3); oEnd();
  oBegin('P'); oStr("calvalid"); oLong(cfg.calValid); oEnd();
  oBegin('P'); oStr("motor"); oStr("none"); oEnd();
}

// ------------------------------------------------------------------ HX711
// 24 data bits + 1 pulse = channel A, gain 128. Interrupts masked per bit so SCK is never
// high > 60 us (which would power the HX711 down).
static bool hxRead(int32_t& out) {
  uint32_t v = 0;
  for (uint8_t i = 0; i < 25; i++) {
    noInterrupts();
    digitalWrite(SCK_PIN, HIGH);
    delayMicroseconds(1);
    digitalWrite(SCK_PIN, LOW);
    interrupts();
    delayMicroseconds(1);
    if (i < 24) v = (v << 1) | (digitalRead(DT_PIN) ? 1u : 0u);
  }
  // A live HX711 releases DT (high) right after the 25th clock; a floating/stuck line won't.
  bool released = digitalRead(DT_PIN) == HIGH;
  if (v & 0x800000UL) v |= 0xFF000000UL;   // sign-extend 24 -> 32 bit
  out = (int32_t)v;
  return released;
}

static void onSample(int32_t r) {
  raw = r;
  haveSample = true;
  lastSampleMs = millis();
  fault = (r >= 0x7FFFFF || r <= -0x800000) ? "HX_SATURATED" : "NONE";

  if (mode != M_IDLE) {
    avgSum += r;
    if (++avgN >= AVG_SAMPLES) {
      int32_t avg = (int32_t)(avgSum / avgN);
      if (mode == M_TARE) {
        cfg.offset = avg; saveCfg();
        ev("TARED"); oLong(avg); oEnd();
      } else {
        float s = (float)(avg - cfg.offset) / calKnownN;
        if (fabs(s) < 1.0f) { ev("CALFAIL"); oStr("signal too small"); oEnd(); }
        else { cfg.scale = s; cfg.calValid = 1; saveCfg(); ev("CALIBRATED"); oFloat(s, 3); oEnd(); }
      }
      mode = M_IDLE;
    }
  }
  float force = (float)(r - cfg.offset) / cfg.scale;
  oBegin('D'); oLong(lastSampleMs); oLong(++seq); oFloat(force, 2); oLong(r);
  oStr("0.0000"); oStr("0.0000"); oStr("IDLE"); oStr("0.0"); oStr(fault);
  oEnd();
}

// ------------------------------------------------------------------ commands
static char    ibuf[64];
static uint8_t ilen = 0;

static void command(char* line) {
  char* star = strrchr(line, '*');               // optional checksum suffix
  if (star) {
    uint8_t cs = 0;
    for (char* p = line; p < star; p++) cs ^= (uint8_t)*p;
    if (strtoul(star + 1, NULL, 16) != cs) { sendErr("?", "checksum"); return; }
    *star = 0;
  }
  for (char* p = line; *p; p++) { if (*p == ',') *p = ' '; else *p = toupper(*p); }
  char* tok[4]; uint8_t n = 0;
  for (char* t = strtok(line, " \t\r"); t && n < 4; t = strtok(NULL, " \t\r")) tok[n++] = t;
  if (!n) return;
  const char* c = tok[0];

  if (!strcmp(c, "PING") || !strcmp(c, "CLR")) { sendOk(c); return; }
  if (!strcmp(c, "STOP") || !strcmp(c, "ESTOP") || !strcmp(c, "OFF")) {
    mode = M_IDLE; sendOk(c); return;                 // nothing moves; always safe to ack
  }
  if (!strcmp(c, "GET")) { printParams(); sendOk(c); return; }
  if (!strcmp(c, "SAVE")) { saveCfg(); sendOk(c); return; }
  if (!strcmp(c, "TARE")) {
    if (!haveSample) { sendErr(c, "no load cell data"); return; }
    avgSum = 0; avgN = 0; mode = M_TARE; sendOk(c); return;
  }
  if (!strcmp(c, "CAL")) {
    float a = n > 1 ? atof(tok[1]) : 0;
    if (!haveSample) { sendErr(c, "no load cell data"); return; }
    if (a < 10) { sendErr(c, "usage: CAL <known_N >= 10>"); return; }
    calKnownN = a; avgSum = 0; avgN = 0; mode = M_CAL; sendOk(c); return;
  }
  if (!strcmp(c, "SET") && n >= 3 && !strcmp(tok[1], "SCALE")) {
    float s = atof(tok[2]);
    if (fabs(s) < 1.0f) { sendErr(c, "scale too small"); return; }
    cfg.scale = s; cfg.calValid = 1; sendOk(c); return;
  }
  sendErr(c, "load-cell-only firmware (no motor)");
}

// ------------------------------------------------------------------ main
void setup() {
  pinMode(SCK_PIN, OUTPUT);
  digitalWrite(SCK_PIN, LOW);
  pinMode(DT_PIN, INPUT_PULLUP);   // a disconnected DT reads high -> HX_TIMEOUT, not fake data
  Serial.begin(115200);
  loadCfg();
  // Opening the port resets a classic Nano, so the host's first GET is usually eaten by
  // the bootloader: announce ourselves and send the parameters unprompted.
  ev("BOOT"); oStr(FW_VERSION); oStr("PIN"); oLong(cfg.calValid); oEnd();
  printParams();
  lastSampleMs = lastStaleMs = millis();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (ilen) { ibuf[ilen] = 0; command(ibuf); ilen = 0; }
    } else if (ilen < sizeof(ibuf) - 1) {
      ibuf[ilen++] = ch;
    }
  }

  if (digitalRead(DT_PIN) == LOW) {              // conversion ready
    int32_t r;
    bool released = hxRead(r);
    if (r == lastRaw) { if (sameCount < 255) sameCount++; } else sameCount = 0;
    lastRaw = r;
    if (released && sameCount < 50) onSample(r);   // real noise never repeats 50x
  }

  uint32_t now = millis();
  if (now - lastSampleMs > TIMEOUT_MS && now - lastStaleMs >= 200) {
    // Keep the dashboard's plot alive and make the problem obvious: force reads NaN.
    lastStaleMs = now;
    fault = "HX_TIMEOUT";
    oBegin('D'); oLong(now); oLong(++seq); oStr("nan"); oLong(raw);
    oStr("0.0000"); oStr("0.0000"); oStr("IDLE"); oStr("0.0"); oStr(fault);
    oEnd();
  }
}
