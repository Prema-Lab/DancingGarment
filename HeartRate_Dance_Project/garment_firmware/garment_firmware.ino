/*
  garment_firmware.ino  --  heart-rate responsive garment
  Board   : Arduino Uno R4 WiFi   (Boards Manager -> "Arduino UNO R4 Boards")
  Library : Adafruit NeoPixel 1.12 or newer
  WiFi    : network name and password in arduino_secrets.h (2.4 GHz only)

  Hardware
    Serial1 (D0 RX, D1 TX)  -> serial bus servo adapter -> 2 x Feetech STS3215 (7.4 V)
        ID 1  corset motor : multi-turn position mode, tightens the corset
        ID 2  arm motor    : wheel (continuous) mode, spins the fabric arm
    D6                      -> 7 daisy-chained NeoPixel Jewels (7 LEDs each)
    A0 / A1                 -> left / right force sensors, each from the pin to GND
    The divider's other half (C,fp,<mode>):
      fp=0  external resistors from A0 / A1 to 5 V
      fp=1  D2 / D3 jumpered to A0 / A1, their internal pull-ups on
      fp=2  A0 / A1's own internal pull-ups (EXPERIMENTAL). analogRead() on the Uno R4 rewrites the pin
            configuration and clears the pull-up, so in this mode the sketch sets "analog + pull-up" itself
            and starts the ADC directly. Works only if the RA4M1 keeps the pull-up connected in analog mode:
            check that an unconnected A0 reads full scale.

  The laptop (dashboard.py) does all heart-rate maths. This sketch only executes
  set-points, enforces limits, watches for faults and streams measurements back.

  Text protocol, one line per command, identical over WiFi (TCP 2323) and USB (115200 baud):
    ?                         -> READY GARMENT ...
    S,seq,corsetGoal,armSpeed,ledPeriodMs
                              run set-point. corsetGoal = servo steps from neutral (clamped between 0
                              and the travel cv; ignored until NEUTRAL), armSpeed in steps/s (signed, clamped), ledPeriodMs
                              = one colour pulse (0 = static colour A). Must keep arriving: after
                              `wd` ms without one the arm stops and the corset returns to neutral.
    C,key,value[,value,value] configuration (see applyConfig()); answers OK C key
    N                         idle: arm stop, corset to neutral
    J,steps                   jog the corset (idle only, +-1024 steps max per command)
    NEUTRAL                   the corset's present position is neutral (idle only). Needed after every
                              power-up: the servo forgets its turn count. C,cv,steps sets the travel.
    TQ,0 / TQ,1               release / re-enable torque on both motors (idle only)
    X                         emergency stop (latched): arm stop, corset to neutral
    R                         reset a latched fault (re-initialises the motors)
  Every `tp` ms the board sends
    T,ms,seq,adcL10,adcR10,pos1,spd1,load1,cur1,pos2,spd2,load2,cur2,volt_dV,temp1,temp2,
      corsetGoal,armCmd,ledLimitPct,flags,fault
  and FAULT,code,text once when a fault latches.
*/

#include <Adafruit_NeoPixel.h>
#include <WiFiS3.h>
#include "Arduino_LED_Matrix.h"
#include "arduino_secrets.h"

// ---------------- hardware ----------------
const uint8_t  LED_PIN        = 6;
const uint8_t  NUM_RINGS      = 7;
const uint8_t  LEDS_PER_RING  = 7;
const uint8_t  FSR_L_PIN      = A0;
const uint8_t  FSR_R_PIN      = A1;
const uint8_t  PULLUP_L_PIN   = 2;         // jumper to A0
const uint8_t  PULLUP_R_PIN   = 3;         // jumper to A1
const uint8_t  CORSET_ID      = 1;
const uint8_t  ARM_ID         = 2;
const long     SERVO_BAUD     = 1000000;   // STS3215 factory default
const long     USB_BAUD       = 115200;
const uint16_t TCP_PORT       = 2323;
const uint16_t UDP_PORT       = 2324;
const unsigned long WIFI_RETRY_MS = 15000;
const uint8_t  ADC_BITS       = 12;        // 0..4095

// ------------- absolute limits (the dashboard can never exceed these) -------------
// The corset servo runs in multi-turn position mode (angle limits 0/0): goals up to about +-7.5 turns.
// It forgets its turn count when it loses power, so neutral must be set again after every power-up.
const int      CORSET_MIN_POS     = -28000;
const int      CORSET_MAX_POS     = 28000;
const int      CORSET_MAX_TRAVEL  = 20480; // steps between neutral and max (5 turns)
const int      CORSET_JOG_MAX     = 1024;  // 90 deg per jog command
const int      CORSET_JUMP        = 1500;  // a bigger jump between two readings = servo restarted, position lost
const int      ARM_ABS_MAX_SPEED  = 3400;  // steps/s (~50 rpm)
const uint16_t LED_ABS_MAX_MA     = 3000;
const unsigned long WATCHDOG_ABS_MAX_MS = 5000;
const unsigned long BUS_TIMEOUT_US = 4000;

// ---------------- configuration (defaults are deliberately timid) ----------------
struct Config {
  int      cn = 2048;                   // corset neutral position (set with NEUTRAL, this power-up only)
  int      cv = 0;                      // corset travel neutral -> max, signed steps (0 = no travel allowed)
  bool     corsetCal = false;           // neutral has been set since the servo powered up
  uint16_t cs = 500;                    // corset move speed, steps/s
  uint8_t  ca = 20;                     // corset acceleration, x100 steps/s^2
  uint16_t ct = 500;                    // corset torque limit, 0..1000 (0.1 %)
  uint16_t co = 900;                    // corset overload trip, |load| 0..1000 for 2 s (0 = off)
  uint16_t am = 3000;                   // arm max speed, steps/s
  uint8_t  aa = 30;                     // arm acceleration, x100 steps/s^2
  uint16_t at = 700;                    // arm torque limit
  uint8_t  la[3] = {255, 255, 255};     // LED colour A (white)
  uint8_t  lb[3] = {255, 90, 90};       // LED colour B (light red)
  uint8_t  lv = 120;                    // LED brightness 0..255
  uint16_t lw = 51;                     // wave: phase step between rings, degrees
  uint8_t  ld = 0;                      // brightness dip at colour A, %
  uint16_t lm = 1500;                   // LED current cap, mA
  bool     lo = true;                   // LEDs on
  uint16_t si = 3000;                   // max total servo current, mA (sustained 0.5 s)
  uint8_t  sv = 60;                     // min servo voltage, 0.1 V (sustained 2 s)
  uint8_t  st = 65;                     // max servo temperature, C
  unsigned long wd = 1500;              // set-point watchdog, ms
  uint16_t tp = 50;                     // telemetry period, ms
  uint8_t  fp = 1;                      // force divider pull-up: 0 external, 1 D2/D3, 2 A0/A1 own (see top)
} cfg;

// ---------------- state ----------------
enum Fault : uint8_t { F_NONE = 0, F_ESTOP, F_M1_COMMS, F_M2_COMMS, F_OVERCURRENT,
                       F_UNDERVOLT, F_OVERTEMP, F_CORSET_OVERLOAD, F_ARM_STALL, F_SERVO_ERROR, F_CORSET_LOST };
const char *FAULT_TEXT[] = {"none", "emergency stop", "corset motor not answering",
  "arm motor not answering", "servo current too high", "supply voltage too low",
  "servo too hot", "corset overload", "arm stalled", "servo reported an error",
  "corset position lost (servo restarted?): set neutral again"};

struct Servo {
  int pos = 0, speed = 0, load = 0, current = 0;
  uint8_t volt = 0, temp = 0, status = 0;      // temp = median of the last 5 readings (isolated spikes ignored)
  uint8_t tbuf[5] = {0}, tn = 0;
  bool ok = false;
  uint8_t fails = 0;
};
Servo corset, arm;

uint8_t  fault = F_NONE;
long     seq = -1;
int      runGoal = 0, runArm = 0;     // last S command (corset goal = steps from neutral)
uint16_t runLed = 0;
unsigned long lastS = 0;
bool     running = false;
int      idleGoal = 2048;               // where the corset sits when not running
int      lastCorsetPos = 0; bool haveCorsetPos = false;   // for the position-jump check
int      sentGoal = -1, sentArm = 99999; // last values written to the servos
bool     torqueOn = false;
uint8_t  ledLimitPct = 100;
bool     ledDirty = true;

unsigned long sinceCurrent = 0, sinceVolt = 0, sinceTemp = 0, sinceCorsetLoad = 0,
              sinceStall = 0, sinceServoErr = 0;
unsigned long lastTelem = 0, lastAdc = 0, lastLed = 0, lastUsbCmd = 0;
uint32_t adcSumL = 0, adcSumR = 0; uint16_t adcN = 0;

Adafruit_NeoPixel strip((uint16_t)NUM_RINGS * LEDS_PER_RING, LED_PIN, NEO_GRB + NEO_KHZ800);
float ledPhase = 0;

struct LineReader { char buf[96]; uint8_t len = 0; bool overflow = false; };
LineReader usbLine, netLine;

WiFiServer server(TCP_PORT);
WiFiClient client;
WiFiUDP    udp;
ArduinoLEDMatrix matrix;
bool netUp = false, wifiEnabled = true, replyToNet = false;
unsigned long lastWifiTry = 0, lastWifiCheck = 0, lastUdpPoll = 0;

// =====================================================================
//  Feetech STS bus (half duplex, handled by the adapter)
// =====================================================================
const uint8_t REG_MIN_ANGLE = 0x09, REG_MODE = 0x21, REG_TORQUE = 0x28, REG_ACC = 0x29, REG_TORQUE_LIMIT = 0x30,
              REG_LOCK = 0x37, REG_PRESENT = 0x38;

bool busReceive(uint8_t id, uint8_t n, uint8_t *data, const uint8_t *sent, uint8_t sentLen) {
  uint8_t buf[40];
  uint8_t state = 0, idx = 0, need = 0;
  unsigned long t0 = micros();
  while (micros() - t0 < BUS_TIMEOUT_US) {
    if (!Serial1.available()) continue;
    uint8_t c = Serial1.read();
    switch (state) {
      case 0: if (c == 0xFF) state = 1; break;
      case 1: state = (c == 0xFF) ? 2 : 0; break;
      case 2: if (c == 0xFF) break;                 // tolerate extra 0xFF
              buf[0] = c; state = 3; break;
      case 3: buf[1] = c; need = c + 2; idx = 2;    // id, len, then len bytes
              state = (c >= 2 && need <= sizeof buf) ? 4 : 0; break;
      case 4: {
        buf[idx++] = c;
        if (idx < need) break;
        state = 0;
        if (sentLen == need + 2 && memcmp(buf, sent + 2, need) == 0) break;   // our own echo
        uint8_t sum = 0;
        for (uint8_t i = 0; i < need - 1; i++) sum += buf[i];
        if ((uint8_t)~sum != buf[need - 1] || buf[0] != id || buf[1] != n + 2) break;
        for (uint8_t i = 0; i < n; i++) data[i] = buf[3 + i];
        return true;
      }
    }
  }
  return false;
}

void busSend(const uint8_t *pkt, uint8_t len) {
  while (Serial1.available()) Serial1.read();
  Serial1.write(pkt, len);
  Serial1.flush();
}

bool busWrite(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t n) {
  uint8_t pkt[24];
  pkt[0] = 0xFF; pkt[1] = 0xFF; pkt[2] = id; pkt[3] = n + 3; pkt[4] = 0x03; pkt[5] = addr;
  uint8_t sum = id + pkt[3] + 0x03 + addr;
  for (uint8_t i = 0; i < n; i++) { pkt[6 + i] = data[i]; sum += data[i]; }
  pkt[6 + n] = ~sum;
  busSend(pkt, n + 7);
  return busReceive(id, 0, NULL, pkt, n + 7);
}

bool busRead(uint8_t id, uint8_t addr, uint8_t n, uint8_t *out) {
  uint8_t pkt[8] = {0xFF, 0xFF, id, 4, 0x02, addr, n, 0};
  pkt[7] = ~(uint8_t)(id + 4 + 0x02 + addr + n);
  busSend(pkt, 8);
  return busReceive(id, n, out, pkt, 8);
}

bool write1(uint8_t id, uint8_t addr, uint8_t v) { return busWrite(id, addr, &v, 1); }
bool write2(uint8_t id, uint8_t addr, uint16_t v) {
  uint8_t d[2] = {(uint8_t)(v & 0xFF), (uint8_t)(v >> 8)};
  return busWrite(id, addr, d, 2);
}
uint16_t signMag(int v) { return v < 0 ? ((uint16_t)(-v) | 0x8000) : (uint16_t)v; }
int fromSignMag(uint16_t v, uint16_t bit) { return (v & bit) ? -(int)(v & (bit - 1)) : (int)(v & (bit - 1)); }

// acc, goal position, goal time (0), goal speed -- one write starting at 0x29
bool writeMotion(uint8_t id, int pos, int speed, uint8_t acc) {
  uint16_t p = signMag(pos), s = signMag(speed);
  uint8_t d[7] = {acc, (uint8_t)(p & 0xFF), (uint8_t)(p >> 8), 0, 0, (uint8_t)(s & 0xFF), (uint8_t)(s >> 8)};
  return busWrite(id, REG_ACC, d, 7);
}

bool readServo(uint8_t id, Servo &s) {
  uint8_t b[15];
  if (!busRead(id, REG_PRESENT, 15, b)) { if (s.fails < 255) s.fails++; s.ok = s.fails < 3 && s.ok; return false; }
  s.pos     = fromSignMag(b[0] | (b[1] << 8), 0x8000);
  s.speed   = fromSignMag(b[2] | (b[3] << 8), 0x8000);
  s.load    = fromSignMag(b[4] | (b[5] << 8), 0x0400);
  s.volt    = b[6];
  s.tbuf[s.tn++ % 5] = b[7];                       // the STS3215 occasionally reports one-off spikes (37 -> 61 -> 37 C)
  uint8_t k = s.tn < 5 ? s.tn : 5, t[5];
  memcpy(t, s.tbuf, k);
  for (uint8_t i = 1; i < k; i++) for (uint8_t j = i; j > 0 && t[j - 1] > t[j]; j--) { uint8_t x = t[j]; t[j] = t[j - 1]; t[j - 1] = x; }
  s.temp    = t[k / 2];
  if (s.tn >= 10) s.tn = 5;                        // keep the index small, buffer stays full
  s.status  = b[9];
  s.current = fromSignMag(b[13] | (b[14] << 8), 0x8000);
  s.fails = 0; s.ok = true;
  return true;
}

bool setMode(uint8_t id, uint8_t mode) {           // EEPROM: only written when different
  uint8_t m;
  if (!busRead(id, REG_MODE, 1, &m)) return false;
  if (m == mode) return true;
  write1(id, REG_TORQUE, 0);
  write1(id, REG_LOCK, 0);
  bool ok = write1(id, REG_MODE, mode);
  write1(id, REG_LOCK, 1);
  return ok;
}

bool setMultiTurn(uint8_t id) {                    // EEPROM: angle limits 0/0 = multi-turn position
  uint8_t b[4];
  if (!busRead(id, REG_MIN_ANGLE, 4, b)) return false;
  if (!(b[0] | b[1] | b[2] | b[3])) return true;
  uint8_t zero[4] = {0, 0, 0, 0};
  write1(id, REG_TORQUE, 0);
  write1(id, REG_LOCK, 0);
  bool ok = busWrite(id, REG_MIN_ANGLE, zero, 4);
  write1(id, REG_LOCK, 1);
  return ok;
}

void setTorque(bool on) {
  if (on) {                                        // hold where it is, never jump
    if (readServo(CORSET_ID, corset)) {
      idleGoal = constrain(corset.pos, CORSET_MIN_POS, CORSET_MAX_POS);
      writeMotion(CORSET_ID, idleGoal, cfg.cs, cfg.ca);
      sentGoal = idleGoal;
    }
    writeMotion(ARM_ID, 0, 0, cfg.aa); sentArm = 0;
  }
  write1(CORSET_ID, REG_TORQUE, on ? 1 : 0);
  write1(ARM_ID, REG_TORQUE, on ? 1 : 0);
  torqueOn = on;
}

void initServos() {
  setMode(CORSET_ID, 0);                           // position
  setMultiTurn(CORSET_ID);
  setMode(ARM_ID, 1);                              // wheel (constant speed)
  write2(CORSET_ID, REG_TORQUE_LIMIT, cfg.ct);
  write2(ARM_ID, REG_TORQUE_LIMIT, cfg.at);
  setTorque(true);
  readServo(CORSET_ID, corset);
  readServo(ARM_ID, arm);
  haveCorsetPos = false;
}

void forgetNeutral() {                             // position frame no longer trusted: hold, never seek
  cfg.corsetCal = false;
  idleGoal = constrain(corset.pos, CORSET_MIN_POS, CORSET_MAX_POS);
}

// =====================================================================
//  outputs and safety
// =====================================================================
void tripFault(uint8_t code, Print &out1) {
  if (fault != F_NONE) return;
  fault = code;
  if (code == F_M1_COMMS || code == F_CORSET_LOST) forgetNeutral();
  idleGoal = cfg.corsetCal ? cfg.cn : idleGoal;
  ledDirty = true;
  char msg[64];
  snprintf(msg, sizeof msg, "FAULT,%u,%s\r\n", code, FAULT_TEXT[code]);
  Serial.write((const uint8_t *)msg, strlen(msg));
  if (netUp && client && client.connected()) client.write((const uint8_t *)msg, strlen(msg));
}

int runGoalSteps() {                               // S offset -> absolute goal between neutral and max
  if (!cfg.corsetCal) return idleGoal;
  int off = constrain(runGoal, min(0, cfg.cv), max(0, cfg.cv));
  return constrain(cfg.cn + off, CORSET_MIN_POS, CORSET_MAX_POS);
}

// Decide what the motors should do now and write only what changed.
void applyOutputs() {
  int goal, armSpd;
  if (running && fault == F_NONE) { goal = runGoalSteps(); armSpd = runArm; }
  else                            { goal = idleGoal;          armSpd = 0; }
  armSpd = constrain(armSpd, -(int)cfg.am, (int)cfg.am);
  if (!torqueOn) return;
  if (goal != sentGoal && corset.ok) { if (writeMotion(CORSET_ID, goal, cfg.cs, cfg.ca)) sentGoal = goal; }
  if (armSpd != sentArm && arm.ok)   { if (writeMotion(ARM_ID, 0, armSpd, cfg.aa)) sentArm = armSpd; }
}

bool sustained(bool cond, unsigned long &since, unsigned long now, unsigned long ms) {
  if (!cond) { since = 0; return false; }
  if (since == 0) since = now | 1;
  return now - since >= ms;
}

void checkSafety(unsigned long now) {
  if (corset.fails == 0) {                         // a restart shifts the reading by whole turns (4096 steps)
    bool jump = haveCorsetPos && abs(corset.pos - lastCorsetPos) > CORSET_JUMP;
    lastCorsetPos = corset.pos; haveCorsetPos = true;
    if (jump) { if (fault != F_NONE) forgetNeutral(); tripFault(F_CORSET_LOST, Serial); return; }
  }
  if (fault != F_NONE) return;
  if (corset.fails >= 5) { tripFault(F_M1_COMMS, Serial); return; }
  if (arm.fails >= 5)    { tripFault(F_M2_COMMS, Serial); return; }
  long mA = (long)(abs(corset.current) + abs(arm.current)) * 65 / 10;   // 6.5 mA per unit
  if (sustained(cfg.si > 0 && mA > cfg.si, sinceCurrent, now, 500)) { tripFault(F_OVERCURRENT, Serial); return; }
  uint8_t v = max(corset.volt, arm.volt);
  if (sustained(v > 0 && v < cfg.sv, sinceVolt, now, 2000)) { tripFault(F_UNDERVOLT, Serial); return; }
  if (sustained(max(corset.temp, arm.temp) > cfg.st, sinceTemp, now, 3000)) { tripFault(F_OVERTEMP, Serial); return; }
  if (sustained(cfg.co > 0 && abs(corset.load) >= (int)cfg.co, sinceCorsetLoad, now, 2000)) { tripFault(F_CORSET_OVERLOAD, Serial); return; }
  bool stall = running && abs(runArm) >= 300 && abs(arm.speed) < abs(runArm) / 4 && abs(arm.load) > 500;
  if (sustained(stall, sinceStall, now, 1000)) { tripFault(F_ARM_STALL, Serial); return; }
  bool servoErr = ((corset.status | arm.status) & 0x2D) != 0;   // voltage, temperature, current, overload
  if (sustained(servoErr, sinceServoErr, now, 1000)) { tripFault(F_SERVO_ERROR, Serial); return; }
}

void updateRunning(unsigned long now) {
  bool r = seq >= 0 && now - lastS < cfg.wd;
  if (running && !r) {                              // set-points stopped coming: back to neutral
    if (cfg.corsetCal) idleGoal = cfg.cn;
    ledDirty = true;
  }
  running = r;
}

// =====================================================================
//  LEDs: colour wave between A and B, one pulse per ledPeriod
// =====================================================================
void renderLeds(unsigned long now) {
  float dt = (now - lastLed) / 1000.0;
  lastLed = now;
  uint16_t period = (running && fault == F_NONE && cfg.lo) ? runLed : 0;
  if (period) { ledPhase += dt * 1000.0 / period; ledPhase -= floor(ledPhase); }
  else if (!ledDirty) return;                       // static: only redraw when something changed
  ledDirty = false;

  uint8_t out[NUM_RINGS][3];
  uint32_t channelSum = 0;
  for (uint8_t i = 0; i < NUM_RINGS; i++) {
    float r, g, b, br = cfg.lv;
    if (!cfg.lo) { r = g = b = 0; }
    else if (fault != F_NONE) { r = 255; g = 0; b = 0; br = cfg.lv / 4 + 4; }   // dim red = fault
    else {
      float mix = 0;
      if (period) {
        float ph = ledPhase - i * cfg.lw / 360.0;   // wave travels from ring 1 outwards
        mix = 0.5 - 0.5 * cos(2 * PI * ph);         // 0 = colour A, 1 = colour B
        br = cfg.lv * (1.0 - cfg.ld / 100.0 * (1.0 - mix));
      }
      r = cfg.la[0] + (cfg.lb[0] - cfg.la[0]) * mix;
      g = cfg.la[1] + (cfg.lb[1] - cfg.la[1]) * mix;
      b = cfg.la[2] + (cfg.lb[2] - cfg.la[2]) * mix;
    }
    out[i][0] = r * br / 255; out[i][1] = g * br / 255; out[i][2] = b * br / 255;
    channelSum += ((uint32_t)out[i][0] + out[i][1] + out[i][2]) * LEDS_PER_RING;
  }
  // ~20 mA per fully-on colour channel, ~1 mA idle per LED
  uint32_t idleMa = (uint32_t)NUM_RINGS * LEDS_PER_RING;
  uint32_t colorMa = channelSum * 20 / 255;
  uint16_t cap = min(cfg.lm, LED_ABS_MAX_MA);
  uint16_t scale256 = 256;
  if (colorMa > 0 && colorMa + idleMa > cap) scale256 = (cap > idleMa ? cap - idleMa : 0) * 256 / colorMa;
  ledLimitPct = scale256 >= 256 ? 100 : scale256 * 100 / 256;
  for (uint8_t i = 0; i < NUM_RINGS; i++) {
    uint8_t rr = (uint16_t)out[i][0] * scale256 >> 8, gg = (uint16_t)out[i][1] * scale256 >> 8,
            bb = (uint16_t)out[i][2] * scale256 >> 8;
    for (uint8_t k = 0; k < LEDS_PER_RING; k++) strip.setPixelColor(i * LEDS_PER_RING + k, rr, gg, bb);
  }
  strip.show();
}

// =====================================================================
//  commands
// =====================================================================
// ---- A0/A1 with their own pull-ups (fp = 2): bypass analogRead(), which clears the pull-up ----
extern ioport_instance_ctrl_t g_ioport_ctrl;
const uint8_t ADC_CH_L = 9, ADC_CH_R = 0;          // A0 = P014 = AN009, A1 = P000 = AN000

void analogPinsWithPullup() {
  analogRead(FSR_L_PIN); analogRead(FSR_R_PIN);    // let the core open the ADC and put both channels in its scan
  const uint32_t cfg = IOPORT_CFG_ANALOG_ENABLE | IOPORT_CFG_PULLUP_ENABLE;
  R_IOPORT_PinCfg(&g_ioport_ctrl, BSP_IO_PORT_00_PIN_14, cfg);
  R_IOPORT_PinCfg(&g_ioport_ctrl, BSP_IO_PORT_00_PIN_00, cfg);
}

void scanWithPullup(uint32_t &l, uint32_t &r) {     // one scan converts A0 and A1, pins untouched
  R_ADC0->ADCSR_b.ADST = 1;
  unsigned long t0 = micros();
  while (R_ADC0->ADCSR_b.ADST && micros() - t0 < 200) {}
  uint8_t hwBits = R_ADC0->ADCER_b.ADPRC == 3 ? 14 : 12;
  l = R_ADC0->ADDR[ADC_CH_L]; r = R_ADC0->ADDR[ADC_CH_R];
  if (hwBits > ADC_BITS) { l >>= hwBits - ADC_BITS; r >>= hwBits - ADC_BITS; }
}

void setForcePullups(uint8_t mode) {
  pinMode(PULLUP_L_PIN, mode == 1 ? INPUT_PULLUP : INPUT);
  pinMode(PULLUP_R_PIN, mode == 1 ? INPUT_PULLUP : INPUT);
  if (mode == 2) analogPinsWithPullup();           // modes 0/1: the next analogRead() clears it again
}

void printReady(Print &out) {
  char ip[20] = "none";
  if (netUp) { IPAddress a = WiFi.localIP(); snprintf(ip, sizeof ip, "%u.%u.%u.%u", a[0], a[1], a[2], a[3]); }
  char msg[160];
  snprintf(msg, sizeof msg, "READY GARMENT 2 ADCMAX=%u FP=%u RINGS=%u M1=%s M2=%s FAULT=%u CAL=%u CN=%d CV=%d IP=%s\r\n",
           (1u << ADC_BITS) - 1, cfg.fp, NUM_RINGS, corset.ok ? "ok" : "none", arm.ok ? "ok" : "none", fault,
           cfg.corsetCal ? 1 : 0, cfg.cn, cfg.cv, ip);
  out.write((const uint8_t *)msg, strlen(msg));
}

void reply(Print &out, const char *s) {
  char msg[96];
  snprintf(msg, sizeof msg, "%s\r\n", s);
  out.write((const uint8_t *)msg, strlen(msg));
}

bool applyConfig(char *key, long *v, uint8_t n) {
  if (n < 1) return false;
  long x = v[0];
  if (!strcmp(key, "cv")) cfg.cv = constrain(x, -CORSET_MAX_TRAVEL, CORSET_MAX_TRAVEL);
  else if (!strcmp(key, "cs")) cfg.cs = constrain(x, 20, 3000);
  else if (!strcmp(key, "ca")) cfg.ca = constrain(x, 1, 254);
  else if (!strcmp(key, "ct")) { cfg.ct = constrain(x, 50, 1000); write2(CORSET_ID, REG_TORQUE_LIMIT, cfg.ct); }
  else if (!strcmp(key, "co")) cfg.co = constrain(x, 0, 1000);
  else if (!strcmp(key, "am")) cfg.am = constrain(x, 0, ARM_ABS_MAX_SPEED);
  else if (!strcmp(key, "aa")) cfg.aa = constrain(x, 1, 254);
  else if (!strcmp(key, "at")) { cfg.at = constrain(x, 50, 1000); write2(ARM_ID, REG_TORQUE_LIMIT, cfg.at); }
  else if (!strcmp(key, "la") && n == 3) for (uint8_t i = 0; i < 3; i++) cfg.la[i] = constrain(v[i], 0, 255);
  else if (!strcmp(key, "lb") && n == 3) for (uint8_t i = 0; i < 3; i++) cfg.lb[i] = constrain(v[i], 0, 255);
  else if (!strcmp(key, "lv")) cfg.lv = constrain(x, 0, 255);
  else if (!strcmp(key, "lw")) cfg.lw = ((x % 360) + 360) % 360;
  else if (!strcmp(key, "ld")) cfg.ld = constrain(x, 0, 100);
  else if (!strcmp(key, "lm")) cfg.lm = constrain(x, 100, LED_ABS_MAX_MA);
  else if (!strcmp(key, "lo")) cfg.lo = x != 0;
  else if (!strcmp(key, "si")) cfg.si = constrain(x, 200, 10000);
  else if (!strcmp(key, "sv")) cfg.sv = constrain(x, 0, 120);
  else if (!strcmp(key, "st")) cfg.st = constrain(x, 30, 75);
  else if (!strcmp(key, "wd")) cfg.wd = constrain(x, 200, (long)WATCHDOG_ABS_MAX_MS);
  else if (!strcmp(key, "tp")) cfg.tp = constrain(x, 20, 1000);
  else if (!strcmp(key, "fp")) { cfg.fp = constrain(x, 0, 2); setForcePullups(cfg.fp); }
  else return false;
  ledDirty = true;
  return true;
}

void handleLine(char *s, Print &out) {
  if (!strcmp(s, "?")) { printReady(out); return; }
  char *tok[8]; uint8_t nt = 0;
  for (char *t = strtok(s, ","); t && nt < 8; t = strtok(NULL, ",")) tok[nt++] = t;
  if (nt == 0) return;
  const char *cmd = tok[0];
  bool idle = !running;

  if (!strcmp(cmd, "S") && nt == 5) {
    if (fault != F_NONE) return;                    // ignored until reset; telemetry shows why
    seq = atol(tok[1]); runGoal = atoi(tok[2]); runArm = atoi(tok[3]);
    runLed = constrain(atol(tok[4]), 0, 20000);
    if (runLed > 0 && runLed < 150) runLed = 150;
    lastS = millis();
    if (!running) ledDirty = true;
    running = true;
    applyOutputs();
  }
  else if (!strcmp(cmd, "C") && nt >= 3) {
    long v[3]; uint8_t n = 0;
    for (uint8_t i = 2; i < nt && n < 3; i++) v[n++] = atol(tok[i]);
    char buf[24]; snprintf(buf, sizeof buf, applyConfig(tok[1], v, n) ? "OK C %s" : "ERR C %s", tok[1]);
    reply(out, buf);
  }
  else if (!strcmp(cmd, "N")) {
    seq = -1; running = false; runArm = 0;
    if (cfg.corsetCal) idleGoal = cfg.cn;
    ledDirty = true; applyOutputs(); reply(out, "OK N");
  }
  else if (!strcmp(cmd, "J") && nt == 2) {
    if (!idle || fault != F_NONE || !torqueOn) { reply(out, "ERR J only when idle, no fault, torque on"); return; }
    int st = constrain(atoi(tok[1]), -CORSET_JOG_MAX, CORSET_JOG_MAX);
    int lo = CORSET_MIN_POS, hi = CORSET_MAX_POS;
    if (cfg.corsetCal) { lo = max(lo, cfg.cn - CORSET_MAX_TRAVEL); hi = min(hi, cfg.cn + CORSET_MAX_TRAVEL); }
    idleGoal = constrain(idleGoal + st, lo, hi);
    applyOutputs(); reply(out, "OK J");
  }
  else if (!strcmp(cmd, "NEUTRAL")) {               // the corset is relaxed here: neutral for this power-up
    if (!idle || fault != F_NONE) { reply(out, "ERR NEUTRAL only when idle, no fault"); return; }
    if (!readServo(CORSET_ID, corset)) { reply(out, "ERR NEUTRAL corset motor not answering"); return; }
    cfg.cn = constrain(corset.pos, CORSET_MIN_POS, CORSET_MAX_POS);
    cfg.corsetCal = true;
    idleGoal = cfg.cn;
    applyOutputs();
    char buf[32]; snprintf(buf, sizeof buf, "OK NEUTRAL %d", cfg.cn); reply(out, buf);
  }
  else if (!strcmp(cmd, "TQ") && nt == 2) {
    if (!idle) { reply(out, "ERR TQ only when idle"); return; }
    setTorque(atoi(tok[1]) != 0); reply(out, torqueOn ? "OK TQ 1" : "OK TQ 0");
  }
  else if (!strcmp(cmd, "X")) {
    tripFault(F_ESTOP, out); running = false; seq = -1; applyOutputs(); reply(out, "OK X");
  }
  else if (!strcmp(cmd, "R")) {
    fault = F_NONE; seq = -1; running = false;
    corset.fails = arm.fails = 0;
    sinceCurrent = sinceVolt = sinceTemp = sinceCorsetLoad = sinceStall = sinceServoErr = 0;
    initServos();
    if (cfg.corsetCal) idleGoal = cfg.cn;              // neutral survives a reset unless the corset was lost
    sentGoal = -1; sentArm = 99999; ledDirty = true;
    applyOutputs(); printReady(out);
  }
  else if (!strcmp(cmd, "P")) { /* keep-alive: just selects where telemetry goes */ }
  else reply(out, "ERR unknown command");
}

void feed(LineReader &L, char c, Print &out) {
  if (c == '\n' || c == '\r') {
    if (L.overflow) reply(out, "ERR line too long");
    else if (L.len > 0) { L.buf[L.len] = '\0'; handleLine(L.buf, out); }
    L.len = 0; L.overflow = false;
  } else if (L.overflow) {
  } else if (L.len < sizeof(L.buf) - 1) L.buf[L.len++] = c;
  else L.overflow = true;
}

void sendTelemetry(unsigned long now) {
  long aL = adcN ? (long)(adcSumL * 10 / adcN) : -1, aR = adcN ? (long)(adcSumR * 10 / adcN) : -1;
  adcSumL = adcSumR = 0; adcN = 0;
  uint8_t flags = (running ? 1 : 0) | (cfg.corsetCal ? 2 : 0) | (corset.ok ? 4 : 0) | (arm.ok ? 8 : 0) |
                  (torqueOn ? 16 : 0) | (netUp ? 32 : 0);
  int armCmd = (running && fault == F_NONE) ? constrain(runArm, -(int)cfg.am, (int)cfg.am) : 0;
  char msg[180];
  snprintf(msg, sizeof msg, "T,%lu,%ld,%ld,%ld,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%d,%d,%u,%u,%u\r\n",
           now, seq, aL, aR, corset.pos, corset.speed, corset.load, corset.current,
           arm.pos, arm.speed, arm.load, arm.current, max(corset.volt, arm.volt), corset.temp, arm.temp,
           sentGoal, armCmd, ledLimitPct, flags, fault);
  if (replyToNet) { if (netUp && client && client.connected()) client.write((const uint8_t *)msg, strlen(msg)); }
  else Serial.write((const uint8_t *)msg, strlen(msg));
}

// =====================================================================
//  WiFi (same scheme as led_ring.ino: IP on the LED matrix, UDP discovery)
// =====================================================================
const uint8_t DIGITS[10][5] = {
  {7,5,5,5,7}, {2,6,2,2,7}, {7,1,7,4,7}, {7,1,7,1,7}, {5,5,7,1,1},
  {7,4,7,1,7}, {7,4,7,5,7}, {7,1,1,1,1}, {7,5,7,5,7}, {7,5,7,1,7}};

void showMatrix(const char *text) {
  uint8_t frame[8][12] = {};
  uint8_t n = strlen(text);
  int x = (12 - (4 * n - 1)) / 2;
  for (uint8_t i = 0; i < n; i++, x += 4) {
    char ch = text[i];
    for (uint8_t row = 0; row < 5; row++) {
      uint8_t bits = 0;
      if (ch >= '0' && ch <= '9') bits = DIGITS[ch - '0'][row];
      else if (ch == '-')         bits = row == 2 ? 7 : 0;
      else if (ch == 'x')         bits = row == 2 ? 2 : 5;
      for (uint8_t col = 0; col < 3; col++)
        if (bits & (4 >> col)) frame[1 + row][x + col] = 1;
    }
  }
  matrix.renderBitmap(frame, 8, 12);
}

void safeForBlocking() {                           // joining WiFi blocks for seconds: park the motors
  running = false; seq = -1;
  if (cfg.corsetCal) idleGoal = cfg.cn;
  applyOutputs();
}

void joinWifi() {
  lastWifiTry = millis();
  if (!wifiEnabled) return;
  if (WiFi.status() == WL_NO_MODULE) { Serial.println(F("WIFI no module")); showMatrix("x"); wifiEnabled = false; return; }
  safeForBlocking();
  showMatrix("--");
  Serial.print(F("WIFI joining ")); Serial.println(F(SECRET_SSID));
#ifdef SECRET_STATIC_IP
  WiFi.config(IPAddress(SECRET_STATIC_IP));
#endif
  WiFi.begin(SECRET_SSID, SECRET_PASS);
  unsigned long t = millis();
  while (WiFi.status() == WL_CONNECTED && WiFi.localIP() == IPAddress(0, 0, 0, 0) && millis() - t < 5000) delay(100);
  netUp = WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0, 0, 0, 0);
  if (!netUp) { Serial.println(F("WIFI failed, will retry")); showMatrix("x"); return; }
  server.begin();
  udp.begin(UDP_PORT);
  IPAddress ip = WiFi.localIP();
  Serial.print(F("WIFI ")); Serial.print(ip); Serial.print(':'); Serial.println(TCP_PORT);
  char last[4]; snprintf(last, sizeof last, "%u", ip[3]);
  showMatrix(last);
}

void pollNetwork(unsigned long now) {
  if (now - lastWifiCheck >= 2000) {
    lastWifiCheck = now;
    if (netUp && WiFi.status() != WL_CONNECTED) { netUp = false; client.stop(); showMatrix("--"); }
  }
  if (!netUp) {
    // Retry only while nobody is driving the garment over USB (joining blocks the loop).
    bool usbBusy = now - lastUsbCmd < 10000;
    if (!usbBusy && now - lastWifiTry >= WIFI_RETRY_MS) joinWifi();
    return;
  }
  WiFiClient fresh = server.accept();
  if (fresh) { if (client) client.stop(); client = fresh; netLine.len = 0; }
  if (client) {
    int n = client.available();
    if (n > 0) {
      uint8_t buf[96];
      n = client.read(buf, min(n, (int)sizeof buf));
      for (int i = 0; i < n; i++) {
        if (buf[i] == '\n') replyToNet = true;
        feed(netLine, (char)buf[i], client);
      }
    } else if (!client.connected()) { client.stop(); netLine.len = 0; replyToNet = false; }
  }
  if (now - lastUdpPoll >= 200) {
    lastUdpPoll = now;
    if (udp.parsePacket() > 0) {
      char q[16] = {};
      udp.read((uint8_t *)q, sizeof q - 1);
      if (strncmp(q, "GARMENT?", 8) == 0) {
        char ans[48]; IPAddress ip = WiFi.localIP();
        snprintf(ans, sizeof ans, "GARMENT %u.%u.%u.%u %u", ip[0], ip[1], ip[2], ip[3], TCP_PORT);
        udp.beginPacket(udp.remoteIP(), udp.remotePort());
        udp.write((const uint8_t *)ans, strlen(ans));
        udp.endPacket();
      }
    }
  }
}

// =====================================================================
void setup() {
  Serial.begin(USB_BAUD);
  Serial1.begin(SERVO_BAUD);
  analogReadResolution(ADC_BITS);
  setForcePullups(cfg.fp);
  strip.begin(); strip.clear(); strip.show();
  matrix.begin();
  delay(300);                                      // let the servos boot
  initServos();
  if (!corset.ok) tripFault(F_M1_COMMS, Serial);
  else if (!arm.ok) tripFault(F_M2_COMMS, Serial);
  wifiEnabled = strcmp(SECRET_SSID, "YOUR_WIFI_NAME") != 0;
  printReady(Serial);
  joinWifi();
  lastLed = millis();
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') { replyToNet = false; lastUsbCmd = millis(); }
    feed(usbLine, c, Serial);
  }
  unsigned long now = millis();
  pollNetwork(now);

  now = millis();
  if (now - lastAdc >= 2) {                        // ~500 Hz, averaged per telemetry frame
    lastAdc = now;
    // The pull-up divider is high impedance (tens of kOhm): after switching channels, throw away the
    // first conversion so the ADC's sampling capacitor isn't still holding the other sensor's voltage.
    if (cfg.fp == 2) {
      uint32_t l, r;
      scanWithPullup(l, r); scanWithPullup(l, r);  // second scan: inputs have settled
      adcSumL += l; adcSumR += r;
    } else {
      analogRead(FSR_L_PIN); adcSumL += analogRead(FSR_L_PIN);
      analogRead(FSR_R_PIN); adcSumR += analogRead(FSR_R_PIN);
    }
    adcN++;
  }
  if (now - lastTelem >= cfg.tp) {
    lastTelem = now;
    updateRunning(now);
    readServo(CORSET_ID, corset);
    readServo(ARM_ID, arm);
    checkSafety(now);
    applyOutputs();
    sendTelemetry(now);
  }
  now = millis();
  if (now - lastLed >= 20) renderLeds(now);        // never during a servo transaction
}
