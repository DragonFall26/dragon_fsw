// ============================================================================
//  flight.ino  -  hardware layer (Josh)
//
//  Sequence (altitude = GPS altitude above the pad reference):
//
//    PAD        power on, sitting on the ground. Averages GPS altitude to set
//               the ground reference. Fins centered, nothing armed.
//    ASCENT     AGL > ARM_AGL: we're on the tether going up. Fins centered.
//    RELEASING  AGL >= RELEASE_AGL (several fixes in a row) and IMU healthy:
//               pulse the tether release and wait for freefall on the accel.
//    GUIDED     freefall confirmed. Controller runs at 50 Hz. Chute backup
//               timer is armed (runs independently of loop()).
//    CHUTE      predicted AGL <= CHUTE_AGL, or backup timer, or GUIDED time cap.
//    LANDED     T_SAVE_AFTER_CHUTE_MS after chute; flight log saved to flash.
//    HUNG       release pulsed but no freefall seen -> assume still on tether.
//               Nothing fires. If freefall or a fast GPS descent shows up
//               later, we go GUIDED / CHUTE from here.
//
//  Chute safety layers:
//    1. altitude trigger in loop()           (GPS, lag compensated)
//    2. esp_timer backup armed at freefall   (fires even if loop() is stuck or
//       GPS is lost). Uses vacuum fall time to CHUTE_MIN_AGL, which is the
//       fastest possible descent, so it always fires at or above that height.
//    3. task watchdog -> reboot -> recovery  (reboot in GUIDED fires chute)
//
//  Serial commands (only on the ground: PAD / LANDED / HUNG):
//    s = status   l = list logs   d = dump newest log as CSV   x = erase logs
// ============================================================================

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <TinyGPSPlus.h>
#include <ESP32Servo.h>
#include <LittleFS.h>
#include <esp_timer.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <esp_arduino_version.h>
#include <atomic>
#include <math.h>
#include "control.h"

// ---------------- pins ----------------
#define PIN_SDA    21
#define PIN_SCL    22
#define PIN_GPSRX  32
#define PIN_GPSTX  33
#define PIN_SV1    26
#define PIN_SV2    25
#define PIN_SV3    16
#define PIN_SV4    17
#define PIN_TETHER 14   // NOTE: GPIO14 outputs PWM during boot on ESP32. Move it.
#define PIN_PARA   13

// ---------------- flight plan  (SET THESE BEFORE FLYING) ----------------
const float    ARM_AGL            = 10.0f;   // m, above this = ascent on tether
const float    RELEASE_AGL        = 100.0f;  // m, release at/above this
const int      RELEASE_CONFIRM_N  = 3;       // consecutive good fixes above RELEASE_AGL
const float    CHUTE_AGL          = 40.0f;   // m, primary: deploy at/below this (GPS, predicted)
const float    CHUTE_MIN_AGL      = 25.0f;   // m, lowest safe deploy. backup timer aims here
const float    GPS_LAG_S          = 0.5f;    // s, GPS altitude latency to lead by
const float    BACKUP_FALL_FRAC   = 1.0f;    // backup = frac * vacuum fall time to CHUTE_MIN_AGL
const uint32_t T_GUIDE_MAX_MS     = 20000;   // hard cap on GUIDED
const uint32_t T_REL_PULSE_MS     = 500;     // tether release output HIGH time
const uint32_t T_REL_CONFIRM_MS   = 1500;    // wait this long for freefall per attempt
const int      REL_ATTEMPTS       = 2;
const float    FREEFALL_ACC       = 3.0f;    // m/s^2, |a| below this = freefall
const int      FREEFALL_N         = 6;       // consecutive IMU samples (120 ms)
const float    HUNG_DESCENT_VZ    = -8.0f;   // m/s, in HUNG this means we fell anyway
const uint32_t T_CHUTE_PULSE_MS   = 800;
const uint32_t T_SAVE_AFTER_CHUTE_MS = 30000;

// ---------------- GPS quality ----------------
const int      GPS_MIN_SATS   = 6;
const float    GPS_MAX_HDOP   = 2.0f;
const uint32_t GPS_MAX_AGE_MS = 1000;
const int      GROUND_AVG_N   = 25;          // fixes averaged for pad reference
#define GPS_IS_UBLOX 1                       // send UBX config (M8 class). 0 to skip.

// ---------------- control / servos ----------------
const uint32_t DT_MS   = 20;
const float    DT      = DT_MS * 1e-3f;
const float    FIN_LIM = 45.0f;
const float    R2D     = 57.2957795f;
const float    D2R     = 0.0174532925f;
const float    G0      = 9.80665f;
const uint32_t I2C_HZ  = 100000;             // 400k often works with BNO055; test first

const int   TRIM_US[4] = {1500, 1500, 1500, 1500};
const float SV_DIR[4]  = {+1, +1, +1, +1};   // flip after bench check
const float US_PER_DEG = 10.0f;              // verify on bench

// mixer, fin = M * [roll pitch yaw]
const float M_MIX[4][3] = {
  {+1, +1,  0},
  {-1,  0, +1},
  {+1, -1,  0},
  {-1,  0, -1}
};

const bool YAW_RELATIVE = true;   // st.yaw = heading - heading at release. Tell controls lead.
const int  IMU_HOLD_N   = 2;      // hold last cmd this many bad IMU cycles, then center
const int  FROZEN_N     = 4;      // identical IMU reads in a row = dead sensor (< FREEFALL_N)

const uint32_t WDT_MS   = 1000;
const bool     LIVE_LOG = true;   // 5 Hz CSV on Serial
const uint32_t LOG_BYTES_MAX = 96 * 1024;

// ---------------- types ----------------
enum Mode : uint8_t { BOOT, PAD, ASCENT, RELEASING, GUIDED, CHUTE, LANDED, HUNG, MODE_COUNT };
const char *MODE_NAME[MODE_COUNT] = {"BOOT","PAD","ASCENT","RELEASING","GUIDED","CHUTE","LANDED","HUNG"};

enum ChuteCause : uint8_t { CC_NONE, CC_ALT, CC_TIMER, CC_CAP, CC_HUNG_DESCENT, CC_REBOOT };
const char *CAUSE_NAME[] = {"none","altitude","backup_timer","guide_cap","hung_descent","reboot"};

// survives watchdog / panic / software resets (not power-on)
struct Persist {
  uint32_t magic;
  uint8_t  mode;
  uint8_t  groundValid;
  float    groundAlt;
  uint32_t check;
};
RTC_NOINIT_ATTR Persist persist;
const uint32_t PERSIST_MAGIC = 0x464C5432;

// flight log record, 38 bytes, 25 Hz
struct __attribute__((packed)) LogRec {
  uint32_t t_ms;
  uint8_t  mode;
  uint8_t  flags;
  int16_t  roll, pitch, yaw;      // 0.01 deg
  int16_t  p, q, r;               // 0.001 rad/s
  int16_t  cmd[3];                // 0.01 deg
  int16_t  fin[4];                // 0.01 deg
  int16_t  agl;                   // 0.1 m
  int16_t  vz;                    // 0.01 m/s
  int16_t  acc;                   // 0.01 m/s^2
};
enum : uint8_t { F_IMU = 1, F_GPS = 2, F_SAT = 4, F_CHUTE = 8, F_FF = 16, F_GIMBAL = 32 };

// ---------------- globals ----------------
Adafruit_BNO055 bno(55, 0x29, &Wire);
HardwareSerial  gpsSerial(1);
TinyGPSPlus     gps;
Servo           sv[4];
const int SV_PIN[4] = {PIN_SV1, PIN_SV2, PIN_SV3, PIN_SV4};

Mode     mode = BOOT;
uint32_t t_mode = 0, t_next = 0, t_live = 0;
uint32_t tickN = 0;

VehicleState st = {};
ControlCmd   cmd = {0, 0, 0};
float        fin[4] = {0, 0, 0, 0};
bool         finSat = false;

// imu
bool   imu_ok = false;
float  yawAbs = 0, yaw0 = 0, accMag = G0;
float  lastRaw[9] = {};
int    frozenN = 0, badImuN = 0, ffN = 0;
uint32_t t_ffStart = 0;
uint32_t overrunN = 0, satN = 0;

// gps / altitude
bool     groundValid = false;
float    groundAlt = 0;
double   groundSum = 0;
int      groundN = 0;
float    agl = NAN, vz = 0, altPrev = NAN;
uint32_t tAlt = 0;
bool     pendingAlt = false;
bool     gpsGood = false;
int      armN = 0, relN = 0, relAttempt = 0;
bool     inhibitMsg = false;

// chute
std::atomic<bool> chuteFired{false};
volatile uint8_t  chuteCause = CC_NONE;
esp_timer_handle_t tmrChuteBackup = nullptr, tmrChuteOff = nullptr, tmrRelOff = nullptr;
float    h_rel = NAN;
uint32_t t_backup_ms = 0;

// log
LogRec  *logBuf = nullptr;
uint32_t logCap = 0, logHead = 0, logCount = 0;
bool     logSaved = false;
bool     recovered = false;

// ============================================================================
//  helpers
// ============================================================================
float wrapPi(float a) { return remainderf(a, TWO_PI); }   // safe for inf/NaN

static inline int16_t sat16(float v) {
  if (!isfinite(v)) return INT16_MIN;
  if (v >  32767.f) return  32767;
  if (v < -32767.f) return -32767;
  return (int16_t)lrintf(v);
}

uint32_t persistCheck(const Persist &p) {
  uint32_t g; memcpy(&g, &p.groundAlt, 4);
  return p.magic ^ ((uint32_t)p.mode << 8) ^ p.groundValid ^ g ^ 0xA5A5A5A5u;
}

void savePersist() {
  persist.magic = PERSIST_MAGIC;
  persist.mode = mode;
  persist.groundValid = groundValid;
  persist.groundAlt = groundAlt;
  persist.check = persistCheck(persist);
}

bool persistOk() {
  return persist.magic == PERSIST_MAGIC && persist.mode < MODE_COUNT &&
         persist.check == persistCheck(persist);
}

void setMode(Mode m, uint32_t now) {
  mode = m;
  t_mode = now;
  savePersist();
  Serial.printf("# %lu mode %s\n", (unsigned long)now, MODE_NAME[m]);
}

void centerFins() {
  for (int i = 0; i < 4; i++) { fin[i] = 0; sv[i].writeMicroseconds(TRIM_US[i]); }
  cmd.d_roll = cmd.d_pitch = cmd.d_yaw = 0;
  finSat = false;
}

// takes body axis commands, applies mixer + limits + servo direction
void applyCmd(const ControlCmd &c) {
  float u[3] = {c.d_roll, c.d_pitch, c.d_yaw};
  bool s = false;
  for (int i = 0; i < 3; i++) {
    if (isnan(u[i])) u[i] = 0;
    if (u[i] >  FIN_LIM) { u[i] =  FIN_LIM; s = true; }
    if (u[i] < -FIN_LIM) { u[i] = -FIN_LIM; s = true; }
  }
  for (int i = 0; i < 4; i++) {
    float d = 0;
    for (int j = 0; j < 3; j++) d += M_MIX[i][j] * u[j];
    if (d >  FIN_LIM) { d =  FIN_LIM; s = true; }
    if (d < -FIN_LIM) { d = -FIN_LIM; s = true; }
    fin[i] = d;
    sv[i].writeMicroseconds(TRIM_US[i] + (int)lrintf(SV_DIR[i] * d * US_PER_DEG));
  }
  finSat = s;
  if (s) satN++;
}

// ============================================================================
//  pyro outputs  (callable from loop() and from esp_timer task)
// ============================================================================
static void chuteOffCb(void *) { digitalWrite(PIN_PARA, LOW); }
static void relOffCb(void *)   { digitalWrite(PIN_TETHER, LOW); }

void fireChute(ChuteCause cause) {
  bool expected = false;
  if (!chuteFired.compare_exchange_strong(expected, true)) return;   // only once
  chuteCause = cause;
  digitalWrite(PIN_PARA, HIGH);
  esp_timer_start_once(tmrChuteOff, (uint64_t)T_CHUTE_PULSE_MS * 1000ULL);
}

static void chuteBackupCb(void *) { fireChute(CC_TIMER); }

void pulseRelease() {
  esp_timer_stop(tmrRelOff);                      // ok if not running
  digitalWrite(PIN_TETHER, HIGH);
  esp_timer_start_once(tmrRelOff, (uint64_t)T_REL_PULSE_MS * 1000ULL);
}

void makeTimer(esp_timer_handle_t *h, esp_timer_cb_t cb, const char *name) {
  esp_timer_create_args_t a = {};
  a.callback = cb;
  a.name = name;
  esp_timer_create(&a, h);
}

// ============================================================================
//  IMU
// ============================================================================
void readImu() {
  st.valid = false;
  st.qbar = 0;      // fill in once baro or gps velocity works
  st.dt = DT;
  if (!imu_ok) return;

  // getVector returns zeros if the I2C read fails -> caught by frozen check
  imu::Vector<3> e = bno.getVector(Adafruit_BNO055::VECTOR_EULER);          // deg
  imu::Vector<3> g = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);      // deg/s
  imu::Vector<3> a = bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);  // m/s^2, incl. gravity

  float raw[9] = {(float)e.x(), (float)e.y(), (float)e.z(),
                  (float)g.x(), (float)g.y(), (float)g.z(),
                  (float)a.x(), (float)a.y(), (float)a.z()};
  bool same = true, finite = true;
  for (int i = 0; i < 9; i++) {
    if (raw[i] != lastRaw[i]) same = false;
    if (!isfinite(raw[i])) finite = false;
    lastRaw[i] = raw[i];
  }
  frozenN = same ? frozenN + 1 : 0;
  bool accZero = (raw[6] == 0 && raw[7] == 0 && raw[8] == 0);   // failed read, not freefall

  // BNO euler: x=heading, y=roll, z=pitch.  BENCH CHECK axes and signs.
  // Gyro is sensor frame. BENCH CHECK it matches roll/pitch/yaw above.
  yawAbs   = wrapPi(raw[0] * D2R);
  st.roll  = wrapPi(raw[1] * D2R);
  st.pitch = wrapPi(raw[2] * D2R);
  st.yaw   = YAW_RELATIVE ? wrapPi(yawAbs - yaw0) : yawAbs;
  st.p = raw[3] * D2R;
  st.q = raw[4] * D2R;
  st.r = raw[5] * D2R;
  accMag = sqrtf(raw[6]*raw[6] + raw[7]*raw[7] + raw[8]*raw[8]);

  st.valid = finite && !accZero && frozenN < FROZEN_N;
}

// ============================================================================
//  GPS / altitude
// ============================================================================
bool gpsQualityOk() {
  return gps.location.isValid() && gps.location.age() < GPS_MAX_AGE_MS &&
         gps.satellites.isValid() && (int)gps.satellites.value() >= GPS_MIN_SATS &&
         gps.hdop.isValid() && gps.hdop.hdop() <= GPS_MAX_HDOP;
}

// called every loop(); latches pendingAlt when a new good altitude arrives
void updateAltitude(uint32_t now) {
  if (!gps.altitude.isUpdated()) return;
  float alt = gps.altitude.meters();      // clears the updated flag
  gpsGood = gpsQualityOk();
  if (!gpsGood) return;

  if (!groundValid) {
    if (mode == PAD) {
      groundSum += alt;
      if (++groundN >= GROUND_AVG_N) {
        groundAlt = groundSum / groundN;
        groundValid = true;
        savePersist();
        Serial.printf("# ground ref %.1f m MSL (%d fixes)\n", groundAlt, groundN);
      }
    }
    return;
  }

  if (!isnan(altPrev)) {
    float dt = (now - tAlt) * 1e-3f;
    if (dt > 0.05f && dt < 2.0f) vz = 0.5f * vz + 0.5f * (alt - altPrev) / dt;
  }
  altPrev = alt;
  tAlt = now;
  agl = alt - groundAlt;
  pendingAlt = true;
}

bool altFresh(uint32_t now) { return groundValid && !isnan(agl) && (now - tAlt) < GPS_MAX_AGE_MS; }

#if GPS_IS_UBLOX
void sendUbx(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len) {
  uint8_t ca = 0, cb = 0;
  uint8_t hdr[4] = {cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  for (int i = 0; i < 4; i++)   { ca += hdr[i]; cb += ca; }
  for (int i = 0; i < len; i++) { ca += pl[i];  cb += ca; }
  gpsSerial.write(0xB5); gpsSerial.write(0x62);
  gpsSerial.write(hdr, 4);
  if (len) gpsSerial.write(pl, len);
  gpsSerial.write(ca); gpsSerial.write(cb);
  gpsSerial.flush();
  delay(50);
}

void configureUblox() {
  // drop NMEA sentences TinyGPS++ doesn't use (GLL, GSA, GSV, VTG) to free bandwidth
  const uint8_t off[] = {0x01, 0x02, 0x03, 0x05};
  for (uint8_t id : off) { uint8_t m[3] = {0xF0, id, 0}; sendUbx(0x06, 0x01, m, 3); }
  // 5 Hz nav rate
  const uint8_t rate[6] = {200, 0, 1, 0, 1, 0};
  sendUbx(0x06, 0x08, rate, 6);
  // dynamic model: airborne <4g
  uint8_t nav5[36] = {0};
  nav5[0] = 0x01;   // mask: dyn only
  nav5[2] = 8;
  sendUbx(0x06, 0x24, nav5, 36);
}
#endif

// ============================================================================
//  flight log  (RAM ring buffer, saved to LittleFS after landing)
// ============================================================================
void logInit() {
  size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  size_t want = LOG_BYTES_MAX;
  if (big < want + 24 * 1024) want = (big > 40 * 1024) ? big - 24 * 1024 : 0;
  logCap = want / sizeof(LogRec);
  if (logCap) logBuf = (LogRec *)malloc(logCap * sizeof(LogRec));
  if (!logBuf) logCap = 0;
  Serial.printf("# log buffer %lu recs (%.0f s at 25 Hz)\n", (unsigned long)logCap, logCap / 25.0f);
}

void logRecord(uint32_t now) {
  if (!logBuf || logSaved) return;
  LogRec &r = logBuf[logHead];
  r.t_ms = now;
  r.mode = mode;
  r.flags = (st.valid ? F_IMU : 0) | (gpsGood ? F_GPS : 0) | (finSat ? F_SAT : 0) |
            (chuteFired ? F_CHUTE : 0) | (ffN > 0 ? F_FF : 0) |
            (fabsf(st.pitch) > 80 * D2R ? F_GIMBAL : 0);
  r.roll = sat16(st.roll * R2D * 100);  r.pitch = sat16(st.pitch * R2D * 100);
  r.yaw  = sat16(st.yaw * R2D * 100);
  r.p = sat16(st.p * 1000); r.q = sat16(st.q * 1000); r.r = sat16(st.r * 1000);
  r.cmd[0] = sat16(cmd.d_roll * 100); r.cmd[1] = sat16(cmd.d_pitch * 100);
  r.cmd[2] = sat16(cmd.d_yaw * 100);
  for (int i = 0; i < 4; i++) r.fin[i] = sat16(fin[i] * 100);
  r.agl = sat16(agl * 10);
  r.vz  = sat16(vz * 100);
  r.acc = sat16(accMag * 100);
  logHead = (logHead + 1) % logCap;
  if (logCount < logCap) logCount++;
}

String nextLogName() {
  for (int i = 0; i < 1000; i++) {
    char n[16]; snprintf(n, sizeof n, "/f%03d.bin", i);
    if (!LittleFS.exists(n)) return String(n);
  }
  return String("/f999.bin");
}

String newestLogName() {
  String best;
  for (int i = 999; i >= 0; i--) {
    char n[16]; snprintf(n, sizeof n, "/f%03d.bin", i);
    if (LittleFS.exists(n)) { best = n; break; }
  }
  return best;
}

void saveLog() {
  if (!logBuf || logSaved) return;
  logSaved = true;
  String name = nextLogName();
  File f = LittleFS.open(name, "w");
  if (!f) { Serial.println("# log save FAILED"); return; }
  uint32_t start = (logCount < logCap) ? 0 : logHead;
  const uint32_t CH = 64;
  for (uint32_t k = 0; k < logCount; k += CH) {
    for (uint32_t j = k; j < k + CH && j < logCount; j++)
      f.write((const uint8_t *)&logBuf[(start + j) % logCap], sizeof(LogRec));
    esp_task_wdt_reset();
  }
  f.close();
  Serial.printf("# log saved %s (%lu recs)\n", name.c_str(), (unsigned long)logCount);
}

void dumpLog() {
  String name = newestLogName();
  if (!name.length()) { Serial.println("# no logs"); return; }
  File f = LittleFS.open(name, "r");
  Serial.printf("# %s\n", name.c_str());
  Serial.println("t_ms,mode,flags,roll,pitch,yaw,p,q,r,cmd_r,cmd_p,cmd_y,f1,f2,f3,f4,agl,vz,acc");
  LogRec r;
  while (f.read((uint8_t *)&r, sizeof r) == sizeof r) {
    Serial.printf("%lu,%u,%u,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f\n",
      (unsigned long)r.t_ms, r.mode, r.flags,
      r.roll / 100.f, r.pitch / 100.f, r.yaw / 100.f,
      r.p / 1000.f, r.q / 1000.f, r.r / 1000.f,
      r.cmd[0] / 100.f, r.cmd[1] / 100.f, r.cmd[2] / 100.f,
      r.fin[0] / 100.f, r.fin[1] / 100.f, r.fin[2] / 100.f, r.fin[3] / 100.f,
      r.agl / 10.f, r.vz / 100.f, r.acc / 100.f);
    esp_task_wdt_reset();
  }
  f.close();
  Serial.println("# end");
}

void printStatus() {
  Serial.printf("# mode %s imu %d gps %d sats %lu hdop %.1f ground %d (%.1f) agl %.1f vz %.1f\n",
    MODE_NAME[mode], st.valid, gpsGood, (unsigned long)gps.satellites.value(), gps.hdop.hdop(),
    groundValid, groundAlt, agl, vz);
  Serial.printf("# chute %d cause %s  overruns %lu  sat %lu  recovered %d\n",
    (int)chuteFired, CAUSE_NAME[chuteCause], (unsigned long)overrunN, (unsigned long)satN, recovered);
}

void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (mode != PAD && mode != LANDED && mode != HUNG) return;   // no file work in flight
  switch (c) {
    case 's': printStatus(); break;
    case 'l': {
      File root = LittleFS.open("/");
      for (File f = root.openNextFile(); f; f = root.openNextFile())
        Serial.printf("# %s %lu\n", f.name(), (unsigned long)f.size());
      break;
    }
    case 'd': dumpLog(); break;
    case 'x': {
      for (int i = 0; i < 1000; i++) {
        char n[16]; snprintf(n, sizeof n, "/f%03d.bin", i);
        if (LittleFS.exists(n)) LittleFS.remove(n);
      }
      Serial.println("# logs erased");
      break;
    }
    default: break;
  }
}

// ============================================================================
//  flight sequence
// ============================================================================
void startRelease(uint32_t now) {
  relAttempt++;
  ffN = 0;
  pulseRelease();
  setMode(RELEASING, now);
  Serial.printf("# release attempt %d at agl %.1f\n", relAttempt, agl);
}

void enterGuided(uint32_t now) {
  yaw0 = yawAbs;
  h_rel = isnan(agl) ? RELEASE_AGL : agl;
  // vacuum freefall is the fastest possible descent, so this fires at or
  // above CHUTE_MIN_AGL. measured from freefall onset, not from detection.
  float drop = h_rel - CHUTE_MIN_AGL;
  float tf = (drop > 0) ? BACKUP_FALL_FRAC * sqrtf(2.f * drop / G0) : 0.f;
  uint32_t already = now - t_ffStart;
  uint32_t ms = (uint32_t)(tf * 1000.f);
  ms = (ms > already) ? ms - already : 0;
  if (ms < 100) ms = 100;
  if (ms > T_GUIDE_MAX_MS) ms = T_GUIDE_MAX_MS;
  t_backup_ms = ms;
  esp_timer_stop(tmrChuteBackup);
  esp_timer_start_once(tmrChuteBackup, (uint64_t)ms * 1000ULL);
  badImuN = 0;
  controlInit();
  setMode(GUIDED, now);
  Serial.printf("# freefall, h_rel %.1f, backup chute in %lu ms\n", h_rel, (unsigned long)ms);
}

void enterChute(uint32_t now) {
  centerFins();
  setMode(CHUTE, now);
  Serial.printf("# chute cause %s agl %.1f\n", CAUSE_NAME[chuteCause], agl);
}

void updateFreefall(uint32_t now) {
  if (st.valid && accMag < FREEFALL_ACC) {
    if (ffN == 0) t_ffStart = now;
    ffN++;
  } else {
    ffN = 0;
  }
}

void runControl() {
  if (st.valid) {
    badImuN = 0;
    uint32_t t0 = micros();
    cmd = controlUpdate(st);
    if (micros() - t0 > 5000) overrunN++;
    applyCmd(cmd);
  } else if (++badImuN <= IMU_HOLD_N) {
    applyCmd(cmd);          // hold last command briefly
  } else {
    centerFins();
  }
}

void tick(uint32_t now) {
  readImu();
  bool alt = pendingAlt;
  pendingAlt = false;

  switch (mode) {
    case PAD:
      if (groundValid && alt) {
        armN = (agl > ARM_AGL) ? armN + 1 : 0;
        if (armN >= 3) { armN = 0; relN = 0; setMode(ASCENT, now); }
      }
      break;

    case ASCENT:
      if (!alt) break;
      if (agl < 0.5f * ARM_AGL) { setMode(PAD, now); break; }   // drone came back down
      relN = (agl >= RELEASE_AGL) ? relN + 1 : 0;
      if (relN >= RELEASE_CONFIRM_N) {
        if (!st.valid) {
          if (!inhibitMsg) Serial.println("# release INHIBITED: imu not valid");
          inhibitMsg = true;
        } else {
          relAttempt = 0;
          startRelease(now);
        }
      }
      break;

    case RELEASING:
      updateFreefall(now);
      if (ffN >= FREEFALL_N) { enterGuided(now); break; }
      if (now - t_mode > T_REL_CONFIRM_MS) {
        if (relAttempt < REL_ATTEMPTS) startRelease(now);
        else setMode(HUNG, now);
      }
      break;

    case HUNG:
      updateFreefall(now);
      if (ffN >= FREEFALL_N) { enterGuided(now); break; }
      if (alt && vz < HUNG_DESCENT_VZ) { fireChute(CC_HUNG_DESCENT); enterChute(now); }
      break;

    case GUIDED:
      if (chuteFired) { enterChute(now); break; }               // backup timer fired
      if (alt && altFresh(now)) {
        float pred = agl + fminf(vz, 0.f) * GPS_LAG_S;
        if (pred <= CHUTE_AGL) { fireChute(CC_ALT); enterChute(now); break; }
      }
      if (now - t_mode > T_GUIDE_MAX_MS) { fireChute(CC_CAP); enterChute(now); break; }
      runControl();
      break;

    case CHUTE:
      if (now - t_mode > T_SAVE_AFTER_CHUTE_MS) {
        setMode(LANDED, now);
        saveLog();
      }
      break;

    default:
      break;
  }

  if (tickN++ & 1) logRecord(now);   // 25 Hz
}

// called early in setup() after a watchdog/panic/software reset mid-flight
void recoverFromReset(uint32_t now) {
  groundAlt = persist.groundAlt;
  groundValid = persist.groundValid;
  recovered = true;
  Mode m = (Mode)persist.mode;
  Serial.printf("# RECOVERY from %s\n", MODE_NAME[m]);
  switch (m) {
    case GUIDED:
    case CHUTE:     fireChute(CC_REBOOT); setMode(CHUTE, now); break;   // falling: chute now
    case RELEASING:
    case HUNG:      setMode(HUNG, now); break;       // unknown if released: wait for evidence
    case ASCENT:    setMode(ASCENT, now); break;
    case LANDED:    setMode(LANDED, now); break;
    default:        setMode(PAD, now); break;
  }
}

void setupWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_MS;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init((WDT_MS + 999) / 1000, true);
#endif
  esp_task_wdt_add(NULL);
}

// ============================================================================
//  setup / loop
// ============================================================================
void setup() {
  // pyro outputs safe before anything else
  pinMode(PIN_TETHER, OUTPUT); digitalWrite(PIN_TETHER, LOW);
  pinMode(PIN_PARA,   OUTPUT); digitalWrite(PIN_PARA,   LOW);

  Serial.begin(115200);
  esp_reset_reason_t rr = esp_reset_reason();

  makeTimer(&tmrChuteOff,    chuteOffCb,    "chute_off");
  makeTimer(&tmrRelOff,      relOffCb,      "rel_off");
  makeTimer(&tmrChuteBackup, chuteBackupCb, "chute_bk");

  // mid-flight reset? decide before the slow init below
  bool warm = (rr != ESP_RST_POWERON) && persistOk();
  if (warm) recoverFromReset(millis());
  else      persist.magic = 0;

  for (int i = 0; i < 4; i++) {
    sv[i].setPeriodHertz(50);
    sv[i].attach(SV_PIN[i], 1000, 2000);
  }
  centerFins();

  Serial.printf("# boot, reset reason %d\n", (int)rr);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(10);
  if (bno.begin(OPERATION_MODE_IMUPLUS)) {   // gyro+accel fusion, no magnetometer
    delay(100);
    bno.setExtCrystalUse(true);              // remove if your board has no crystal
    imu_ok = true;
    Serial.println("# bno ok (IMUPLUS)");
  } else {
    Serial.println("# bno FAIL - release will be inhibited");
  }

  gpsSerial.setRxBufferSize(1024);
  gpsSerial.begin(38400, SERIAL_8N1, PIN_GPSRX, PIN_GPSTX);
#if GPS_IS_UBLOX
  configureUblox();
#endif

  if (!LittleFS.begin(true)) Serial.println("# LittleFS FAIL - no saved logs");
  logInit();

  controlInit();

  if (!warm) setMode(PAD, millis());
  setupWatchdog();
  t_next = millis();
}

void loop() {
  esp_task_wdt_reset();

  while (gpsSerial.available()) gps.encode(gpsSerial.read());

  uint32_t now = millis();
  updateAltitude(now);
  handleSerial();

  if ((int32_t)(now - t_next) >= 0) {
    t_next += DT_MS;
    if ((int32_t)(now - t_next) >= (int32_t)DT_MS) t_next = now + DT_MS;   // fell behind, resync
    tick(now);
  }

  if (LIVE_LOG && now - t_live >= 200) {
    t_live = now;
    Serial.printf("%lu,%s,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%d,%d\n",
      (unsigned long)now, MODE_NAME[mode],
      st.roll * R2D, st.pitch * R2D, st.yaw * R2D,
      cmd.d_roll, cmd.d_pitch, cmd.d_yaw,
      fin[0], fin[1], fin[2], fin[3],
      agl, vz, accMag, (int)st.valid, (int)gpsGood);
  }
}
