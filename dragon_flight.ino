#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <esp_system.h>
#include "control.h"

// ---------------- config ----------------
#define PIN_SDA   21
#define PIN_SCL   22
#define PIN_GPSRX 32
#define PIN_GPSTX 33
#define PIN_SV1   26
#define PIN_SV2   25
#define PIN_SV3   16
#define PIN_SV4   17
#define PIN_TETHER 14
#define PIN_PARA   13

const float DT      = 0.02f;
const float FIN_LIM = 45.0f;
const float R2D     = 57.2957795f;
const float D2R     = 0.0174532925f;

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

const uint32_t T_ARM_MS   = 3000;
const uint32_t T_GUIDE_MS = 20000;
const uint32_t T_CHUTE_MS = 800;

// landing target. hardcoded default, "t here" on the ground overrides it
// and the override survives reboots. "t clear" goes back to these.
const double TARGET_LAT = 0.0;   // SET BEFORE FLYING
const double TARGET_LON = 0.0;   // SET BEFORE FLYING

// flash log, both control.h structs + gps
const uint32_t T_FLOG_MS     = 1000;
const size_t   LOG_BYTES_MAX = 512 * 1024;
const int      LOG_FILES_MAX = 100;
const size_t   CMD_LEN       = 32;

// gps: u-blox M8, UBX NAV-PVT only (no NMEA)
const uint32_t GPS_BAUD       = 38400;
const int      GPS_MIN_SATS   = 6;
const float    GPS_MAX_VACC   = 5.0f;    // m, receiver's own vertical accuracy estimate
const float    GPS_MAX_SACC   = 1.0f;    // m/s, speed accuracy needed to trust velD
const uint32_t VEL_MAX_AGE_MS = 500;     // older than this, assume 1 g since the last good velD
const uint8_t  DYN_PAD        = 3;       // pedestrian, tighter filter while on the pad
const uint8_t  DYN_FLIGHT     = 8;       // airborne <4g
const float    G0             = 9.80665f;

// ground reference
const uint32_t GROUND_SETTLE_MS = 120000;   // unbroken good fix before averaging starts
const uint32_t GROUND_AVG_MS    = 60000;    // first average window
const int      GROUND_MIN_N     = 100;      // good fixes needed in that window (5 Hz -> 300 max)
const float    GROUND_MAX_VACC  = 3.0f;     // m, only average fixes at least this good
const float    GROUND_STILL_VZ  = 0.5f;     // m/s doppler, faster = not sitting still
const float    GROUND_BAND      = 4.0f;     // m, only follow drift this close to the reference
const float    GROUND_TAU_S     = 30.0f;    // s, drift tracking time constant

// ---------------- globals ----------------
Adafruit_BNO055 bno(55, 0x29, &Wire);
HardwareSerial gpsSerial(1);
Servo sv[4];
Preferences prefs;
const int SV_PIN[4] = {PIN_SV1, PIN_SV2, PIN_SV3, PIN_SV4};

enum Mode { BOOT, STANDBY, GUIDED, CHUTE, LANDED };
Mode mode = BOOT;

VehicleState st;
ControlCmd   cmd;
float fin[4];
uint32_t t_mode = 0, t_ctrl = 0, t_log = 0, t_flog = 0;
bool imu_ok = false;

double tgt_lat = TARGET_LAT, tgt_lon = TARGET_LON;
bool   tgt_marked = false;

File   logFile;
bool   log_ok = false;
size_t logBytes = 0;
char   logName[16];

char   line[CMD_LEN];
size_t line_len = 0;

// ---------------- helpers ----------------
float wrapPi(float a) {
  while (a >  PI) a -= TWO_PI;
  while (a < -PI) a += TWO_PI;
  return a;
}

void centerFins() {
  for (int i = 0; i < 4; i++) { fin[i] = 0; sv[i].writeMicroseconds(TRIM_US[i]); }
  cmd.d_roll = cmd.d_pitch = cmd.d_yaw = 0;
}

void readState() {
  sensors_event_t ori, gyr;
  st.valid = false;
  if (!bno.getEvent(&ori, Adafruit_BNO055::VECTOR_EULER)) return;
  bno.getEvent(&gyr, Adafruit_BNO055::VECTOR_GYROSCOPE);
  // bno euler: x=heading, y=roll, z=pitch
  st.roll  = wrapPi(ori.orientation.y * D2R);
  st.pitch = wrapPi(ori.orientation.z * D2R);
  st.yaw   = wrapPi(ori.orientation.x * D2R);
  st.p = gyr.gyro.x;
  st.q = gyr.gyro.y;
  st.r = gyr.gyro.z;
  st.qbar = 0;      // fill in once gps velocity works
  st.dt = DT;
  if (isnan(st.roll) || isnan(st.pitch) || isnan(st.yaw)) return;
  st.valid = true;
}

// takes body axis commands, applies mixer + limits + servo direction
void applyCmd(const ControlCmd &c) {
  float u[3] = {c.d_roll, c.d_pitch, c.d_yaw};
  for (int i = 0; i < 3; i++) {
    if (isnan(u[i])) u[i] = 0;
    if (u[i] >  FIN_LIM) u[i] =  FIN_LIM;
    if (u[i] < -FIN_LIM) u[i] = -FIN_LIM;
  }
  for (int i = 0; i < 4; i++) {
    float d = 0;
    for (int j = 0; j < 3; j++) d += M_MIX[i][j] * u[j];
    if (d >  FIN_LIM) d =  FIN_LIM;
    if (d < -FIN_LIM) d = -FIN_LIM;
    fin[i] = d;
    sv[i].writeMicroseconds(TRIM_US[i] + (int)(SV_DIR[i] * d * US_PER_DEG));
  }
}

// ---------------- gps (u-blox UBX) ----------------
// NAV-PVT gives position, doppler vertical velocity (velD) and the receiver's
// own accuracy estimates, none of which NMEA has. velD is far better than
// differencing altitude and doesn't wander with the position solution.
struct Pvt {
  uint8_t  fixType, flags, numSV;
  int32_t  lon, lat;   // 1e-7 deg
  int32_t  hMSL;       // mm
  uint32_t vAcc;       // mm
  int32_t  velD;       // mm/s, positive down
  uint32_t sAcc;       // mm/s
  uint16_t pDOP;       // 0.01
};
Pvt      pvt = {};
bool     pvtNew = false, gpsReady = false;
bool     gpsFix = false, gpsGood = false, velGood = false;   // 3d fix / good enough for height / velD usable
uint32_t pvtN = 0;

bool     groundValid = false;
float    groundAlt = 0;
double   groundSum = 0;
int      groundN = 0;
uint32_t t_goodSince = 0, t_lastGood = 0, t_avgStart = 0, t_groundUpd = 0;
float    agl = NAN, vz = 0;    // vz up positive, doppler
float    vdHold = 0;           // last good velD, down positive
uint32_t t_vdHold = 0;
float    drop = 0;             // m fallen since GUIDED, integrated velD
uint32_t t_drop = 0;

bool     ackGot = false, ackOk = false, monVerGot = false;
uint8_t  ackCls = 0, ackId = 0;
uint8_t  dynNow = 0xFF, dynPending = 0xFF;
uint32_t t_dynSent = 0;

uint8_t  ubxBuf[256];
uint8_t  ubxSt = 0, ubxCls = 0, ubxId = 0, ubxCkA = 0, ubxCkB = 0;
uint16_t ubxLen = 0, ubxIdx = 0;

void ubxHandle() {
  const uint8_t *p = ubxBuf;
  if (ubxCls == 0x01 && ubxId == 0x07 && ubxLen >= 92) {          // NAV-PVT
    pvt.fixType = p[20]; pvt.flags = p[21]; pvt.numSV = p[23];
    memcpy(&pvt.lon,  p + 24, 4);
    memcpy(&pvt.lat,  p + 28, 4);
    memcpy(&pvt.hMSL, p + 36, 4);
    memcpy(&pvt.vAcc, p + 44, 4);
    memcpy(&pvt.velD, p + 56, 4);
    memcpy(&pvt.sAcc, p + 68, 4);
    memcpy(&pvt.pDOP, p + 76, 2);
    pvtNew = true;
    pvtN++;
  } else if (ubxCls == 0x05 && ubxLen >= 2) {                     // ACK-ACK / ACK-NAK
    ackGot = true; ackOk = (ubxId == 0x01); ackCls = p[0]; ackId = p[1];
    if (ackCls == 0x06 && ackId == 0x24 && dynPending != 0xFF) {
      if (ackOk) dynNow = dynPending;
      dynPending = 0xFF;
    }
  } else if (ubxCls == 0x0A && ubxId == 0x04 && ubxLen >= 40) {   // MON-VER
    monVerGot = true;
    Serial.printf("gps sw %.30s hw %.10s\n", (const char *)p, (const char *)p + 30);
    for (uint16_t o = 40; o + 30 <= ubxLen; o += 30) Serial.printf("gps %.30s\n", (const char *)p + o);
  }
}

void ubxFeed(uint8_t b) {
  switch (ubxSt) {
    case 0: if (b == 0xB5) ubxSt = 1; break;
    case 1: ubxSt = (b == 0x62) ? 2 : (b == 0xB5 ? 1 : 0); break;
    case 2: ubxCls = b; ubxCkA = b; ubxCkB = b; ubxSt = 3; break;
    case 3: ubxId = b;  ubxCkA += b; ubxCkB += ubxCkA; ubxSt = 4; break;
    case 4: ubxLen = b; ubxCkA += b; ubxCkB += ubxCkA; ubxSt = 5; break;
    case 5:
      ubxLen |= (uint16_t)b << 8; ubxCkA += b; ubxCkB += ubxCkA; ubxIdx = 0;
      ubxSt = (ubxLen > sizeof ubxBuf) ? 0 : (ubxLen ? 6 : 7);
      break;
    case 6:
      ubxBuf[ubxIdx++] = b; ubxCkA += b; ubxCkB += ubxCkA;
      if (ubxIdx >= ubxLen) ubxSt = 7;
      break;
    case 7: ubxSt = (b == ubxCkA) ? 8 : 0; break;
    case 8: if (b == ubxCkB) ubxHandle(); ubxSt = 0; break;
  }
}

void gpsPoll() { while (gpsSerial.available()) ubxFeed(gpsSerial.read()); }

void sendUbx(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len) {
  uint8_t ca = 0, cb = 0;
  uint8_t hdr[4] = {cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  for (int i = 0; i < 4; i++)   { ca += hdr[i]; cb += ca; }
  for (int i = 0; i < len; i++) { ca += pl[i];  cb += ca; }
  gpsSerial.write(0xB5); gpsSerial.write(0x62);
  gpsSerial.write(hdr, 4);
  if (len) gpsSerial.write(pl, len);
  gpsSerial.write(ca); gpsSerial.write(cb);
}

// send a CFG message and wait for its ACK. blocks, so setup only
bool ubxCmd(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len, uint32_t timeoutMs) {
  for (int tries = 0; tries < 3; tries++) {
    ackGot = false;
    sendUbx(cls, id, pl, len);
    for (uint32_t t0 = millis(); millis() - t0 < timeoutMs; delay(1)) {
      gpsPoll();
      if (!ackGot) continue;
      if (ackCls == cls && ackId == id) return ackOk;   // NAK = unsupported, don't retry
      ackGot = false;
    }
  }
  return false;
}

void nav5Payload(uint8_t *p, uint8_t dyn) {
  memset(p, 0, 36);
  p[0] = 0x01;   // mask: dynModel only
  p[2] = dyn;
}

// GPS + Galileo + GLONASS + SBAS + QZSS. 8 bytes per system: gnssId, reserved
// channels, max channels, 0, flags (enable = bit 0, signal mask = bits 16-23)
uint8_t GNSS_CFG[4 + 7 * 8] = {
  0, 0, 0xFF, 7,
  0, 8, 16, 0, 0x01, 0, 0x01, 0,   // GPS L1C/A
  1, 1,  3, 0, 0x01, 0, 0x01, 0,   // SBAS (WAAS in the US)
  2, 4,  8, 0, 0x01, 0, 0x01, 0,   // Galileo E1
  3, 8, 16, 0, 0x00, 0, 0x01, 0,   // BeiDou off, M8 tracks at most 3 major systems
  4, 0,  8, 0, 0x00, 0, 0x01, 0,   // IMES off
  5, 0,  3, 0, 0x01, 0, 0x05, 0,   // QZSS L1C/A + L1S
  6, 8, 14, 0, 0x01, 0, 0x01, 0,   // GLONASS L1
};
const int GNSS_GAL_FLAGS = 4 + 2 * 8 + 4;

void configureUblox() {
  int ok = 0, n = 0;
  auto cfg = [&](const char *what, bool r) { n++; if (r) ok++; else Serial.printf("gps cfg FAIL %s\n", what); };

  sendUbx(0x0A, 0x04, nullptr, 0);   // MON-VER, prints receiver and firmware
  for (uint32_t t0 = millis(); !monVerGot && millis() - t0 < 500; delay(1)) gpsPoll();
  if (!monVerGot) Serial.println("gps no MON-VER reply (not u-blox, wrong baud, or not wired)");

  // restarts the gnss engine, so the fix starts over. power-on only: a brownout or
  // panic reset mid-fall must not throw away the fix (the module saved it below).
  // older M8 firmware has no Galileo and NAKs it
  if (esp_reset_reason() == ESP_RST_POWERON) {
    bool gnss = ubxCmd(0x06, 0x3E, GNSS_CFG, sizeof GNSS_CFG, 500);
    if (gnss) Serial.println("gps gnss GPS+Galileo+GLONASS+SBAS");
    else {
      GNSS_CFG[GNSS_GAL_FLAGS] = 0;
      gnss = ubxCmd(0x06, 0x3E, GNSS_CFG, sizeof GNSS_CFG, 500);
      if (gnss) Serial.println("gps gnss GPS+GLONASS+SBAS (no Galileo in this firmware)");
    }
    cfg("gnss", gnss);
  }

  const uint8_t sbas[8] = {0x01, 0x07, 3, 0, 0, 0, 0, 0};   // on; ranging + corrections + integrity; up to 3; auto-scan
  cfg("sbas", ubxCmd(0x06, 0x16, sbas, sizeof sbas, 300));
  const uint8_t nmea[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05};   // GGA GLL GSA GSV RMC VTG
  for (uint8_t id : nmea) { uint8_t m[3] = {0xF0, id, 0}; cfg("nmea off", ubxCmd(0x06, 0x01, m, 3, 300)); }
  const uint8_t pvtOn[3] = {0x01, 0x07, 1};
  cfg("nav-pvt", ubxCmd(0x06, 0x01, pvtOn, 3, 300));
  const uint8_t rate[6] = {200, 0, 1, 0, 1, 0};   // 5 Hz, gps time
  cfg("rate", ubxCmd(0x06, 0x08, rate, sizeof rate, 300));
  uint8_t nav5[36];
  nav5Payload(nav5, DYN_FLIGHT);
  bool dyn = ubxCmd(0x06, 0x24, nav5, sizeof nav5, 300);
  if (dyn) dynNow = DYN_FLIGHT;
  cfg("nav5", dyn);
  // save with the airborne model so a gps brownout mid-flight comes back right
  const uint8_t save[13] = {0, 0, 0, 0, 0x1F, 0x1F, 0, 0, 0, 0, 0, 0, 0x17};
  cfg("save", ubxCmd(0x06, 0x09, save, sizeof save, 1000));

  Serial.printf("gps cfg %d/%d ok\n", ok, n);
  gpsReady = true;
}

// pedestrian on the pad (tighter filter for the ground reference), airborne otherwise.
// resent every second until acked
void applyDynModel(uint32_t now) {
  if (!gpsReady) return;
  uint8_t want = (mode == BOOT || mode == STANDBY) ? DYN_PAD : DYN_FLIGHT;
  if (want == dynNow || now - t_dynSent < 1000) return;
  uint8_t nav5[36];
  nav5Payload(nav5, want);
  sendUbx(0x06, 0x24, nav5, sizeof nav5);
  dynPending = want;
  t_dynSent = now;
}

void updateGround(float alt, uint32_t now) {
  // needs an unbroken good fix first, gaps under 5 s are ok
  if (t_goodSince == 0 || now - t_lastGood > 5000) {
    t_goodSince = now; t_avgStart = 0; groundSum = 0; groundN = 0;
  }
  t_lastGood = now;
  if (now - t_goodSince < GROUND_SETTLE_MS) return;

  bool still = velGood && fabsf(vz) < GROUND_STILL_VZ && pvt.vAcc <= GROUND_MAX_VACC * 1000;
  if (!groundValid) {
    if (t_avgStart == 0) t_avgStart = now;
    if (still) { groundSum += alt; groundN++; }
    if (now - t_avgStart < GROUND_AVG_MS) return;
    if (groundN >= GROUND_MIN_N) {
      groundAlt = groundSum / groundN;
      groundValid = true;
      t_groundUpd = now;
      Serial.printf("ground ref %.2f m MSL (%d fixes)\n", groundAlt, groundN);
    } else {
      Serial.printf("ground only %d good fixes, averaging again\n", groundN);
      t_avgStart = now; groundSum = 0; groundN = 0;
    }
    return;
  }
  // follow slow gps drift while sitting still, so the reference is current at launch
  if (still && fabsf(alt - groundAlt) < GROUND_BAND) {
    float k = (now - t_groundUpd) * 1e-3f / GROUND_TAU_S;
    groundAlt += (alt - groundAlt) * (k > 1 ? 1 : k);
  }
  t_groundUpd = now;
}

void updateGps(uint32_t now) {
  if (!pvtNew) return;
  pvtNew = false;
  gpsFix  = (pvt.flags & 0x01) && (pvt.fixType == 3 || pvt.fixType == 4);
  gpsGood = gpsFix && pvt.numSV >= GPS_MIN_SATS && pvt.vAcc <= GPS_MAX_VACC * 1000;
  velGood = gpsFix && pvt.sAcc <= GPS_MAX_SACC * 1000;
  if (velGood) { vdHold = pvt.velD * 1e-3f; t_vdHold = now; vz = -vdHold; }
  if (!gpsGood) { agl = NAN; return; }
  float alt = pvt.hMSL * 1e-3f;
  if (mode == BOOT || mode == STANDBY) updateGround(alt, now);
  if (groundValid) agl = alt - groundAlt;
}

// down velocity now. stale velD: assume 1 g since the last good one (overestimates the drop = safe side)
float velDown(uint32_t now) {
  uint32_t age = now - t_vdHold;
  if (velGood && age < VEL_MAX_AGE_MS) return vdHold;
  return vdHold + G0 * age * 1e-3f;
}

void startDrop(uint32_t now) {
  drop = 0;
  t_drop = now;
  if (now - t_vdHold > VEL_MAX_AGE_MS) { vdHold = 0; t_vdHold = now; }   // no velD yet: start from rest
}

void integrateDrop(uint32_t now) {
  drop += velDown(now) * (now - t_drop) * 1e-3f;
  t_drop = now;
}

void printGps() {
  uint32_t now = millis();
  Serial.printf("gps %s fix %u sats %u vacc %.1f m sacc %.2f m/s pdop %.1f sbas %s pvt %lu\n",
    gpsGood ? "good" : "bad", pvt.fixType, pvt.numSV, pvt.vAcc * 1e-3f, pvt.sAcc * 1e-3f,
    pvt.pDOP * 0.01f, (pvt.flags & 0x02) ? "yes" : "no", (unsigned long)pvtN);
  if (groundValid)
    Serial.printf("ground %.2f m MSL  agl %.1f  vz %.2f\n", groundAlt, agl, vz);
  else if (mode != BOOT && mode != STANDBY)
    Serial.println("ground not set (only measured in standby)");
  else if (t_goodSince == 0 || now - t_lastGood > 5000)
    Serial.println("ground waiting for good fix");
  else if (now - t_goodSince < GROUND_SETTLE_MS)
    Serial.printf("ground settling %lu/%lu s\n", (unsigned long)((now - t_goodSince) / 1000), (unsigned long)(GROUND_SETTLE_MS / 1000));
  else
    Serial.printf("ground averaging %lu/%lu s, %d fixes\n", (unsigned long)((now - t_avgStart) / 1000), (unsigned long)(GROUND_AVG_MS / 1000), groundN);
}

// ---------------- landing target ----------------
void loadTarget() {
  prefs.begin("dragon", true);
  tgt_marked = prefs.getBool("marked", false);
  if (tgt_marked) {
    tgt_lat = prefs.getDouble("lat", TARGET_LAT);
    tgt_lon = prefs.getDouble("lon", TARGET_LON);
  }
  prefs.end();
}

void printTarget() {
  Serial.printf("target %.7f, %.7f (%s)\n", tgt_lat, tgt_lon, tgt_marked ? "marked" : "hardcoded");
}

void markTarget() {
  if (!gpsFix) { Serial.println("ERR no gps fix"); return; }
  tgt_lat = pvt.lat * 1e-7;
  tgt_lon = pvt.lon * 1e-7;
  tgt_marked = true;
  prefs.begin("dragon", false);
  prefs.putDouble("lat", tgt_lat);
  prefs.putDouble("lon", tgt_lon);
  prefs.putBool("marked", true);
  prefs.end();
  printTarget();
}

void clearTarget() {
  prefs.begin("dragon", false);
  prefs.clear();
  prefs.end();
  tgt_lat = TARGET_LAT;
  tgt_lon = TARGET_LON;
  tgt_marked = false;
  printTarget();
}

// ---------------- flash log ----------------
// new /logNNN.csv every boot, state in rad and rad/s, cmd in deg
void logOpen() {
  if (!LittleFS.begin(true)) { Serial.println("log FAIL: no filesystem"); return; }
  int i = 0;
  for (; i < LOG_FILES_MAX; i++) {
    snprintf(logName, sizeof logName, "/log%03d.csv", i);
    if (!LittleFS.exists(logName)) break;
  }
  if (i == LOG_FILES_MAX) { Serial.println("log FAIL: too many files, erase with x"); return; }
  logFile = LittleFS.open(logName, "w");
  if (!logFile) { Serial.println("log FAIL: open"); return; }
  logBytes  = logFile.printf("# target,%.7f,%.7f,%s\n", tgt_lat, tgt_lon, tgt_marked ? "marked" : "hardcoded");
  logBytes += logFile.print("ms,mode,roll,pitch,yaw,p,q,r,qbar,dt,valid,"
                            "d_roll,d_pitch,d_yaw,lat,lon,alt,vz,vacc,sats,agl,drop\n");
  logFile.flush();
  log_ok = true;
  Serial.printf("logging to %s\n", logName);
}

void logWrite(uint32_t now) {
  if (!log_ok) return;
  if (logBytes >= LOG_BYTES_MAX) {
    logFile.close();
    log_ok = false;
    Serial.println("log full, stopped");
    return;
  }
  char buf[256];
  int n = snprintf(buf, sizeof buf,
    "%lu,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.3f,%d,%.2f,%.2f,%.2f",
    (unsigned long)now, (int)mode, st.roll, st.pitch, st.yaw, st.p, st.q, st.r,
    st.qbar, st.dt, (int)st.valid, cmd.d_roll, cmd.d_pitch, cmd.d_yaw);
  if (gpsFix)
    n += snprintf(buf + n, sizeof buf - n, ",%.7f,%.7f,%.2f",
      pvt.lat * 1e-7, pvt.lon * 1e-7, pvt.hMSL * 1e-3);
  else
    n += snprintf(buf + n, sizeof buf - n, ",,,");
  n += snprintf(buf + n, sizeof buf - n, ",%.2f,%.1f,%u,%.1f,%.1f\n",
    vz, pvt.vAcc * 1e-3f, pvt.numSV, agl, drop);
  logBytes += logFile.write((const uint8_t *)buf, n);
  logFile.flush();   // survive power loss
}

void listLogs() {
  File root = LittleFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile())
    Serial.printf("%s %lu\n", f.name(), (unsigned long)f.size());
  Serial.printf("used %lu of %lu bytes\n", (unsigned long)LittleFS.usedBytes(), (unsigned long)LittleFS.totalBytes());
}

// d = newest log, d 3 = /log003.csv
void dumpLog(const char *arg) {
  char name[16];
  if (arg) {
    snprintf(name, sizeof name, "/log%03d.csv", atoi(arg));
  } else {
    name[0] = 0;
    for (int i = 0; i < LOG_FILES_MAX; i++) {
      char n[16];
      snprintf(n, sizeof n, "/log%03d.csv", i);
      if (LittleFS.exists(n)) strcpy(name, n);
    }
  }
  File f = name[0] ? LittleFS.open(name, "r") : File();
  if (!f) { Serial.println("ERR no such log"); return; }
  while (f.available()) Serial.write(f.read());
  f.close();
  Serial.println("# end");
}

void eraseLogs() {
  if (log_ok) { logFile.close(); log_ok = false; }
  for (int i = 0; i < LOG_FILES_MAX; i++) {
    char n[16];
    snprintf(n, sizeof n, "/log%03d.csv", i);
    if (LittleFS.exists(n)) LittleFS.remove(n);
  }
  Serial.println("logs erased");
  logOpen();
}

// ---------------- ground commands ----------------
void help() {
  Serial.println("t        show landing target\n"
                 "t here   mark current gps fix as landing target\n"
                 "t clear  back to hardcoded target\n"
                 "g        gps and ground reference status\n"
                 "l        list logs\n"
                 "d [n]    dump newest log, or log n\n"
                 "x        erase all logs");
}

// flash and serial work blocks, so ground modes only
bool onGround() { return mode == BOOT || mode == STANDBY || mode == LANDED; }

void handleLine(char *s) {
  char *c = strtok(s, " \t");
  if (!c) return;
  if (!onGround()) { Serial.println("ERR commands only in standby or landed"); return; }
  char *a = strtok(NULL, " \t");
  if (!strcmp(c, "t")) {
    if (!a) printTarget();
    else if (!strcmp(a, "here")) markTarget();
    else if (!strcmp(a, "clear")) clearTarget();
    else Serial.println("ERR t | t here | t clear");
  }
  else if (!strcmp(c, "g")) printGps();
  else if (!strcmp(c, "l")) listLogs();
  else if (!strcmp(c, "d")) dumpLog(a);
  else if (!strcmp(c, "x")) eraseLogs();
  else help();
}

void readSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      line[line_len] = 0;
      handleLine(line);
      line_len = 0;
    } else if (line_len < CMD_LEN - 1) {
      line[line_len++] = ch;
    }
  }
}

// ---------------- setup ----------------
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_TETHER, OUTPUT); digitalWrite(PIN_TETHER, LOW);
  pinMode(PIN_PARA,   OUTPUT); digitalWrite(PIN_PARA,   LOW);

  for (int i = 0; i < 4; i++) {
    sv[i].setPeriodHertz(50);
    sv[i].attach(SV_PIN[i], 1000, 2000);
  }
  centerFins();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  if (bno.begin()) { delay(1000); imu_ok = true; Serial.println("bno ok"); }
  else Serial.println("bno FAIL");

  gpsSerial.setRxBufferSize(1024);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPSRX, PIN_GPSTX);
  configureUblox();

  loadTarget();
  printTarget();
  logOpen();

  controlInit();

  mode = STANDBY;
  t_mode = millis();
  Serial.println("standby");
}

// ---------------- loop ----------------
void loop() {
  gpsPoll();
  readSerial();

  uint32_t now = millis();
  updateGps(now);
  applyDynModel(now);

  switch (mode) {
    case STANDBY:
      if (now - t_mode > T_ARM_MS && imu_ok) { mode = GUIDED; t_mode = now; startDrop(now); Serial.println("guided"); }
      break;
    case GUIDED:
      if (now - t_mode > T_GUIDE_MS) {
        mode = CHUTE; t_mode = now; centerFins();
        digitalWrite(PIN_PARA, HIGH);
        Serial.println("chute");
      }
      break;
    case CHUTE:
      if (now - t_mode > T_CHUTE_MS) {
        digitalWrite(PIN_PARA, LOW);
        mode = LANDED; t_mode = now; Serial.println("landed");
      }
      break;
    default: break;
  }

  if (now - t_ctrl >= (uint32_t)(DT * 1000)) {
    t_ctrl = now;
    if (mode == GUIDED) {
      integrateDrop(now);
      readState();
      if (st.valid) {
        uint32_t t0 = micros();
        cmd = controlUpdate(st);     // <-- black box, update
        if (micros() - t0 > 5000) Serial.println("WARN control overrun");
        applyCmd(cmd);
      } else {
        centerFins();
      }
    }
  }

  if (now - t_flog >= T_FLOG_MS) {
    t_flog = now;
    logWrite(now);
  }

  if (now - t_log >= 200) {
    t_log = now;
    Serial.printf("%lu,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f",
      now, (int)mode, st.roll*R2D, st.pitch*R2D, st.yaw*R2D,
      cmd.d_roll, cmd.d_pitch, cmd.d_yaw,
      fin[0], fin[1], fin[2], fin[3]);
    if (gpsFix)
      Serial.printf(",%.6f,%.6f,%.1f", pvt.lat * 1e-7, pvt.lon * 1e-7, pvt.hMSL * 1e-3);
    else
      Serial.printf(",,,");
    Serial.printf(",%.2f,%.1f,%u,%.1f,%.1f\n", vz, pvt.vAcc * 1e-3f, pvt.numSV, agl, drop);
  }
}