// ============================================================================
//  dragon_flight.ino  -  hardware layer (Josh)
//
//  NOT FLIGHT-TESTED. Bench smoke test only: boots, configures gps, sits in standby.
//
//  STANDBY -> ARMED -> GUIDED -> CHUTE -> LANDED
//  logged as numbers: 0 boot, 1 standby, 2 guided, 3 chute, 4 landed, 5 armed
//
//  What each mode does, the chute safety layers, log columns, commands: README.md
// ============================================================================

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <BluetoothSerial.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <esp_arduino_version.h>
#include <atomic>
#include "control.h"
#include "guidance.h"

// ---------------- config ----------------
#define PIN_SDA   21
#define PIN_SCL   22
#define PIN_GPSRX 32
#define PIN_GPSTX 33
#define PIN_SV1   26
#define PIN_SV2   25
#define PIN_SV3   16
#define PIN_SV4   17
#define PIN_TETHER 14   // tether nichrome. GPIO14 may output PWM during boot, before this code runs (notes B11)
#define PIN_PARA   12

const float DT      = 0.02f;
const float FIN_LIM = 45.0f;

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

// sequence: STANDBY -> ARMED (high enough on the tether) -> GUIDED (release
// detected) -> CHUTE -> LANDED. nothing moves or fires before release.
const float    ARM_AGL        = 20.0f;   // m above the ground reference to arm
const int      ARM_CONFIRM_N  = 3;       // gps fixes in a row, to arm or disarm
const float    FREEFALL_ACC   = 3.0f;    // m/s^2, raw accel magnitude below this = falling
const uint32_t FREEFALL_MS    = 300;     // must last this long. real freefall reads low for ~2 s
const float    GPS_DESCENT_VZ = -8.0f;   // m/s doppler, backup release trigger if the imu fails
const float    CHUTE_AGL      = 100.0f;  // m, default deploy height: at or below this (paper 100 +- 10)
const float    CHUTE_SET_MIN  = 60.0f;   // m, "chute <m>" limits
const float    CHUTE_SET_MAX  = 300.0f;
const float    CHUTE_CEIL_GAP = 100.0f;  // m, chute at least this far below the ceiling
const float    CHUTE_MIN_AGL  = 30.0f;   // m, lowest safe deploy. backup timer aims here
const float    GPS_LAG_S      = 0.3f;    // s, NAV-PVT latency to lead by. verify in flight
const uint32_t T_GUIDE_MS     = 20000;   // hard cap on GUIDED
const uint32_t T_CHUTE_MS     = 800;     // chute output HIGH time

// tether cut. measure the nichrome burn time on the bench and set the pulse from it
const float    RELEASE_AGL       = 500.0f;  // m, default ceiling: cut the tether at or above this (paper 500 +- 100)
const float    CEILING_MIN_AGL   = 200.0f;  // m, ceiling command limits. below: too little fall before the chute
const float    CEILING_MAX_AGL   = 1609.0f; // m, one mile, the highest the team plans for
const int      RELEASE_CONFIRM_N = 3;       // gps fixes in a row above the ceiling
const uint32_t T_REL_PULSE_MS    = 500;     // tether nichrome on time
const uint32_t T_REL_RETRY_MS    = 1500;    // no fall this long after a cut = cut again
const int      REL_ATTEMPTS      = 2;       // then stay ARMED, still watching for a fall

// launch site elevation from a map. a pad average further off than SITE_TOL means
// a power-on reset in the air, so use the site instead. NAN = no check
const float    SITE_ALT_MSL   = NAN;     // m MSL. SET BEFORE FLYING
const float    SITE_TOL       = 50.0f;   // m

const int      FROZEN_N       = 4;       // identical imu reads in a row = dead sensor
const float    QUAT_NORM_TOL  = 0.05f;   // bno quaternion further than this from unit length = bad read

// imu mounting. the bno quaternion is sensor -> ENU; the controller wants body -> NED,
// body x = nose. q_body_ned = Q_ENU_TO_NED * q_bno * Q_BODY_TO_SENSOR.
// sensor +Z out the nose: measured 2026-10-29 (docs/node_parameters.md).
// body y = sensor X, body z = sensor Y: X/Y vs the fins UNVERIFIED
const float Q_ENU_TO_NED[4]     = {0.0f, 0.70710678f, 0.70710678f, 0.0f};
const float Q_BODY_TO_SENSOR[4] = {0.5f, -0.5f, -0.5f, -0.5f};
// "zero set" trims the board's tilt in its mount: node held nose down on a vertical reference
const float ZERO_MAX_DEG     = 15.0f;   // refuse a bigger trim: not nose down, or the board has come loose
const float ZERO_STILL_RAD_S = 0.05f;   // must be this still to zero
const uint32_t WDT_MS         = 1000;    // loop() must check in this often or the chip resets
const uint32_t WDT_GROUND_MS  = 3000;    // while bluetooth is on (ground only): a stalled bt write blocks up to 1 s

// landing target. hardcoded default, "t here" on the ground overrides it
// and the override survives reboots. "t clear" goes back to these.
const double TARGET_LAT = 0.0;   // SET BEFORE FLYING
const double TARGET_LON = 0.0;   // SET BEFORE FLYING
const float  GO_TARGET_MAX_M = 2000.0f;   // go: guide refuses a target further than this from here

// corridor: discs around launch and target joined by tangent lines. leaving it in ARMED
// cuts the tether early and the node guides itself to the target. off until "c launch" is set
const float CORR_R_LAUNCH = 300.0f;   // m, default radius around the launch point. placeholder
const float CORR_R_LAND   = 500.0f;   // m, default radius around the target. placeholder
const float CORR_R_MIN    = 50.0f;    // m, "c radius" limits
const float CORR_R_MAX    = 5000.0f;
const float CORR_CHUTE_GAP = 50.0f;   // m, no corridor cut below chute height + this: the chute needs room

// flash log, both control.h structs + gps. 1 Hz straight to flash before release.
// a 50 Hz ram buffer runs all the time; from LOG_PRE_MS before release until
// T_LOG_TAIL_MS after the chute it's kept and written out after the chute fires,
// so the control loop never waits on flash
const uint32_t T_FLOG_MS     = 1000;
const size_t   LOG_BYTES_MAX = 512 * 1024;   // cap for the 1 Hz lines only, flight data always gets written
const size_t   RING_BYTES    = 96 * 1024;   // flight buffer, allocated once bluetooth is off
const size_t   RING_GROUND_BYTES = 16 * 1024;   // while bluetooth is on: its stack mallocs every packet and asserts when it can't
const size_t   RING_HEAP_SPARE   = 24 * 1024;   // always left free
const uint32_t LOG_PRE_MS    = 5000;
const uint32_t T_LOG_TAIL_MS = 30000;
const int      LOG_FILES_MAX = 100;
const size_t   CMD_LEN       = 64;
const char    *BT_NAME       = "DRAGON";
const int      BT_WRITE_TRIES  = 3;    // a full bluetooth queue blocks up to 1 s per try
const uint32_t BT_RETRY_MS     = 20;   // wait before retrying a refused write
const uint32_t DUMP_BT_PACE_MS = 5;    // per 256 B dump chunk, so a dump can't flood bluetooth's heap

// gps: u-blox M8, UBX NAV-PVT only (no NMEA)
const uint32_t GPS_BAUD       = 38400;
const int      GPS_MIN_SATS   = 6;
const float    GPS_MAX_VACC   = 5.0f;    // m, receiver's own vertical accuracy estimate
const float    GPS_MAX_SACC   = 1.0f;    // m/s, speed accuracy needed to trust velD
const uint32_t VEL_MAX_AGE_MS = 500;     // older than this, assume 1 g since the last good velD
const uint8_t  DYN_PAD        = 3;       // pedestrian, tighter filter while on the pad
const uint8_t  DYN_FLIGHT     = 8;       // airborne <4g
const float    G0             = 9.80665f;
const float    VT_BACKUP      = 60.0f;   // m/s, terminal speed the backup chute timer assumes. keep above the real one
                                         // (35 paper, ~49 calculated, notes B23): too low = chute late
const int      WIND_N         = 200;     // fixes averaged for the wind, 20 s at 10 Hz
const int      WIND_MIN_N     = 100;     // fewer at release = no wind estimate

// ground reference
const uint32_t GROUND_SETTLE_MS = 120000;   // unbroken good fix before averaging starts
const uint32_t GROUND_AVG_MS    = 60000;    // first average window
const int      GROUND_MIN_N     = 100;      // good fixes needed in that window (10 Hz -> 600 max)
const float    GROUND_MAX_VACC  = 3.0f;     // m, only average fixes at least this good
const float    GROUND_STILL_VZ  = 0.5f;     // m/s doppler, faster = not sitting still
const float    GROUND_BAND      = 4.0f;     // m, only follow drift this close to the reference
const float    GROUND_TAU_S     = 30.0f;    // s, drift tracking time constant
const int      GROUND_SET_N     = 100;      // "ground set": mean of about the last this many still fixes
const int      GROUND_SET_MIN_N = 50;       // fewer = refuse

// ---------------- globals ----------------
Adafruit_BNO055 bno(55, 0x29, &Wire);
HardwareSerial gpsSerial(1);
Servo sv[4];
Preferences prefs;
const int SV_PIN[4] = {PIN_SV1, PIN_SV2, PIN_SV3, PIN_SV4};

enum Mode { BOOT, STANDBY, GUIDED, CHUTE, LANDED, ARMED };   // logged as numbers, append only
const char *MODE_NAME[] = {"boot", "standby", "guided", "chute", "landed", "armed"};
Mode mode = BOOT;

// what the fins do in GUIDED. ram only: every power-on starts centered
enum FinMode : uint8_t { FM_CENTERED, FM_STABILIZE, FM_GUIDE };
const char *FIN_MODE_NAME[] = {"centered", "stabilize", "guide"};
FinMode finMode = FM_CENTERED;
bool magCalLoaded = false;   // bno magnetometer offsets restored at boot
bool canopyOffset = false;   // guide aims upwind for drift under canopy. ram only, off every power-on

// flash log record (ram ring), up here so arduino's generated prototypes see it
struct __attribute__((packed)) LogRec {
  uint32_t ms;
  uint8_t  mode, flags;          // flags: 1 imu valid, 2 gps 3d fix, 4 fin clamped, 8 chute out, 16 freefall, 32 tether on,
                                 // 64 fin mode stabilize, 128 fin mode guide (in effect, after the guide gate)
  int16_t  quat[4];              // 1e-4, body -> NED, w x y z
  int16_t  p, q, r;              // 1e-3 rad/s
  int16_t  cmd[3];               // 0.01 deg
  int16_t  fin[4];               // 0.01 deg, after mixer and clamp
  uint8_t  cause;                // chute cause, 0 = not fired
  int32_t  lat, lon;             // 1e-7 deg
  int32_t  hmsl;                 // mm
  int16_t  vz;                   // cm/s
  uint16_t vacc;                 // cm
  uint8_t  sats;
  int16_t  agl, drop, hest;      // 0.1 m
  int16_t  acc;                  // 0.01 m/s^2
  uint16_t qbar;                 // Pa
  int16_t  windN, windE;         // cm/s. live mean while armed, frozen after release, nan = none
  int16_t  noseN, noseE;         // 1e-4, nose_des north/east part (sin of tilt toward the target)
};

VehicleState st;
ControlRef   ref = {{0.0f, 0.0f, 1.0f}};   // straight down until guidance exists
ControlCmd   cmd;
float fin[4];
uint32_t t_mode = 0, t_ctrl = 0, t_log = 0, t_flog = 0;
bool imu_ok = false;
float accMag = 9.80665f;   // raw accel magnitude, includes gravity
bool  accOk = false;
bool  finSat = false;      // mixer or limits clamped a fin this tick
volatile bool tetherOn = false;   // tether nichrome output is HIGH
float lastRaw[10] = {};
float qTrim[4] = {1.0f, 0.0f, 0.0f, 0.0f};   // mount tilt trim, true body -> nominal body. identity until "zero set"
int   frozenN = 0;

// release / chute
int      armN = 0, relN = 0, relAttempt = 0;
uint32_t t_cut = 0;
bool     cutInhibitMsg = false;
bool     inFF = false;
uint32_t t_ffStart = 0, t_rel = 0, t_backup_ms = 0;
float    h_rel = NAN, h_est = NAN;   // gps height at release, release height minus drop
enum ChuteCause : uint8_t { CC_NONE, CC_DROP, CC_GPS, CC_TIMER, CC_REBOOT, CC_BOOT_FALL };
const char *CAUSE_NAME[] = {"none", "drop estimate", "gps altitude", "backup timer", "reboot", "boot fall"};
std::atomic<bool> chuteFired{false};
volatile uint8_t  chuteCause = CC_NONE;
esp_timer_handle_t tmrBackup = nullptr, tmrChuteOff = nullptr, tmrTetherOff = nullptr;

// survives watchdog / brownout / panic resets, not power-off
struct Persist {
  uint32_t magic;
  uint8_t  mode, groundValid, relAttempt;
  float    groundAlt, h_rel;
  float    releaseAgl;         // ceiling set on the ground
  float    chuteAgl;           // chute height set on the ground
  uint32_t check;
};
RTC_NOINIT_ATTR Persist persist;
const uint32_t PERSIST_MAGIC = 0x464C5433;
bool recovered = false;
float releaseAgl = RELEASE_AGL;   // ceiling: ram, back to RELEASE_AGL at power-on, kept across resets
float chuteAgl = CHUTE_AGL;       // chute height: same rules as the ceiling
void savePersist();   // used before its definition; pio doesn't auto-declare like the arduino ide
void logNote(const char *fmt, ...);
void btConsoleStop();
void setWatchdog(uint32_t ms);

double tgt_lat = TARGET_LAT, tgt_lon = TARGET_LON;
bool   tgt_marked = false;
double cor_lat = 0.0, cor_lon = 0.0;   // launch point
bool   cor_set = false;
float  corRLaunch = CORR_R_LAUNCH, corRLand = CORR_R_LAND;
int    outN = 0;                       // gps fixes in a row outside the corridor

File   logFile;
bool   log_ok = false;
size_t logBytes = 0;
char   logName[16];

char   line[CMD_LEN];
bool   lineLong = false;   // overran CMD_LEN: refused, never run cut short
size_t line_len = 0;

// console: usb always, bluetooth too while on the ground (off for good at ARMED).
// bluetooth write() queues one packet per call and blocks up to 1 s when full,
// so only whole strings or chunks go to it, never single bytes
BluetoothSerial bt;
bool btOn = false;

struct Console {
  void out(const char *s, size_t n) {
    Serial.print(s);
    if (!btOn || !bt.hasClient()) return;
    // write() is all or nothing: 0 = the queue stayed full for 1 s. retry, don't drop it
    for (int i = 0; i < BT_WRITE_TRIES; i++) {
      esp_task_wdt_reset();
      if (bt.write((const uint8_t *)s, n) == n) return;
      delay(BT_RETRY_MS);   // 0 = no memory for the packet: let the queue drain
    }
  }
  void printf(const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    out(buf, n < (int)sizeof buf ? n : sizeof buf - 1);
  }
  void println(const char *s = "") { out(s, strlen(s)); out("\n", 1); }
};
Console con;

// ---------------- helpers ----------------
// hamilton product, w x y z. o = a * b
void quatMul(const float a[4], const float b[4], float o[4]) {
  o[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
  o[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
  o[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
  o[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

// o = q v q*, rotates v by q
void quatRotate(const float q[4], const float v[3], float o[3]) {
  float p[4] = {0.0f, v[0], v[1], v[2]}, c[4] = {q[0], -q[1], -q[2], -q[3]}, t[4], u[4];
  quatMul(q, p, t);
  quatMul(t, c, u);
  o[0] = u[1]; o[1] = u[2]; o[2] = u[3];
}

void centerFins() {
  for (int i = 0; i < 4; i++) { fin[i] = 0; sv[i].writeMicroseconds(TRIM_US[i]); }
  cmd.d_roll = cmd.d_pitch = cmd.d_yaw = 0;
  finSat = false;
}

void readState() {
  sensors_event_t gyr, acc;
  st.valid = false;
  accOk = false;
  if (!imu_ok) return;
  imu::Quaternion qb = bno.getQuat();
  if (!bno.getEvent(&gyr, Adafruit_BNO055::VECTOR_GYROSCOPE)) return;
  // raw accelerometer, gravity included: ~9.8 at rest or on the tether, ~0 in freefall.
  // not VECTOR_LINEARACCEL, which has gravity removed and reads the other way round
  bno.getEvent(&acc, Adafruit_BNO055::VECTOR_ACCELEROMETER);
  float ax = acc.acceleration.x, ay = acc.acceleration.y, az = acc.acceleration.z;
  // a failed i2c read comes back as all zeros, which would look like freefall
  accOk = !(ax == 0 && ay == 0 && az == 0) && isfinite(ax) && isfinite(ay) && isfinite(az);
  if (accOk) accMag = sqrtf(ax * ax + ay * ay + az * az);
  // sensor -> body: body x = sensor z, body y = sensor x, body z = sensor y (see Q_BODY_TO_SENSOR)
  float qs[4] = {(float)qb.w(), (float)qb.x(), (float)qb.y(), (float)qb.z()};
  float qn = sqrtf(qs[0]*qs[0] + qs[1]*qs[1] + qs[2]*qs[2] + qs[3]*qs[3]);
  float tmp[4], qnom[4];
  quatMul(Q_ENU_TO_NED, qs, tmp);
  quatMul(tmp, Q_BODY_TO_SENSOR, qnom);
  quatMul(qnom, qTrim, st.quat);   // mount tilt trim
  if (qn > 0) for (int i = 0; i < 4; i++) st.quat[i] /= qn;
  float wn[3] = {gyr.gyro.z, gyr.gyro.x, gyr.gyro.y}, wb[3];   // rates in nominal body axes
  float trimC[4] = {qTrim[0], -qTrim[1], -qTrim[2], -qTrim[3]};
  quatRotate(trimC, wn, wb);
  st.p = wb[0];
  st.q = wb[1];
  st.r = wb[2];
  st.qbar = 0;      // fill in once gps velocity works
  st.dt = DT;
  if (!isfinite(qn) || fabsf(qn - 1.0f) > QUAT_NORM_TOL) return;   // zeros or junk
  // an idle or unplugged bno can answer with zeros or repeat the same numbers
  float raw[10] = {qs[0], qs[1], qs[2], qs[3],
                   gyr.gyro.x, gyr.gyro.y, gyr.gyro.z, ax, ay, az};
  bool same = true;
  for (int i = 0; i < 10; i++) { if (raw[i] != lastRaw[i]) same = false; lastRaw[i] = raw[i]; }
  frozenN = same ? frozenN + 1 : 0;
  if (!accOk || frozenN >= FROZEN_N) return;
  st.valid = true;
}

// takes body axis commands, applies mixer + limits + servo direction
void applyCmd(const ControlCmd &c) {
  float u[3] = {c.d_roll, c.d_pitch, c.d_yaw};
  finSat = false;
  for (int i = 0; i < 3; i++) {
    if (isnan(u[i])) u[i] = 0;
    if (u[i] >  FIN_LIM) { u[i] =  FIN_LIM; finSat = true; }
    if (u[i] < -FIN_LIM) { u[i] = -FIN_LIM; finSat = true; }
  }
  for (int i = 0; i < 4; i++) {
    float d = 0;
    for (int j = 0; j < 3; j++) d += M_MIX[i][j] * u[j];
    if (d >  FIN_LIM) { d =  FIN_LIM; finSat = true; }
    if (d < -FIN_LIM) { d = -FIN_LIM; finSat = true; }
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
  int32_t  velN, velE; // mm/s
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
float    gndShort = 0;    // running mean of recent still fixes, for "ground set"
int      gndShortN = 0;
int      groundN = 0;
uint32_t t_goodSince = 0, t_lastGood = 0, t_avgStart = 0, t_groundUpd = 0;
float    agl = NAN, vz = 0;    // vz up positive, doppler
float    lastAgl = NAN;        // last good agl, for the release height
bool     aglNew = false;       // fresh good agl since the last tick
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
    memcpy(&pvt.velN, p + 48, 4);
    memcpy(&pvt.velE, p + 52, 4);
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
    con.printf("gps sw %.30s hw %.10s\n", (const char *)p, (const char *)p + 30);
    for (uint16_t o = 40; o + 30 <= ubxLen; o += 30) con.printf("gps %.30s\n", (const char *)p + o);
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
  auto cfg = [&](const char *what, bool r) { n++; if (r) ok++; else con.printf("gps cfg FAIL %s\n", what); };

  sendUbx(0x0A, 0x04, nullptr, 0);   // MON-VER, prints receiver and firmware
  for (uint32_t t0 = millis(); !monVerGot && millis() - t0 < 500; delay(1)) gpsPoll();
  if (!monVerGot) con.println("gps no MON-VER reply (not u-blox, wrong baud, or not wired)");

  // restarts the gnss engine, so the fix starts over. power-on only: a brownout or
  // panic reset mid-fall must not throw away the fix (the module saved it below).
  // older M8 firmware has no Galileo and NAKs it
  if (esp_reset_reason() == ESP_RST_POWERON) {
    bool gnss = ubxCmd(0x06, 0x3E, GNSS_CFG, sizeof GNSS_CFG, 500);
    if (gnss) con.println("gps gnss GPS+Galileo+GLONASS+SBAS");
    else {
      GNSS_CFG[GNSS_GAL_FLAGS] = 0;
      gnss = ubxCmd(0x06, 0x3E, GNSS_CFG, sizeof GNSS_CFG, 500);
      if (gnss) con.println("gps gnss GPS+GLONASS+SBAS (no Galileo in this firmware)");
    }
    cfg("gnss", gnss);
  }

  const uint8_t sbas[8] = {0x01, 0x07, 3, 0, 0, 0, 0, 0};   // on; ranging + corrections + integrity; up to 3; auto-scan
  cfg("sbas", ubxCmd(0x06, 0x16, sbas, sizeof sbas, 300));
  const uint8_t nmea[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05};   // GGA GLL GSA GSV RMC VTG
  for (uint8_t id : nmea) { uint8_t m[3] = {0xF0, id, 0}; cfg("nmea off", ubxCmd(0x06, 0x01, m, 3, 300)); }
  const uint8_t pvtOn[3] = {0x01, 0x07, 1};
  cfg("nav-pvt", ubxCmd(0x06, 0x01, pvtOn, 3, 300));
  const uint8_t rate[6] = {100, 0, 1, 0, 1, 0};   // 10 Hz, gps time. 4.9 m of fall per fix at 49 m/s
  cfg("rate", ubxCmd(0x06, 0x08, rate, sizeof rate, 300));
  uint8_t nav5[36];
  nav5Payload(nav5, DYN_FLIGHT);
  bool dyn = ubxCmd(0x06, 0x24, nav5, sizeof nav5, 300);
  if (dyn) dynNow = DYN_FLIGHT;
  cfg("nav5", dyn);
  // save with the airborne model so a gps brownout mid-flight comes back right
  const uint8_t save[13] = {0, 0, 0, 0, 0x1F, 0x1F, 0, 0, 0, 0, 0, 0, 0x17};
  cfg("save", ubxCmd(0x06, 0x09, save, sizeof save, 1000));

  con.printf("gps cfg %d/%d ok\n", ok, n);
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
    t_goodSince = now; t_avgStart = 0; groundSum = 0; groundN = 0; gndShortN = 0;
  }
  t_lastGood = now;
  bool still = velGood && fabsf(vz) < GROUND_STILL_VZ && pvt.vAcc <= GROUND_MAX_VACC * 1000;
  if (still) {   // mean of the first GROUND_SET_N, then a moving average of about that many
    if (gndShortN < GROUND_SET_N) gndShortN++;
    gndShort += (alt - gndShort) / gndShortN;
  }
  if (now - t_goodSince < GROUND_SETTLE_MS) return;

  if (!groundValid) {
    if (t_avgStart == 0) t_avgStart = now;
    if (still) { groundSum += alt; groundN++; }
    if (now - t_avgStart < GROUND_AVG_MS) return;
    if (groundN >= GROUND_MIN_N) {
      groundAlt = groundSum / groundN;
      groundValid = true;
      t_groundUpd = now;
      if (!isnan(SITE_ALT_MSL) && fabsf(groundAlt - SITE_ALT_MSL) > SITE_TOL) {
        con.printf("ground avg %.1f m is %.0f m off the site, rebooted in the air? using site\n",
          groundAlt, groundAlt - SITE_ALT_MSL);
        groundAlt = SITE_ALT_MSL;
      }
      savePersist();
      con.printf("ground ref %.2f m MSL (%d fixes)\n", groundAlt, groundN);
    } else {
      con.printf("ground only %d good fixes, averaging again\n", groundN);
      t_avgStart = now; groundSum = 0; groundN = 0;
    }
    return;
  }
  // follow slow gps drift while sitting still, so the reference is current at launch
  if (still && fabsf(alt - groundAlt) < GROUND_BAND) {
    float k = (now - t_groundUpd) * 1e-3f / GROUND_TAU_S;
    groundAlt += (alt - groundAlt) * (k > 1 ? 1 : k);
    savePersist();
  }
  t_groundUpd = now;
}

// wind: the free balloon drifts with it, so gps velocity while hanging under it
// ~ wind. mean of the last WIND_N fixes before the first cut, frozen at release
float windBufN[WIND_N], windBufE[WIND_N];
int   windHead = 0, windCount = 0;
float windN = NAN, windE = NAN;   // m/s. live mean while armed, frozen value after release
bool  windFrozen = false, windValid = false;

void windAdd(float n, float e) {
  if (windFrozen) return;
  windBufN[windHead] = n;
  windBufE[windHead] = e;
  windHead = (windHead + 1) % WIND_N;
  if (windCount < WIND_N) windCount++;
  float sn = 0, se = 0;
  for (int i = 0; i < windCount; i++) { sn += windBufN[i]; se += windBufE[i]; }
  windN = sn / windCount;
  windE = se / windCount;
}

void windFreeze() {
  windFrozen = true;
  windValid = windCount >= WIND_MIN_N;
  if (!windValid) { windN = NAN; windE = NAN; }
  con.printf("wind %.1f N %.1f E m/s from %d fixes%s\n", windN, windE, windCount, windValid ? "" : " (too few, not used)");
}

void updateGps(uint32_t now) {
  if (!pvtNew) return;
  pvtNew = false;
  gpsFix  = (pvt.flags & 0x01) && (pvt.fixType == 3 || pvt.fixType == 4);
  gpsGood = gpsFix && pvt.numSV >= GPS_MIN_SATS && pvt.vAcc <= GPS_MAX_VACC * 1000;
  velGood = gpsFix && pvt.sAcc <= GPS_MAX_SACC * 1000;
  if (velGood) { vdHold = pvt.velD * 1e-3f; t_vdHold = now; vz = -vdHold; }
  if (velGood && mode == ARMED && relAttempt == 0) windAdd(pvt.velN * 1e-3f, pvt.velE * 1e-3f);
  if (!gpsGood) { agl = NAN; return; }
  float alt = pvt.hMSL * 1e-3f;
  if (mode == BOOT || mode == STANDBY) updateGround(alt, now);
  if (groundValid) { agl = alt - groundAlt; lastAgl = agl; aglNew = true; }
}

// down velocity now. stale velD: assume 1 g since the last good one (overestimates the drop = safe side)
float velDown(uint32_t now) {
  uint32_t age = now - t_vdHold;
  if (velGood && age < VEL_MAX_AGE_MS) return vdHold;
  return vdHold + G0 * age * 1e-3f;
}

// t0 = release time, which can be a little before now (freefall onset)
void startDrop(uint32_t t0) {
  drop = 0;
  t_drop = t0;
  if ((int32_t)(t0 - t_vdHold) > (int32_t)VEL_MAX_AGE_MS) { vdHold = 0; t_vdHold = t0; }   // no recent velD: start from rest
}

void integrateDrop(uint32_t now) {
  drop += velDown(now) * (now - t_drop) * 1e-3f;
  t_drop = now;
}

void printGps() {
  uint32_t now = millis();
  con.printf("gps %s fix %u sats %u vacc %.1f m sacc %.2f m/s pdop %.1f sbas %s pvt %lu\n",
    gpsGood ? "good" : "bad", pvt.fixType, pvt.numSV, pvt.vAcc * 1e-3f, pvt.sAcc * 1e-3f,
    pvt.pDOP * 0.01f, (pvt.flags & 0x02) ? "yes" : "no", (unsigned long)pvtN);
  if (mode == STANDBY) {
    if (!imu_ok)           con.println("arm NO, imu failed");
    else if (!groundValid) con.println("arm NO, no ground reference yet");
    else                   con.printf("arm ready, arms above %.0f m agl\n", ARM_AGL);
  }
  if (groundValid)
    con.printf("ground %.2f m MSL  agl %.1f  vz %.2f\n", groundAlt, agl, vz);
  else if (mode != BOOT && mode != STANDBY)
    con.println("ground not set (only measured in standby)");
  else if (t_goodSince == 0 || now - t_lastGood > 5000)
    con.println("ground waiting for good fix");
  else if (now - t_goodSince < GROUND_SETTLE_MS)
    con.printf("ground settling %lu/%lu s\n", (unsigned long)((now - t_goodSince) / 1000), (unsigned long)(GROUND_SETTLE_MS / 1000));
  else
    con.printf("ground averaging %lu/%lu s, %d fixes\n", (unsigned long)((now - t_avgStart) / 1000), (unsigned long)(GROUND_AVG_MS / 1000), groundN);
}

void printGround() {
  if (groundValid) con.printf("ground ref %.2f m MSL", groundAlt);
  else             con.printf("ground ref none");
  if (gndShortN > 0) con.printf(", live %.2f m MSL (%d fixes)\n", gndShort, gndShortN);
  else               con.println(", live none (needs a good, still fix)");
}

// "ground set": ground reference = mean of the recent still fixes, now
void setGround() {
  if (mode != STANDBY) { con.println("ERR ground set only in standby"); return; }
  if (!gpsGood || gndShortN < GROUND_SET_MIN_N) {
    con.printf("ERR ground set needs a good gps fix held still for ~%d s (%d of %d fixes)\n",
               GROUND_SET_MIN_N / 10, gndShortN, GROUND_SET_MIN_N);
    return;
  }
  groundAlt = gndShort;
  groundValid = true;
  t_groundUpd = millis();
  savePersist();
  printGround();
  logNote("# ground,set,%.2f,%d", groundAlt, gndShortN);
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
  con.printf("target %.7f, %.7f (%s)\n", tgt_lat, tgt_lon, tgt_marked ? "marked" : "hardcoded");
}

// saved to nvs, survives reboots until "t clear"
void setTarget(double lat, double lon) {
  tgt_lat = lat;
  tgt_lon = lon;
  tgt_marked = true;
  prefs.begin("dragon", false);
  prefs.putDouble("lat", tgt_lat);
  prefs.putDouble("lon", tgt_lon);
  prefs.putBool("marked", true);
  prefs.end();
  printTarget();
  logNote("# target,%.7f,%.7f,marked", tgt_lat, tgt_lon);
}

void markTarget() {
  if (!gpsFix) { con.println("ERR no gps fix"); return; }
  setTarget(pvt.lat * 1e-7, pvt.lon * 1e-7);
}

// "t <lat> <lon>", decimal degrees
void typeTarget(const char *a, const char *b) {
  char *ea = nullptr, *eb = nullptr;
  double lat = a ? strtod(a, &ea) : NAN;
  double lon = b ? strtod(b, &eb) : NAN;
  bool ok = a && b && !*ea && !*eb && lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180 &&
            !(lat == 0 && lon == 0);
  if (!ok) { con.println("ERR t <lat> <lon>, decimal degrees, e.g. t 30.2849 -97.7341"); return; }
  setTarget(lat, lon);
}

void clearTarget() {
  prefs.begin("dragon", false);
  prefs.clear();
  prefs.end();
  tgt_lat = TARGET_LAT;
  tgt_lon = TARGET_LON;
  tgt_marked = false;
  printTarget();
  logNote("# target,%.7f,%.7f,hardcoded", tgt_lat, tgt_lon);
}

// ---------------- corridor ----------------
// own nvs namespace, so "t clear" (prefs.clear on "dragon") leaves it alone
void loadCorridor() {
  prefs.begin("corridor", true);
  cor_set = prefs.getBool("set", false);
  if (cor_set) { cor_lat = prefs.getDouble("lat", 0.0); cor_lon = prefs.getDouble("lon", 0.0); }
  float a = prefs.getFloat("rl", CORR_R_LAUNCH), b = prefs.getFloat("rt", CORR_R_LAND);
  prefs.end();
  if (a >= CORR_R_MIN && a <= CORR_R_MAX) corRLaunch = a;
  if (b >= CORR_R_MIN && b <= CORR_R_MAX) corRLand = b;
}

void saveCorridor() {
  prefs.begin("corridor", false);
  prefs.putBool("set", cor_set);
  prefs.putDouble("lat", cor_lat);
  prefs.putDouble("lon", cor_lon);
  prefs.putFloat("rl", corRLaunch);
  prefs.putFloat("rt", corRLand);
  prefs.end();
}

// needs both ends: the launch point and a marked target
bool corridorOn() { return cor_set && tgt_marked; }

// current gps fix inside the corridor. true when off or no fix: never cuts without evidence
bool insideCorridor() {
  if (!corridorOn() || !gpsFix) return true;
  float pn, pe, ln, le;
  latlonToNE(tgt_lat, tgt_lon, pvt.lat * 1e-7, pvt.lon * 1e-7, pn, pe);
  latlonToNE(tgt_lat, tgt_lon, cor_lat, cor_lon, ln, le);
  return inCorridor(pn, pe, ln, le, corRLaunch, corRLand);
}

void printCorridor() {
  if (cor_set) con.printf("corridor launch %.7f, %.7f", cor_lat, cor_lon);
  else         con.printf("corridor launch none");
  con.printf(" r %.0f m, target r %.0f m (%s)\n", corRLaunch, corRLand,
             corridorOn() ? "on" : cor_set ? "off: target not marked" : "off: launch not set");
}

void setLaunch(double lat, double lon) {
  cor_lat = lat; cor_lon = lon; cor_set = true;
  saveCorridor();
  printCorridor();
  logNote("# corridor,launch,%.7f,%.7f", cor_lat, cor_lon);
}

// "c launch here" | "c launch <lat> <lon>"
void typeLaunch(const char *a, const char *b) {
  if (a && !strcmp(a, "here")) {
    if (!gpsFix) { con.println("ERR no gps fix"); return; }
    setLaunch(pvt.lat * 1e-7, pvt.lon * 1e-7);
    return;
  }
  char *ea = nullptr, *eb = nullptr;
  double lat = a ? strtod(a, &ea) : NAN;
  double lon = b ? strtod(b, &eb) : NAN;
  bool ok = a && b && !*ea && !*eb && lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180 &&
            !(lat == 0 && lon == 0);
  if (!ok) { con.println("ERR c launch here | c launch <lat> <lon>"); return; }
  setLaunch(lat, lon);
}

// "c radius <launch m> <target m>"
void setCorridorRadius(const char *a, const char *b) {
  char *ea = nullptr, *eb = nullptr;
  float rl = a ? strtof(a, &ea) : NAN;
  float rt = b ? strtof(b, &eb) : NAN;
  if (!a || !b || *ea || *eb || !(rl >= CORR_R_MIN && rl <= CORR_R_MAX) || !(rt >= CORR_R_MIN && rt <= CORR_R_MAX)) {
    con.printf("ERR c radius <launch m> <target m>, %.0f to %.0f m\n", CORR_R_MIN, CORR_R_MAX);
    return;
  }
  corRLaunch = rl; corRLand = rt;
  saveCorridor();
  printCorridor();
  logNote("# corridor,radius,%.0f,%.0f", corRLaunch, corRLand);
}

void clearCorridor() {
  cor_set = false; cor_lat = cor_lon = 0.0;
  corRLaunch = CORR_R_LAUNCH; corRLand = CORR_R_LAND;
  saveCorridor();
  printCorridor();
  logNote("# corridor,off");
}

// ---------------- fin mode ----------------
// guide needs everything guidance depends on; otherwise it flies as stabilize
bool guideReady() { return st.valid && magCalLoaded && tgt_marked && gpsFix && velGood; }

FinMode effectiveFinMode() {
  if (finMode == FM_GUIDE && !guideReady()) return FM_STABILIZE;
  return finMode;
}

void printFinMode() {
  con.printf("fins %s", FIN_MODE_NAME[finMode]);
  if (finMode == FM_GUIDE && !guideReady())
    con.printf(" (flies as stabilize now:%s%s%s%s%s)", st.valid ? "" : " imu invalid",
                  magCalLoaded ? "" : " mag cal not loaded", tgt_marked ? "" : " target not marked",
                  gpsFix ? "" : " no 3d fix", velGood ? "" : " gps velocity bad");
  con.printf(", parachute wind offset %s\n", canopyOffset ? "on" : "off");
}

void printCeiling() {
  con.printf("ceiling %.0f m AGL (cut altitude)%s\n", releaseAgl, releaseAgl == RELEASE_AGL ? ", default" : "");
}

// "ceiling <m>": ram only, back to RELEASE_AGL every power-on
void setCeiling(const char *a) {
  char *e = nullptr;
  float m = strtof(a, &e);
  if (*e || !(m >= CEILING_MIN_AGL && m <= CEILING_MAX_AGL)) {
    con.printf("ERR ceiling <m>, %.0f to %.0f m AGL\n", CEILING_MIN_AGL, CEILING_MAX_AGL);
    return;
  }
  if (m < chuteAgl + CHUTE_CEIL_GAP) {
    con.printf("ERR ceiling must be at least %.0f m above the chute height (%.0f m)\n", CHUTE_CEIL_GAP, chuteAgl);
    return;
  }
  releaseAgl = m;
  savePersist();   // a reset on the way up keeps it
  printCeiling();
  logNote("# ceiling,%.0f,%lu", releaseAgl, (unsigned long)millis());
}

void printChute() {
  con.printf("chute %.0f m AGL (deploy height)%s\n", chuteAgl, chuteAgl == CHUTE_AGL ? ", default" : "");
}

// "chute <m>": ram only, back to CHUTE_AGL every power-on
void setChute(const char *a) {
  char *e = nullptr;
  float m = strtof(a, &e);
  if (*e || !(m >= CHUTE_SET_MIN && m <= CHUTE_SET_MAX)) {
    con.printf("ERR chute <m>, %.0f to %.0f m AGL\n", CHUTE_SET_MIN, CHUTE_SET_MAX);
    return;
  }
  if (m > releaseAgl - CHUTE_CEIL_GAP) {
    con.printf("ERR chute must be at least %.0f m below the ceiling (%.0f m)\n", CHUTE_CEIL_GAP, releaseAgl);
    return;
  }
  chuteAgl = m;
  savePersist();
  printChute();
  logNote("# chute_agl,%.0f,%lu", chuteAgl, (unsigned long)millis());
}

void setCanopyOffset(const char *a) {
  if (!strcmp(a, "on")) canopyOffset = true;
  else if (!strcmp(a, "off")) canopyOffset = false;
  else { con.println("ERR drift | drift on | drift off"); return; }
  con.printf("parachute wind offset %s\n", canopyOffset ? "on" : "off");
  logNote("# parachute_wind_offset,%s,%lu", canopyOffset ? "on" : "off", (unsigned long)millis());
}

void setFinMode(const char *a) {
  int m = -1;
  for (int i = 0; i < 3; i++) if (!strcmp(a, FIN_MODE_NAME[i])) m = i;
  if (m < 0) { con.println("ERR f | f centered | f stabilize | f guide"); return; }
  finMode = (FinMode)m;
  printFinMode();
  logNote("# fin_mode,%s,%lu", FIN_MODE_NAME[finMode], (unsigned long)millis());
}

// ---------------- imu zero (mount tilt trim) ----------------
// own nvs namespace. only valid while the board stays put in its mount
float zeroDeg() { return 2.0f * acosf(fminf(fabsf(qTrim[0]), 1.0f)) * 57.29578f; }

void loadZero() {
  float q[4];
  prefs.begin("imuzero", true);
  bool have = prefs.getBytesLength("q") == sizeof q && prefs.getBytes("q", q, sizeof q) == sizeof q;
  prefs.end();
  float n = have ? sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]) : 0.0f;
  if (!have || !isfinite(n) || fabsf(n - 1.0f) > QUAT_NORM_TOL ||
      2.0f * acosf(fminf(fabsf(q[0]) / n, 1.0f)) * 57.29578f > ZERO_MAX_DEG) {
    if (have) con.println("imu zero saved but bad, ignored");
    return;
  }
  for (int i = 0; i < 4; i++) qTrim[i] = q[i] / n;
}

void printZero() {
  if (zeroDeg() < 0.01f) con.println("imu zero none (zero set: hold nose down on a vertical reference)");
  else con.printf("imu zero %.1f deg of mount tilt removed\n", zeroDeg());
}

// nose down now = tilt 0 from here on. trims tilt only, not roll about the nose
void setZero() {
  if (!st.valid) { con.println("ERR imu not valid"); return; }
  if (st.p * st.p + st.q * st.q + st.r * st.r > ZERO_STILL_RAD_S * ZERO_STILL_RAD_S) {
    con.println("ERR hold still"); return;
  }
  // attitude without the old trim, then straight down (ned +z) in those body axes
  float c[4] = {qTrim[0], -qTrim[1], -qTrim[2], -qTrim[3]}, qn[4], qc[4], d[3];
  const float down[3] = {0.0f, 0.0f, 1.0f};
  quatMul(st.quat, c, qn);
  qc[0] = qn[0]; qc[1] = -qn[1]; qc[2] = -qn[2]; qc[3] = -qn[3];
  quatRotate(qc, down, d);
  float ang = acosf(fmaxf(-1.0f, fminf(1.0f, d[0]))) * 57.29578f;
  if (!(ang <= ZERO_MAX_DEG)) {
    con.printf("ERR nose %.1f deg from straight down, max %.0f: hold it nose down on a vertical reference\n", ang, ZERO_MAX_DEG);
    return;
  }
  // shortest rotation taking body x to d
  float q[4] = {1.0f + d[0], 0.0f, -d[2], d[1]};
  float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
  for (int i = 0; i < 4; i++) qTrim[i] = q[i] / n;
  prefs.begin("imuzero", false);
  prefs.putBytes("q", qTrim, sizeof qTrim);
  prefs.end();
  printZero();
  logNote("# imu_zero,set,%.2f,%.6f,%.6f,%.6f,%.6f", zeroDeg(), qTrim[0], qTrim[1], qTrim[2], qTrim[3]);
}

void clearZero() {
  qTrim[0] = 1.0f; qTrim[1] = qTrim[2] = qTrim[3] = 0.0f;
  prefs.begin("imuzero", false);
  prefs.clear();
  prefs.end();
  printZero();
  logNote("# imu_zero,cleared");
}

// ---------------- bno calibration ----------------
// offsets in their own nvs namespace, so "t clear" can't wipe them.
// only valid for the node as assembled when they were saved
void loadMagCal() {
  adafruit_bno055_offsets_t off;
  prefs.begin("bnocal", true);
  bool have = prefs.getBytesLength("off") == sizeof off && prefs.getBytes("off", &off, sizeof off) == sizeof off;
  prefs.end();
  if (have && imu_ok) { bno.setSensorOffsets(off); magCalLoaded = true; }
  con.printf("bno calibration %s\n", magCalLoaded ? "loaded" : (have ? "saved, but imu not ok" : "none saved"));
}

void printMagCal() {
  if (!imu_ok) { con.println("ERR no imu"); return; }
  uint8_t s, g, a, m;
  bno.getCalibration(&s, &g, &a, &m);
  con.printf("cal sys %u gyro %u accel %u mag %u (3 = done), saved offsets %s\n",
             s, g, a, m, magCalLoaded ? "loaded" : "not loaded");
}

void saveMagCal() {
  adafruit_bno055_offsets_t off;
  if (!imu_ok || !bno.getSensorOffsets(off)) {   // the library only reads them when all four are 3
    con.println("ERR all four must read 3: figure 8 for mag, then hold still in 6 orientations for accel");
    printMagCal();
    return;
  }
  prefs.begin("bnocal", false);
  prefs.putBytes("off", &off, sizeof off);
  prefs.end();
  magCalLoaded = true;
  con.println("bno calibration saved");
  logNote("# mag_cal,saved");
}

void clearMagCal() {
  prefs.begin("bnocal", false);
  prefs.clear();
  prefs.end();
  magCalLoaded = false;
  con.println("bno calibration cleared");
  logNote("# mag_cal,cleared");
}

// ---------------- launch check ----------------
// read aloud before launch: hold unless it says GO
void goCheck() {
  char why[160] = "";
  auto add = [&](const char *r) { strncat(why, r, sizeof why - strlen(why) - 1); };
  if (mode != STANDBY) add(" not in standby,");
  if (!st.valid)       add(" imu invalid,");
  if (!gpsGood)        add(" gps not good,");
  if (!groundValid)    add(" no ground reference,");
  if (!log_ok)         add(" log not open,");
  if (corridorOn() && gpsFix && !insideCorridor()) add(" outside corridor,");
  // distance from here to the target: a target left over from another site shows up here
  float dist = NAN, brg = NAN;
  if (gpsFix) {
    float tn, te;
    latlonToNE(pvt.lat * 1e-7, pvt.lon * 1e-7, tgt_lat, tgt_lon, tn, te);
    dist = sqrtf(tn * tn + te * te);
    brg = atan2f(te, tn) * 57.2957795f;
    if (brg < 0) brg += 360.0f;
  }
  if (finMode == FM_GUIDE) {
    if (!magCalLoaded) add(" mag cal not loaded,");
    if (!tgt_marked)   add(" target not marked,");
    if (tgt_marked && dist > GO_TARGET_MAX_M) {
      char r[40];
      snprintf(r, sizeof r, " target %.1f km away,", dist / 1000.0f);
      add(r);
    }
  }
  size_t n = strlen(why);
  if (n) why[n - 1] = 0;   // trailing comma
  bool go = !n;
  con.printf("%s%s\n", go ? "GO" : "NO-GO:", why);
  con.printf("  fins %s, parachute wind offset %s, target %s, bluetooth turns off at arm\n",
             FIN_MODE_NAME[finMode], canopyOffset ? "on" : "off", tgt_marked ? "marked" : "hardcoded");
  if (isfinite(dist)) con.printf("  target %.0f m away, bearing %.0f deg%s\n", dist, brg,
                                 dist > GO_TARGET_MAX_M ? "  CHECK: from another site?" : "");
  else con.println("  target distance unknown: no gps fix");
  con.printf("  ceiling %.0f m AGL (cut altitude), chute %.0f m AGL\n", releaseAgl, chuteAgl);
  con.printf("  imu zero %.1f deg\n", zeroDeg());
  if (releaseAgl > RELEASE_AGL + 100.0f) con.println("  warning: ceiling above the paper's 500 +- 100 m: the backup chute timer may fire above 100 m (notes, SIL R1)");
  if (corridorOn()) {
    float ln = NAN, le = NAN;
    latlonToNE(tgt_lat, tgt_lon, cor_lat, cor_lon, ln, le);
    con.printf("  corridor on: launch %.0f m from target, r %.0f / %.0f m, here %s\n", sqrtf(ln * ln + le * le),
               corRLaunch, corRLand, !gpsFix ? "unknown (no fix)" : insideCorridor() ? "inside" : "OUTSIDE");
  } else con.println("  warning: corridor off, a drifting balloon is cut only at the ceiling");
  if (isnan(SITE_ALT_MSL)) con.println("  warning: SITE_ALT_MSL not set");
  if (!tgt_marked && finMode != FM_GUIDE) con.println("  note: target not marked, only matters for guide");
  logNote("# go,%s%s", go ? "GO" : "NO-GO:", why);
}

// ---------------- flash log ----------------
// new /logNNN.csv every boot, state in rad and rad/s, cmd in deg.
// every 20 ms tick goes into a ram ring as a compact record. before release the
// newest one is written as csv once a second; from release on, records are kept
// and written as csv after the chute. lines from the 5 s before release repeat
// a few of the 1 Hz ones, sort by ms. LogRec is up with the globals
LogRec  *ring = nullptr;
uint32_t ringCap = 0, ringHead = 0, ringCount = 0;
bool     flightLog = false;      // keeping records for the flight dump
uint32_t pendStart = 0, pendN = 0, droppedN = 0;
bool     slowFull = false;

static inline int16_t sat16(float v) {
  if (!isfinite(v)) return INT16_MIN;   // read back as nan
  if (v >  32767.f) return  32767;
  if (v < -32767.f) return -32767;
  return (int16_t)lrintf(v);
}
static inline float d16(int16_t v, float s) { return v == INT16_MIN ? NAN : v * s; }

// (re)allocates the ram ring, keeping its records. false = kept the old one
bool ringAlloc(size_t want) {
  if (flightLog) return false;   // pending indexes would break
  size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  if (big < want + RING_HEAP_SPARE) want = big > 2 * RING_HEAP_SPARE ? big - RING_HEAP_SPARE : 0;
  uint32_t cap = want / sizeof(LogRec);
  if (cap <= ringCap) return false;
  LogRec *n = (LogRec *)malloc(cap * sizeof(LogRec));
  if (!n) return false;
  for (uint32_t i = 0; i < ringCount; i++) n[i] = ring[(ringHead + ringCap - ringCount + i) % ringCap];   // oldest first
  free(ring);
  ring = n;
  ringHead = ringCount % cap;
  ringCap = cap;
  con.printf("log ram buffer %lu recs (%.0f s at 50 Hz), heap free %lu\n",
             (unsigned long)ringCap, ringCap * DT, (unsigned long)heap_caps_get_free_size(MALLOC_CAP_8BIT));
  return true;
}

// small while bluetooth runs (ground), full size otherwise: btConsoleStop grows it at ARMED
void ringInit() {
  ringAlloc((mode == BOOT || mode == STANDBY) ? RING_GROUND_BYTES : RING_BYTES);
}

void record(uint32_t now) {
  if (!ring) return;
  if (flightLog && pendN >= ringCap) { droppedN++; return; }   // never overwrite unsaved flight data
  LogRec &r = ring[ringHead];
  r.ms = now;
  r.mode = mode;
  r.flags = (st.valid ? 1 : 0) | (gpsFix ? 2 : 0) | (finSat ? 4 : 0) | (chuteFired ? 8 : 0) |
            (inFF ? 16 : 0) | (tetherOn ? 32 : 0);
  FinMode fm = effectiveFinMode();
  r.flags |= (fm == FM_STABILIZE ? 64 : 0) | (fm == FM_GUIDE ? 128 : 0);
  for (int i = 0; i < 4; i++) r.quat[i] = sat16(st.quat[i] * 1e4f);
  r.p = sat16(st.p * 1e3f); r.q = sat16(st.q * 1e3f); r.r = sat16(st.r * 1e3f);
  r.cmd[0] = sat16(cmd.d_roll * 100); r.cmd[1] = sat16(cmd.d_pitch * 100); r.cmd[2] = sat16(cmd.d_yaw * 100);
  for (int i = 0; i < 4; i++) r.fin[i] = sat16(fin[i] * 100);
  r.cause = chuteCause;
  r.lat = pvt.lat; r.lon = pvt.lon; r.hmsl = pvt.hMSL;
  r.vz = sat16(vz * 100);
  r.vacc = pvt.vAcc / 10 > 65535 ? 65535 : pvt.vAcc / 10;
  r.sats = pvt.numSV;
  r.agl = sat16(agl * 10); r.drop = sat16(drop * 10); r.hest = sat16(h_est * 10);
  r.acc = sat16(accMag * 100);
  r.qbar = st.qbar > 65535 ? 65535 : (st.qbar < 0 ? 0 : (uint16_t)st.qbar);
  r.windN = sat16(windN * 100); r.windE = sat16(windE * 100);
  r.noseN = sat16(ref.nose_des[0] * 1e4f); r.noseE = sat16(ref.nose_des[1] * 1e4f);
  ringHead = (ringHead + 1) % ringCap;
  if (ringCount < ringCap) ringCount++;
  if (flightLog) pendN++;
}

int formatRec(const LogRec &r, char *buf, size_t sz) {
  int n = snprintf(buf, sz, "%lu,%u,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%u,%.3f,%d,%.2f,%.2f,%.2f",
    (unsigned long)r.ms, r.mode, r.quat[0] * 1e-4f, r.quat[1] * 1e-4f, r.quat[2] * 1e-4f, r.quat[3] * 1e-4f,
    r.p * 1e-3f, r.q * 1e-3f, r.r * 1e-3f, r.qbar, DT, (r.flags & 1) ? 1 : 0,
    r.cmd[0] * 0.01f, r.cmd[1] * 0.01f, r.cmd[2] * 0.01f);
  n += snprintf(buf + n, sz - n, ",%.2f,%.2f,%.2f,%.2f,%u,%u",
    r.fin[0] * 0.01f, r.fin[1] * 0.01f, r.fin[2] * 0.01f, r.fin[3] * 0.01f, r.flags, r.cause);
  if (r.flags & 2)
    n += snprintf(buf + n, sz - n, ",%.7f,%.7f,%.2f", r.lat * 1e-7, r.lon * 1e-7, r.hmsl * 1e-3);
  else
    n += snprintf(buf + n, sz - n, ",,,");
  n += snprintf(buf + n, sz - n, ",%.2f,%.2f,%u,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.4f,%.4f\n",
    r.vz * 0.01f, r.vacc * 0.01f, r.sats, d16(r.agl, 0.1f), d16(r.drop, 0.1f),
    d16(r.hest, 0.1f), d16(r.acc, 0.01f), d16(r.windN, 0.01f), d16(r.windE, 0.01f),
    r.noseN * 1e-4f, r.noseE * 1e-4f);
  return n;
}

void logOpen() {
  if (!LittleFS.begin(true)) { con.println("log FAIL: no filesystem"); return; }
  int i = 0;
  for (; i < LOG_FILES_MAX; i++) {
    snprintf(logName, sizeof logName, "/log%03d.csv", i);
    if (!LittleFS.exists(logName)) break;
  }
  if (i == LOG_FILES_MAX) { con.println("log FAIL: too many files, erase with x"); return; }
  logFile = LittleFS.open(logName, "w");
  if (!logFile) { con.println("log FAIL: open"); return; }
  logBytes  = logFile.printf("# target,%.7f,%.7f,%s\n", tgt_lat, tgt_lon, tgt_marked ? "marked" : "hardcoded");
  logBytes += logFile.printf("# corridor,%s,%.7f,%.7f,%.0f,%.0f\n", corridorOn() ? "on" : "off", cor_lat, cor_lon, corRLaunch, corRLand);
  logBytes += logFile.print("ms,mode,qw,qx,qy,qz,p,q,r,qbar,dt,valid,"
                            "d_roll,d_pitch,d_yaw,f1,f2,f3,f4,flags,cause,lat,lon,alt,vz,vacc,sats,agl,drop,h_est,acc,wind_n,wind_e,nose_n,nose_e\n");
  logFile.flush();
  log_ok = true;
  slowFull = false;
  con.printf("logging to %s\n", logName);
}

// "# ..." line for a ground setting change, so the log shows when it happened
void logNote(const char *fmt, ...) {
  if (!log_ok) return;
  char buf[96];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf - 1, fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof buf - 2) n = sizeof buf - 2;
  buf[n++] = '\n';
  logBytes += logFile.write((const uint8_t *)buf, n);
  logFile.flush();
}

// 1 Hz line before release: the newest ram record, flushed straight away
void logSlow() {
  if (!log_ok || !ringCount || slowFull) return;
  if (logBytes >= LOG_BYTES_MAX) { slowFull = true; con.println("1 Hz log full, flight log still saved"); return; }
  char buf[256];
  int n = formatRec(ring[(ringHead + ringCap - 1) % ringCap], buf, sizeof buf);
  logBytes += logFile.write((const uint8_t *)buf, n);
  logFile.flush();   // survive power loss
}

// start keeping records, including the last LOG_PRE_MS before now
void startFlightLog() {
  uint32_t pre = LOG_PRE_MS / (uint32_t)(DT * 1000);
  if (pre > ringCount) pre = ringCount;
  pendStart = (ringHead + ringCap - pre) % (ringCap ? ringCap : 1);
  pendN = pre;
  droppedN = 0;
  flightLog = true;
}

// write the kept records to flash. blocks for a second or so, so only after the chute
void flushFlight() {
  if (!ring || !pendN) return;
  uint32_t n0 = pendN;
  if (log_ok) {
    char buf[256];
    for (uint32_t i = 0; i < pendN; i++) {
      int n = formatRec(ring[(pendStart + i) % ringCap], buf, sizeof buf);
      logBytes += logFile.write((const uint8_t *)buf, n);
      if ((i & 63) == 0) esp_task_wdt_reset();   // takes ~1 s, longer than the watchdog
    }
    logFile.flush();
  }
  pendStart = ringHead;
  pendN = 0;
  con.printf("log %s %lu flight records%s\n", log_ok ? "saved" : "LOST (no file)",
    (unsigned long)n0, droppedN ? " (ram buffer overflowed, some dropped)" : "");
}

void listLogs() {
  File root = LittleFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile())
    con.printf("%s %lu\n", f.name(), (unsigned long)f.size());
  con.printf("used %lu of %lu bytes\n", (unsigned long)LittleFS.usedBytes(), (unsigned long)LittleFS.totalBytes());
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
  if (!f) { con.println("ERR no such log"); return; }
  char buf[257];
  while (f.available()) {
    esp_task_wdt_reset();
    size_t n = f.read((uint8_t *)buf, sizeof buf - 1);
    if (!n) break;
    buf[n] = 0;
    con.out(buf, n);
    if (btOn && bt.hasClient()) delay(DUMP_BT_PACE_MS);
  }
  f.close();
  con.println("# end");
}

void eraseLogs() {
  if (log_ok) { logFile.close(); log_ok = false; }
  for (int i = 0; i < LOG_FILES_MAX; i++) {
    char n[16];
    snprintf(n, sizeof n, "/log%03d.csv", i);
    if (LittleFS.exists(n)) LittleFS.remove(n);
    esp_task_wdt_reset();
  }
  con.println("logs erased");
  logOpen();
}

// ---------------- flight sequence ----------------
uint32_t persistCheck(const Persist &p) {
  uint32_t g, h, c, k; memcpy(&g, &p.groundAlt, 4); memcpy(&h, &p.h_rel, 4); memcpy(&c, &p.releaseAgl, 4);
  memcpy(&k, &p.chuteAgl, 4);
  return p.magic ^ ((uint32_t)p.mode << 8) ^ ((uint32_t)p.groundValid << 16) ^
         ((uint32_t)p.relAttempt << 24) ^ g ^ (h * 3u) ^ (c * 5u) ^ (k * 7u) ^ 0xA5A5A5A5u;
}

void savePersist() {
  persist.magic = PERSIST_MAGIC;
  persist.mode = mode;
  persist.groundValid = groundValid;
  persist.relAttempt = relAttempt;
  persist.groundAlt = groundAlt;
  persist.h_rel = h_rel;
  persist.releaseAgl = releaseAgl;
  persist.chuteAgl = chuteAgl;
  persist.check = persistCheck(persist);
}

bool persistOk() {
  return persist.magic == PERSIST_MAGIC && persist.mode <= ARMED && persist.check == persistCheck(persist);
}

void setMode(Mode m, uint32_t now) {
  if (m == ARMED) btConsoleStop();
  mode = m;
  t_mode = now;
  savePersist();
  con.println(MODE_NAME[m]);
}

// chute output. callable from loop() and from the esp_timer task, fires once
static void chuteOffCb(void *) { digitalWrite(PIN_PARA, LOW); }

void fireChute(ChuteCause cause) {
  bool expected = false;
  if (!chuteFired.compare_exchange_strong(expected, true)) return;
  chuteCause = cause;
  digitalWrite(PIN_PARA, HIGH);
  esp_timer_start_once(tmrChuteOff, (uint64_t)T_CHUTE_MS * 1000ULL);
}

static void tetherOffCb(void *) { digitalWrite(PIN_TETHER, LOW); tetherOn = false; }

void cutTether(uint32_t now) {
  relAttempt++;
  t_cut = now;
  savePersist();
  esp_timer_stop(tmrTetherOff);   // ok if not running
  digitalWrite(PIN_TETHER, HIGH);
  tetherOn = true;
  esp_timer_start_once(tmrTetherOff, (uint64_t)T_REL_PULSE_MS * 1000ULL);
  con.printf("tether cut %d at %.1f m agl\n", relAttempt, agl);
}

// backup: runs on its own timer, so it fires even if loop() is stuck
static void backupCb(void *) { fireChute(CC_TIMER); }

void makeTimer(esp_timer_handle_t *h, esp_timer_cb_t cb, const char *name) {
  esp_timer_create_args_t a = {};
  a.callback = cb;
  a.name = name;
  esp_timer_create(&a, h);
}

// freefall = raw accel magnitude low for FREEFALL_MS straight
void updateFreefall(uint32_t now) {
  if (accOk && accMag < FREEFALL_ACC) {
    if (!inFF) { inFF = true; t_ffStart = now; }
  } else {
    inFF = false;
  }
}

// tRel = when the fall started (freefall onset), can be a bit before now
void release(uint32_t tRel, const char *why, uint32_t now) {
  t_rel = tRel;
  h_rel = lastAgl;
  h_est = h_rel;
  windFreeze();
  startDrop(tRel);
  // fall with drag at VT_BACKUP, faster than the real node, so this still fires at
  // or above CHUTE_MIN_AGL. counted from the fall start, not from detection
  float fall = h_rel - CHUTE_MIN_AGL;
  float t_fall = fallTimeDrag(fall, VT_BACKUP, G0);
  uint32_t total = t_fall > 0.0f ? (uint32_t)(t_fall * 1000.f) : 0;
  if (total > T_GUIDE_MS) total = T_GUIDE_MS;
  uint32_t gone = now - tRel;
  uint32_t left = total > gone ? total - gone : 0;
  t_backup_ms = total;
  esp_timer_start_once(tmrBackup, (uint64_t)(left ? left : 1) * 1000ULL);
  startFlightLog();
  setMode(GUIDED, now);   // also saves h_rel for a reboot
  con.printf("release (%s) at %.1f m agl, backup chute %lu ms after release\n",
    why, h_rel, (unsigned long)total);
}

void enterChute(uint32_t now) {
  centerFins();
  setMode(CHUTE, now);
  con.printf("chute: %s, h_est %.1f agl %.1f\n", CAUSE_NAME[chuteCause], h_est, agl);
}

void runControl() {
  FinMode fm = effectiveFinMode();
  if (fm == FM_CENTERED) {
    cmd = {0, 0, 0};
    centerFins();
    return;
  }
  ref = {{0.0f, 0.0f, 1.0f}};   // stabilize: straight down
  if (fm == FM_GUIDE) {
    GuidanceIn gi = {};
    latlonToNE(tgt_lat, tgt_lon, pvt.lat * 1e-7, pvt.lon * 1e-7, gi.rel_n, gi.rel_e);
    gi.vel_n = pvt.velN * 1e-3f; gi.vel_e = pvt.velE * 1e-3f; gi.vel_d = pvt.velD * 1e-3f;
    gi.h_agl = isfinite(h_est) ? h_est : agl;   // drop estimate updates every tick, gps agl at 10 Hz
    gi.h_chute = chuteAgl;
    gi.wind_n = windN; gi.wind_e = windE; gi.wind_valid = windValid;
    gi.canopy_offset = canopyOffset;
    GuidanceOut gout = guidanceUpdate(gi);
    for (int i = 0; i < 3; i++) ref.nose_des[i] = gout.nose_des[i];
  }
  if (st.valid) {
    uint32_t t0 = micros();
    cmd = controlUpdate(st, ref);     // <-- black box, update
    if (micros() - t0 > 5000) con.println("WARN control overrun");
    applyCmd(cmd);
  } else {
    centerFins();
  }
}

// every DT
void tick(uint32_t now) {
  readState();
  updateFreefall(now);
  bool fix = aglNew;   // fresh good agl this tick
  aglNew = false;

  switch (mode) {
    case STANDBY:
      // free fall before we have a ground reference = power blip right after release
      if (!groundValid && inFF && now - t_ffStart >= FREEFALL_MS) {
        fireChute(CC_BOOT_FALL); enterChute(now); break;
      }
      // arm once high enough on the tether. needs the ground reference, so check g first
      if (fix) {
        armN = (imu_ok && agl >= ARM_AGL) ? armN + 1 : 0;
        if (armN >= ARM_CONFIRM_N) { armN = relN = outN = relAttempt = 0; cutInhibitMsg = false; setMode(ARMED, now); }
      }
      break;

    case ARMED:
      if (inFF && now - t_ffStart >= FREEFALL_MS) { release(t_ffStart, "freefall", now); break; }
      if (velGood && now - t_vdHold < VEL_MAX_AGE_MS && vz < GPS_DESCENT_VZ) { release(now, "gps descent", now); break; }
      if (fix) {   // brought back down without a release
        armN = (agl < 0.5f * ARM_AGL) ? armN + 1 : 0;
        if (armN >= ARM_CONFIRM_N) { armN = 0; setMode(STANDBY, now); break; }
        relN = (agl >= releaseAgl) ? relN + 1 : 0;
        outN = (agl >= chuteAgl + CORR_CHUTE_GAP && !insideCorridor()) ? outN + 1 : 0;
      }
      // cut the tether at release height, or early if the balloon drifts out of the corridor.
      // no fall after a cut = cut again
      if (relAttempt == 0 ? (relN >= RELEASE_CONFIRM_N || outN >= RELEASE_CONFIRM_N)
                          : relAttempt < REL_ATTEMPTS && now - t_cut >= T_REL_RETRY_MS) {
        if (st.valid) {
          if (relAttempt == 0) logNote("# cut,%s,%.1f", relN >= RELEASE_CONFIRM_N ? "ceiling" : "corridor", agl);
          cutTether(now);
        }
        else if (!cutInhibitMsg) { cutInhibitMsg = true; con.println("tether cut held: imu not valid"); }
      }
      break;

    case GUIDED: {
      if (chuteFired) { enterChute(now); break; }   // backup timer got there first
      integrateDrop(now);
      h_est = h_rel - drop;
      // lead by the gps latency, velD is that old
      if (h_est - fmaxf(velDown(now), 0.f) * GPS_LAG_S <= chuteAgl) { fireChute(CC_DROP); enterChute(now); break; }
      if (fix && agl + fminf(vz, 0.f) * GPS_LAG_S <= chuteAgl)    { fireChute(CC_GPS);  enterChute(now); break; }
      if (now - t_rel >= t_backup_ms)                                 { fireChute(CC_TIMER); enterChute(now); break; }
      runControl();
      break;
    }

    case CHUTE:
      if (now - t_mode > T_CHUTE_MS) {
        digitalWrite(PIN_PARA, LOW);
        setMode(LANDED, now);
        flushFlight();   // save before touchdown in case the landing cuts power
      }
      break;

    case LANDED:
      if (flightLog && now - t_mode > T_LOG_TAIL_MS) { flushFlight(); flightLog = false; }
      break;

    default: break;
  }

  record(now);
}

// ---------------- ground commands ----------------
void help() {
  con.println("t        show landing target\n"
                 "t here   mark current gps fix as landing target\n"
                 "t <lat> <lon>  set landing target, decimal degrees\n"
                 "t clear  back to hardcoded target\n"
                 "c        show corridor (leaving it in flight cuts the tether early)\n"
                 "c launch here | c launch <lat> <lon>   set the launch end\n"
                 "c radius <launch m> <target m>   corridor radii (default 300 500)\n"
                 "c clear  corridor off\n"
                 "f        fin mode for the fall (starts centered every power-on)\n"
                 "f centered | f stabilize | f guide\n"
                 "m        imu calibration status\n"
                 "m save   save calibration (all four must read 3), loaded at every boot\n"
                 "m clear  forget saved calibration\n"
                 "ground   ground reference and the live gps average\n"
                 "ground set  ground reference = live average now (standby, good fix, held still)\n"
                 "chute    show chute deploy height\n"
                 "chute <m>  set it, 60 to 300 m AGL, at least 100 m below the ceiling. back to 100 at power-on\n"
                 "zero     show imu mount tilt trim\n"
                 "zero set node held nose down on a vertical reference: that reads tilt 0 from now on\n"
                 "zero clear  remove the trim\n"
                 "go       launch check: hold unless it says GO\n"
                 "ceiling [m]  show or set the cut altitude, m AGL (500 every power-on)\n"
                 "drift on | drift off   parachute wind offset: guide aims upwind for drift under the parachute (off every power-on)\n"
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
  if (!onGround()) { con.println("ERR commands only in standby or landed"); return; }
  char *a = strtok(NULL, " \t");
  if (!strcmp(c, "t")) {
    if (!a) printTarget();
    else if (!strcmp(a, "here")) markTarget();
    else if (!strcmp(a, "clear")) clearTarget();
    else typeTarget(a, strtok(NULL, " \t"));
  }
  else if (!strcmp(c, "c")) {
    if (!a) printCorridor();
    else if (!strcmp(a, "launch")) { char *b = strtok(NULL, " \t"); typeLaunch(b, strtok(NULL, " \t")); }
    else if (!strcmp(a, "radius")) { char *b = strtok(NULL, " \t"); setCorridorRadius(b, strtok(NULL, " \t")); }
    else if (!strcmp(a, "clear")) clearCorridor();
    else con.println("ERR c | c launch here | c launch <lat> <lon> | c radius <launch m> <target m> | c clear");
  }
  else if (!strcmp(c, "f")) { if (!a) printFinMode(); else setFinMode(a); }
  else if (!strcmp(c, "m")) {
    if (!a) printMagCal();
    else if (!strcmp(a, "save")) saveMagCal();
    else if (!strcmp(a, "clear")) clearMagCal();
    else con.println("ERR m | m save | m clear");
  }
  else if (!strcmp(c, "ground")) {
    if (!a) printGround();
    else if (!strcmp(a, "set")) setGround();
    else con.println("ERR ground | ground set");
  }
  else if (!strcmp(c, "chute")) { if (!a) printChute(); else setChute(a); }
  else if (!strcmp(c, "zero")) {
    if (!a) printZero();
    else if (!strcmp(a, "set")) setZero();
    else if (!strcmp(a, "clear")) clearZero();
    else con.println("ERR zero | zero set | zero clear");
  }
  else if (!strcmp(c, "go")) goCheck();
  else if (!strcmp(c, "ceiling")) { if (!a) printCeiling(); else setCeiling(a); }
  else if (!strcmp(c, "drift")) { if (!a) printFinMode(); else setCanopyOffset(a); }
  else if (!strcmp(c, "g")) printGps();
  else if (!strcmp(c, "l")) listLogs();
  else if (!strcmp(c, "d")) dumpLog(a);
  else if (!strcmp(c, "x")) eraseLogs();
  else help();
}

void feedLine(char ch) {
  if (ch == '\r' || ch == '\n') {
    line[line_len] = 0;
    if (lineLong) con.printf("ERR line longer than %u characters, ignored\n", (unsigned)(CMD_LEN - 1));
    else handleLine(line);
    line_len = 0;
    lineLong = false;
  } else if (line_len < CMD_LEN - 1) {
    line[line_len++] = ch;
  } else lineLong = true;
}

void readSerial() {
  while (Serial.available()) feedLine((char)Serial.read());
  while (btOn && bt.available()) feedLine((char)bt.read());
}

// bluetooth only on the ground. off for good once ARMED: no radio in flight
void btConsoleStart() {
  btOn = bt.begin(BT_NAME);
  con.printf("bluetooth %s as %s, heap free %lu\n", btOn ? "on" : "FAIL", BT_NAME,
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_8BIT));
}

void btConsoleStop() {
  if (!btOn) return;
  esp_task_wdt_reset();
  btOn = false;
  bt.end();
  setWatchdog(WDT_MS);   // flight: back to the short watchdog
  con.println("bluetooth off");
  if (!ringAlloc(RING_BYTES)) con.println("log ram buffer: could not grow, kept the ground one");
}

// ---------------- setup ----------------
// a reset mid-flight comes back here with the mode it was in
void recoverFromReset(uint32_t now) {
  recovered = true;
  groundValid = persist.groundValid;
  groundAlt = persist.groundAlt;
  h_rel = persist.h_rel;
  relAttempt = persist.relAttempt;
  if (persist.releaseAgl >= CEILING_MIN_AGL && persist.releaseAgl <= CEILING_MAX_AGL) releaseAgl = persist.releaseAgl;
  if (persist.chuteAgl >= CHUTE_SET_MIN && persist.chuteAgl <= CHUTE_SET_MAX) chuteAgl = persist.chuteAgl;
  Mode m = (Mode)persist.mode;
  con.printf("RECOVERY from %s\n", MODE_NAME[m]);
  switch (m) {
    case GUIDED:
    case CHUTE:  fireChute(CC_REBOOT); setMode(CHUTE, now); break;   // falling: chute now
    case ARMED:  setMode(ARMED, now); break;                         // keep watching, keep cutting
    case LANDED: setMode(LANDED, now); break;
    default:     setMode(STANDBY, now); break;
  }
}

// sets or updates the timeout
void setWatchdog(uint32_t ms) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = ms;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init((ms + 999) / 1000, true);
#endif
}

// longer on the ground while bluetooth is on, WDT_MS from ARMED on (btConsoleStop)
void setupWatchdog() {
  setWatchdog(btOn ? WDT_GROUND_MS : WDT_MS);
  esp_task_wdt_add(NULL);
}

void setup() {
  // pyro outputs safe before anything else
  pinMode(PIN_TETHER, OUTPUT); digitalWrite(PIN_TETHER, LOW);
  pinMode(PIN_PARA,   OUTPUT); digitalWrite(PIN_PARA,   LOW);
  makeTimer(&tmrChuteOff,  chuteOffCb,  "chute_off");
  makeTimer(&tmrTetherOff, tetherOffCb, "tether_off");
  makeTimer(&tmrBackup,    backupCb,    "chute_bk");

  Serial.begin(115200);
  // decide before the slow init below: a falling vehicle can't wait for it
  esp_reset_reason_t rr = esp_reset_reason();
  bool warm = rr != ESP_RST_POWERON && persistOk();
  if (warm) recoverFromReset(millis());
  else persist.magic = 0;
  delay(500);

  for (int i = 0; i < 4; i++) {
    sv[i].setPeriodHertz(50);
    sv[i].attach(SV_PIN[i], 1000, 2000);
  }
  centerFins();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(10);   // a stuck imu mustn't hold up the loop
  if (bno.begin()) { delay(1000); imu_ok = true; con.println("bno ok"); }
  else con.println("bno FAIL");
  loadMagCal();
  loadZero();
  printZero();

  gpsSerial.setRxBufferSize(1024);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPSRX, PIN_GPSTX);
  configureUblox();

  loadTarget();
  printTarget();
  loadCorridor();
  printCorridor();
  ringInit();
  logOpen();
  logNote("# mag_cal,%s", magCalLoaded ? "loaded" : "not loaded");
  logNote("# imu_zero,%.2f,%.6f,%.6f,%.6f,%.6f", zeroDeg(), qTrim[0], qTrim[1], qTrim[2], qTrim[3]);

  controlInit();

  if (!warm) setMode(STANDBY, millis());
  // a reset in flight comes back in its flight mode: no radio then (RTC memory, not power-off)
  if (mode == BOOT || mode == STANDBY) btConsoleStart();
  setupWatchdog();
  con.println("ms,mode,qw,qx,qy,qz,d_roll,d_pitch,d_yaw,f1,f2,f3,f4,lat,lon,hmsl,vz,vacc,sats,agl,drop,h_est,acc");
}

// ---------------- loop ----------------
void loop() {
  esp_task_wdt_reset();
  gpsPoll();
  readSerial();

  uint32_t now = millis();
  updateGps(now);
  applyDynModel(now);

  if (now - t_ctrl >= (uint32_t)(DT * 1000)) {
    t_ctrl = now;
    tick(now);
  }

  if (!flightLog && now - t_flog >= T_FLOG_MS) {
    t_flog = now;
    logSlow();
  }

  if (now - t_log >= 200) {
    t_log = now;
    con.printf("%lu,%d,%.4f,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f",
      now, (int)mode, st.quat[0], st.quat[1], st.quat[2], st.quat[3],
      cmd.d_roll, cmd.d_pitch, cmd.d_yaw,
      fin[0], fin[1], fin[2], fin[3]);
    if (gpsFix)
      con.printf(",%.6f,%.6f,%.1f", pvt.lat * 1e-7, pvt.lon * 1e-7, pvt.hMSL * 1e-3);
    else
      con.printf(",,,");
    con.printf(",%.2f,%.1f,%u,%.1f,%.1f,%.1f,%.2f\n", vz, pvt.vAcc * 1e-3f, pvt.numSV, agl, drop, h_est, accMag);
  }
}