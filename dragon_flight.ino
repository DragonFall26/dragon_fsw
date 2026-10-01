#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <TinyGPSPlus.h>
#include <ESP32Servo.h>
#include <LittleFS.h>
#include <Preferences.h>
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

// ---------------- globals ----------------
Adafruit_BNO055 bno(55, 0x29, &Wire);
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;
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
  if (!gps.location.isValid()) { Serial.println("ERR no gps fix"); return; }
  tgt_lat = gps.location.lat();
  tgt_lon = gps.location.lng();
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
                            "d_roll,d_pitch,d_yaw,lat,lon,alt\n");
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
  char buf[224];
  int n = snprintf(buf, sizeof buf,
    "%lu,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.3f,%d,%.2f,%.2f,%.2f",
    (unsigned long)now, (int)mode, st.roll, st.pitch, st.yaw, st.p, st.q, st.r,
    st.qbar, st.dt, (int)st.valid, cmd.d_roll, cmd.d_pitch, cmd.d_yaw);
  if (gps.location.isValid())
    n += snprintf(buf + n, sizeof buf - n, ",%.7f,%.7f,%.1f\n",
      gps.location.lat(), gps.location.lng(), gps.altitude.meters());
  else
    n += snprintf(buf + n, sizeof buf - n, ",,,\n");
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
  gpsSerial.begin(38400, SERIAL_8N1, PIN_GPSRX, PIN_GPSTX);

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
  while (gpsSerial.available()) gps.encode(gpsSerial.read());
  readSerial();

  uint32_t now = millis();

  switch (mode) {
    case STANDBY:
      if (now - t_mode > T_ARM_MS && imu_ok) { mode = GUIDED; t_mode = now; Serial.println("guided"); }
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
    if (gps.location.isValid())
      Serial.printf(",%.6f,%.6f,%.1f\n", gps.location.lat(), gps.location.lng(), gps.altitude.meters());
    else
      Serial.printf(",,,\n");
  }
}
