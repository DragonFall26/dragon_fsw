#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <TinyGPSPlus.h>
#include <ESP32Servo.h>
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

// ---------------- globals ----------------
Adafruit_BNO055 bno(55, 0x29, &Wire);
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;
Servo sv[4];
const int SV_PIN[4] = {PIN_SV1, PIN_SV2, PIN_SV3, PIN_SV4};

enum Mode { BOOT, STANDBY, GUIDED, CHUTE, LANDED };
Mode mode = BOOT;

VehicleState st;
ControlCmd   cmd;
float fin[4];
uint32_t t_mode = 0, t_ctrl = 0, t_log = 0;
bool imu_ok = false;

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
  st.qbar = 0;      // fill in once baro or gps velocity works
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

  controlInit();

  mode = STANDBY;
  t_mode = millis();
  Serial.println("standby");
}

// ---------------- loop ----------------
void loop() {
  while (gpsSerial.available()) gps.encode(gpsSerial.read());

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
        cmd = controlUpdate(st);     // <-- black box
        if (micros() - t0 > 5000) Serial.println("WARN control overrun");
        applyCmd(cmd);
      } else {
        centerFins();
      }
    }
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
