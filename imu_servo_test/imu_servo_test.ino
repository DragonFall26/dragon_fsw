// bench test: tip the imu, fins follow. no lqr, just proportional.
// serial cmds at 115200:
//   f  follow mode (default)
//   c  center all fins
//   s  sweep each servo one at a time, for direction check
//   1234  jog that servo +5 deg
//   !@#$  jog that servo -5 deg (shift+1234)
//   +/-  change gain
//   r  reset zero reference to current attitude
//   z  center, go limp, deep sleep. press EN to wake

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>

#define PIN_SDA 21
#define PIN_SCL 22

Adafruit_BNO055 bno(55, 0x29, &Wire);
Servo sv[4];
const int SV_PIN[4] = {26, 25, 16, 17};

// calibration, same names as flight code
int   TRIM_US[4] = {1500, 1500, 1500, 1500};
float SV_DIR[4]  = {+1, +1, +1, +1};
float US_PER_DEG = 10.0f;

const float FIN_LIM = 45.0f;
const int   SLEEP_SETTLE_MS = 500;   // let fins reach center before going limp

// mixer, fin = M * [roll pitch yaw]
const float M_MIX[4][3] = {
  {+1, +1,  0},
  {-1,  0, +1},
  {+1, -1,  0},
  {-1,  0, -1}
};

float gain = 1.0f;          // deg of fin per deg of tilt
float zero[3] = {0, 0, 0};  // reference attitude
float att[3];               // roll pitch yaw, deg
float fin[4];
char  mode = 'f';
bool  imu_ok = false;
uint32_t t_ctrl = 0, t_log = 0;

float wrap180(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void writeServo(int i, float d) {
  if (d >  FIN_LIM) d =  FIN_LIM;
  if (d < -FIN_LIM) d = -FIN_LIM;
  fin[i] = d;
  sv[i].writeMicroseconds(TRIM_US[i] + (int)(SV_DIR[i] * d * US_PER_DEG));
}

void centerAll() {
  for (int i = 0; i < 4; i++) writeServo(i, 0);
}

// read imu, fill att[]
bool readAtt() {
  sensors_event_t o;
  if (!bno.getEvent(&o, Adafruit_BNO055::VECTOR_EULER)) return false;
  if (isnan(o.orientation.x)) return false;
  att[0] = wrap180(o.orientation.y);   // roll
  att[1] = wrap180(o.orientation.z);   // pitch
  att[2] = wrap180(o.orientation.x);   // yaw/heading
  return true;
}

// one servo at a time, +30 -30 0. watch which way each fin goes.
void sweep() {
  Serial.println("sweep: watch each fin");
  for (int i = 0; i < 4; i++) {
    Serial.printf("  servo %d\n", i + 1);
    for (int d = 0; d <= 30; d += 2) { writeServo(i, d); delay(30); }
    delay(400);
    for (int d = 30; d >= -30; d -= 2) { writeServo(i, d); delay(30); }
    delay(400);
    for (int d = -30; d <= 0; d += 2) { writeServo(i, d); delay(30); }
    delay(300);
  }
  Serial.println("sweep done");
}

// center, cut servo pulses, imu to suspend, esp32 to deep sleep.
// only the EN (reset) button wakes it, and it reboots fresh.
void sleepNow() {
  Serial.println("sleep: press EN to wake");
  centerAll();
  delay(SLEEP_SETTLE_MS);
  for (int i = 0; i < 4; i++) sv[i].detach();
  if (imu_ok) bno.enterSuspendMode();
  Serial.flush();
  esp_deep_sleep_start();
}

void help() {
  Serial.println("\nf=follow c=center s=sweep r=rezero +/-=gain z=sleep");
  Serial.println("1234=jog + 5deg   !@#$=jog -5deg\n");
}

void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 'f': mode = 'f'; Serial.println("follow"); break;
    case 'c': mode = 'c'; centerAll(); Serial.println("center"); break;
    case 's': mode = 'c'; sweep(); break;
    case 'r':
      for (int i = 0; i < 3; i++) zero[i] = att[i];
      Serial.printf("rezero %.1f %.1f %.1f\n", zero[0], zero[1], zero[2]);
      break;
    case '+': gain += 0.25f; Serial.printf("gain %.2f\n", gain); break;
    case '-': gain -= 0.25f; Serial.printf("gain %.2f\n", gain); break;
    case '1': case '2': case '3': case '4':
      mode = 'c';
      { int i = c - '1'; writeServo(i, fin[i] + 5);
        Serial.printf("sv%d %.0f\n", i+1, fin[i]); }
      break;
    case '!': mode='c'; writeServo(0, fin[0]-5); Serial.printf("sv1 %.0f\n", fin[0]); break;
    case '@': mode='c'; writeServo(1, fin[1]-5); Serial.printf("sv2 %.0f\n", fin[1]); break;
    case '#': mode='c'; writeServo(2, fin[2]-5); Serial.printf("sv3 %.0f\n", fin[2]); break;
    case '$': mode='c'; writeServo(3, fin[3]-5); Serial.printf("sv4 %.0f\n", fin[3]); break;
    case 'z': sleepNow(); break;
    case '?': help(); break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  for (int i = 0; i < 4; i++) {
    sv[i].setPeriodHertz(50);
    sv[i].attach(SV_PIN[i], 1000, 2000);
  }
  centerAll();
  Serial.println("\nfins centered");

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  if (bno.begin()) {
    delay(1000);
    imu_ok = true;
    Serial.println("bno ok");
    if (readAtt()) for (int i = 0; i < 3; i++) zero[i] = att[i];
  } else {
    Serial.println("bno FAIL - servo cmds still work");
  }
  help();
}

void loop() {
  handleSerial();

  uint32_t now = millis();

  if (now - t_ctrl >= 20) {
    t_ctrl = now;
    if (imu_ok) readAtt();

    if (mode == 'f' && imu_ok) {
      // tilt -> opposing fin deflection
      float u[3];
      u[0] = -gain * wrap180(att[0] - zero[0]);
      u[1] = -gain * wrap180(att[1] - zero[1]);
      u[2] = -gain * wrap180(att[2] - zero[2]);
      for (int i = 0; i < 3; i++) {
        if (u[i] >  FIN_LIM) u[i] =  FIN_LIM;
        if (u[i] < -FIN_LIM) u[i] = -FIN_LIM;
      }
      for (int i = 0; i < 4; i++) {
        float d = 0;
        for (int j = 0; j < 3; j++) d += M_MIX[i][j] * u[j];
        writeServo(i, d);
      }
    }
  }

  if (now - t_log >= 250) {
    t_log = now;
    uint8_t s, g, a, m;
    if (imu_ok) bno.getCalibration(&s, &g, &a, &m); else s=g=a=m=0;
    Serial.printf("[%c] roll=%6.1f pitch=%6.1f yaw=%6.1f | fin %6.1f %6.1f %6.1f %6.1f | cal=%u%u%u%u g=%.2f\n",
      mode, att[0]-zero[0], att[1]-zero[1], att[2]-zero[2],
      fin[0], fin[1], fin[2], fin[3], s, g, a, m, gain);
  }
}
