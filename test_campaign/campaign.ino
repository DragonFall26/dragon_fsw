// test campaign firmware. imu + gps only. servos untouched, cutdowns held low.
// prints tagged csv lines, run_campaign.py captures them and report.py scores them.
//   M,key,value     metadata / one-shot measurements
//   I,...           one imu sample, see header line
//   N,ms,sentence   one raw nmea sentence
//   E,done          end
// pio only: pio run -e campaign -t upload
// written for the 2026-10-13 setup: nmea + tinygps, config sent to ram only.
// the flight sketch turns nmea off and uses UBX NAV-PVT instead.

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <TinyGPSPlus.h>
#include "soc/gpio_reg.h"
#include "gps_cfg.h"

#define PIN_SDA    21
#define PIN_SCL    22
#define PIN_GPSRX  32
#define PIN_GPSTX  33
#define PIN_TETHER 14
#define PIN_PARA   13

const uint8_t  BNO_ADDR     = 0x29;
const uint32_t I2C_HZ       = 100000;
const uint32_t STREAM_MS    = 60000;
const uint32_t IMU_DT_US    = 20000;
const uint32_t RATE_WIN_MS  = 3000;
const uint32_t SETTLE_MS    = 1000;
const size_t   NMEA_MAX     = 100;
const uint8_t  UBX_LAYERS[3] = {0, 1, 2};   // valget: ram, bbr, flash
const char    *LAYER_NAME[3] = {"ram", "bbr", "flash"};

Adafruit_BNO055 bno(55, BNO_ADDR, &Wire);
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;

void meta(const char *k, const char *fmt, ...) {
  char b[200]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a);
  Serial.printf("M,%s,%s\n", k, b);
}

uint8_t rd8(uint8_t reg) {
  Wire.beginTransmission(BNO_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  Wire.requestFrom(BNO_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

// next ubx frame of cls/id, checksum checked. payload len or -1
int ubxWait(uint8_t cls, uint8_t id, uint8_t *out, int maxlen, uint32_t ms) {
  uint8_t st = 0, ca = 0, cb = 0, c_cls = 0, c_id = 0; uint16_t len = 0, n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (!gpsSerial.available()) continue;
    uint8_t c = gpsSerial.read();
    if (st >= 2 && st <= 6) { ca += c; cb += ca; }
    switch (st) {
      case 0: st = c == 0xB5 ? 1 : 0; break;
      case 1: st = c == 0x62 ? 2 : 0; ca = cb = 0; break;
      case 2: c_cls = c; st = 3; break;
      case 3: c_id = c; st = 4; break;
      case 4: len = c; st = 5; break;
      case 5: len |= c << 8; n = 0; st = len ? 6 : 7; break;
      case 6: if (n < maxlen) out[n] = c; if (++n == len) st = 7; break;
      case 7: st = (c == ca) ? 8 : 0; break;
      case 8: if (c == cb && c_cls == cls && c_id == id) return len; st = 0; break;
    }
  }
  return -1;
}

// opr_mode 0x0C = ndof fusion, sys_status 5 = fusion running
void bnoMode(const char *k) {
  meta(k, "opr=0x%02X sys=%u", rd8(0x3D) & 0x0F, rd8(0x39));
}

bool valget(uint8_t layer, uint32_t key, uint32_t &val) {
  uint8_t p[8] = {0, layer, 0, 0, (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24)};
  while (gpsSerial.available()) gpsSerial.read();
  ubxSend(gpsSerial, 0x06, 0x8B, p, sizeof p);
  uint8_t r[16];
  int len = ubxWait(0x06, 0x8B, r, sizeof r, 1000);
  if (len < 9) return false;
  val = r[8] | (len > 9 ? r[9] << 8 : 0);
  return true;
}

float rmcHz(uint32_t ms) {
  while (gpsSerial.available()) gpsSerial.read();
  int n = 0; char p2 = 0, p1 = 0; uint32_t t0 = millis();
  while (millis() - t0 < ms) if (gpsSerial.available()) {
    char c = gpsSerial.read();
    if (p2 == 'R' && p1 == 'M' && c == 'C') n++;
    p2 = p1; p1 = c;
  }
  return n * 1000.0f / ms;
}

void testSafe() {
  pinMode(PIN_TETHER, OUTPUT); digitalWrite(PIN_TETHER, LOW);
  pinMode(PIN_PARA,   OUTPUT); digitalWrite(PIN_PARA,   LOW);
  uint32_t out = REG_READ(GPIO_OUT_REG), en = REG_READ(GPIO_ENABLE_REG);
  meta("cut_tether", "out=%lu en=%lu", (out >> PIN_TETHER) & 1, (en >> PIN_TETHER) & 1);
  meta("cut_para",   "out=%lu en=%lu", (out >> PIN_PARA) & 1,   (en >> PIN_PARA) & 1);
}

void testEsp() {
  meta("chip", "%s rev %d", ESP.getChipModel(), ESP.getChipRevision());
  meta("cpu_mhz", "%lu", (unsigned long)ESP.getCpuFreqMHz());
  meta("flash_mb", "%lu", (unsigned long)(ESP.getFlashChipSize() >> 20));
  meta("sdk", "%s", ESP.getSdkVersion());
}

bool testImuStatic() {
  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(I2C_HZ);
  String found;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { char h[6]; snprintf(h, sizeof h, "0x%02X ", a); found += h; }
  }
  meta("i2c_scan", "%s", found.c_str());
  meta("bno_ids", "%02X %02X %02X %02X", rd8(0x00), rd8(0x01), rd8(0x02), rd8(0x03));
  // same init as dragon_flight.ino: begin, then wait
  bool ok = bno.begin();
  meta("bno_begin", "%d", ok);
  if (!ok) return false;
  delay(SETTLE_MS);
  bnoMode("bno_mode_init");
  uint8_t st, self, err;
  bno.getSystemStatus(&st, &self, &err);
  meta("bno_status", "sys=%u self=0x%02X err=%u", st, self, err);
  Adafruit_BNO055::adafruit_bno055_rev_info_t r; bno.getRevInfo(&r);
  meta("bno_rev", "sw %04X bl %02X", r.sw_rev, r.bl_rev);
  return true;
}

void testGpsStatic() {
  gpsSerial.setRxBufferSize(2048);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPSRX, PIN_GPSTX);
  delay(200);

  // identify the receiver
  while (gpsSerial.available()) gpsSerial.read();
  ubxSend(gpsSerial, 0x0A, 0x04, nullptr, 0);
  uint8_t v[200];
  int len = ubxWait(0x0A, 0x04, v, sizeof v, 1500);
  if (len >= 40) { v[29] = 0; v[39] = 0; meta("gps_ver", "sw %s hw %s", (char *)v, (char *)v + 30); }
  else meta("gps_ver", "no reply");

  // what is stored in each layer
  for (int l = 0; l < 3; l++) {
    String s;
    for (int i = 0; i < GPS_NCFG; i++) {
      uint32_t val;
      s += valget(UBX_LAYERS[l], GPS_CFG[i].key, val) ? String(val) : String("-");
      s += " ";
    }
    char k[16]; snprintf(k, sizeof k, "gps_cfg_%s", LAYER_NAME[l]);
    meta(k, "%s", s.c_str());
  }
  String want;
  for (int i = 0; i < GPS_NCFG; i++) { want += String(GPS_CFG[i].val); want += " "; }
  meta("gps_cfg_want", "%s", want.c_str());

  meta("gps_rate_asfound", "%.2f", rmcHz(RATE_WIN_MS));

  // degrade ram to 1 Hz, then the flight code's gpsConfig() must restore it
  uint8_t p[] = {0, UBX_LAYER_RAM, 0, 0, 0x01, 0x00, 0x21, 0x30, 0xE8, 0x03};
  ubxSend(gpsSerial, 0x06, 0x8A, p, sizeof p);
  delay(SETTLE_MS + 500);
  meta("gps_rate_degraded", "%.2f", rmcHz(RATE_WIN_MS));
  uint32_t t = millis();
  bool ack = gpsConfig(gpsSerial);
  meta("gps_cfg_ack", "%d,%lu", ack, (unsigned long)(millis() - t));
  delay(SETTLE_MS);
  meta("gps_rate_restored", "%.2f", rmcHz(RATE_WIN_MS));
}

void stream() {
  bnoMode("bno_mode_stream_start");
  Serial.println("H,I,ms,period_us,read_us,h,r,p,gx,gy,gz,amag,qw,qx,qy,qz,calsys,calgyr,calacc,calmag");
  char nmea[NMEA_MAX + 1]; size_t nl = 0;
  uint32_t gpsBytes = 0, nRead = 0;
  uint32_t t0 = millis(), tNext = micros(), tPrev = 0;
  while (gpsSerial.available()) gpsSerial.read();
  while (millis() - t0 < STREAM_MS) {
    while (gpsSerial.available()) {
      char c = gpsSerial.read(); gpsBytes++;
      gps.encode(c);
      if (c == '\n') {
        nmea[nl] = 0;
        if (nl && nmea[nl - 1] == '\r') nmea[nl - 1] = 0;
        if (nmea[0] == '$') Serial.printf("N,%lu,%s\n", (unsigned long)millis(), nmea);
        nl = 0;
      } else if (nl < NMEA_MAX) nmea[nl++] = c;
    }
    if ((int32_t)(micros() - tNext) < 0) continue;
    uint32_t ts = micros();
    tNext += IMU_DT_US;
    sensors_event_t e, g, a;
    bno.getEvent(&e, Adafruit_BNO055::VECTOR_EULER);
    bno.getEvent(&g, Adafruit_BNO055::VECTOR_GYROSCOPE);
    bno.getEvent(&a, Adafruit_BNO055::VECTOR_ACCELEROMETER);
    imu::Quaternion q = bno.getQuat();
    uint8_t cs, cg, ca, cm; bno.getCalibration(&cs, &cg, &ca, &cm);
    uint32_t rd = micros() - ts;
    float am = sqrtf(a.acceleration.x * a.acceleration.x + a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z);
    Serial.printf("I,%lu,%lu,%lu,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%.4f,%.5f,%.5f,%.5f,%.5f,%u,%u,%u,%u\n",
      (unsigned long)millis(), (unsigned long)(nRead ? ts - tPrev : 0), (unsigned long)rd,
      e.orientation.x, e.orientation.y, e.orientation.z, g.gyro.x, g.gyro.y, g.gyro.z, am,
      q.w(), q.x(), q.y(), q.z(), cs, cg, ca, cm);
    tPrev = ts; nRead++;
  }
  bnoMode("bno_mode_stream_end");
  meta("gps_bytes", "%lu,%lu", (unsigned long)gpsBytes, (unsigned long)STREAM_MS);
  meta("tgp", "passed=%lu failed=%lu fix=%lu loc_valid=%d alt_valid=%d sats=%lu",
    (unsigned long)gps.passedChecksum(), (unsigned long)gps.failedChecksum(),
    (unsigned long)gps.sentencesWithFix(), gps.location.isValid(), gps.altitude.isValid(),
    (unsigned long)gps.satellites.value());
  meta("gps_rx_overflow", "%d", gpsSerial.available() >= 2048);
  meta("heap_min", "%lu", (unsigned long)ESP.getMinFreeHeap());
}

void setup() {
  testSafe();                       // first, before anything can fail
  Serial.setTxBufferSize(8192);
  Serial.begin(115200);
  delay(1500);
  Serial.println("\nB,campaign");
  testSafe();                       // again so it lands in the log
  testEsp();
  bool imu = testImuStatic();
  testGpsStatic();
  if (imu) stream();
  testSafe();
  Serial.println("E,done");
}

void loop() { delay(1000); }
