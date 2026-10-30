// gps setup for the test campaign only. the flight sketch has its own (UBX NAV-PVT, NMEA off).
// gps is a u-blox M10 (sold as NEO-M8N). config uses UBX-CFG-VALSET; the M10 also
// accepts the M8 messages (CFG-RATE, CFG-NAV5, CFG-MSG), checked 2026-10-15.
#pragma once
#include <Arduino.h>

const uint32_t GPS_BAUD      = 38400;
const uint32_t GPS_ACK_MS    = 1000;
const uint8_t  UBX_LAYER_RAM = 0x01;
struct GpsKV { uint32_t key; uint8_t size; uint32_t val; };
const GpsKV GPS_CFG[] = {
  {0x30210001, 2, 100},   // RATE-MEAS 100 ms, 10 Hz
  {0x30210002, 2, 1},     // RATE-NAV 1 fix per measurement
  {0x20110021, 1, 6},     // NAVSPG-DYNMODEL airborne <1g
  {0x209100bb, 1, 1},     // GGA on, tinygps needs it for alt
  {0x209100ac, 1, 1},     // RMC on, tinygps needs it for speed
  {0x209100c0, 1, 0},     // GSA off, 38400 can't carry all at 10 Hz
  {0x209100c5, 1, 0},     // GSV off
  {0x209100ca, 1, 0},     // GLL off
  {0x209100b1, 1, 0},     // VTG off
};
const int GPS_NCFG = sizeof(GPS_CFG) / sizeof(GPS_CFG[0]);

inline void ubxSend(HardwareSerial &s, uint8_t cls, uint8_t id, const uint8_t *p, uint16_t n) {
  uint8_t h[6] = {0xB5, 0x62, cls, id, (uint8_t)n, (uint8_t)(n >> 8)};
  uint8_t ca = 0, cb = 0;
  for (int i = 2; i < 6; i++)    { ca += h[i]; cb += ca; }
  for (uint16_t i = 0; i < n; i++) { ca += p[i]; cb += ca; }
  s.write(h, 6); s.write(p, n); s.write(ca); s.write(cb);
}

// send GPS_CFG to ram, wait for ack. true on ack.
// module also has these saved, resent every boot in case it lost them.
inline bool gpsConfig(HardwareSerial &s) {
  uint8_t p[64]; size_t n = 0;
  p[n++] = 0; p[n++] = UBX_LAYER_RAM; p[n++] = 0; p[n++] = 0;
  for (const GpsKV &kv : GPS_CFG) {
    for (int k = 0; k < 4; k++)       p[n++] = kv.key >> (8 * k);
    for (int k = 0; k < kv.size; k++) p[n++] = kv.val >> (8 * k);
  }
  while (s.available()) s.read();
  ubxSend(s, 0x06, 0x8A, p, n);

  // look for ACK-ACK {05 01 len 2 06 8A}, ignore nmea in between
  const uint8_t ACK[] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A};
  size_t m = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < GPS_ACK_MS) {
    if (!s.available()) continue;
    uint8_t c = s.read();
    m = (c == ACK[m]) ? m + 1 : (c == ACK[0] ? 1 : 0);
    if (m == sizeof(ACK)) return true;
  }
  return false;
}
