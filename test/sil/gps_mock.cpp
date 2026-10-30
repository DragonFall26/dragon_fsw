#include "gps_mock.h"
#include "sim_io.h"
#include <cmath>
#include <cstring>
#include <deque>
#include <random>

namespace sil {

GpsParams gps_p;

namespace {

const double BYTE_S = 10.0 / 38400.0;   // 8N1 at GPS_BAUD: 10 bits per byte

struct RxByte { uint64_t t_us; uint8_t b; };
std::deque<RxByte> wire;     // sent by the receiver, not yet arrived
std::deque<uint8_t> rxbuf;   // arrived, waiting in the esp32 uart buffer
size_t rx_cap = 256 + 128;   // esp32 default buffer + hw fifo, until setRxBufferSize
uint64_t line_free_us = 0;
long dropped = 0;
double t_last_drop = -1;

std::mt19937 rng;
std::normal_distribution<double> N01(0.0, 1.0);
double e_n = 0, e_e = 0, e_h = 0;   // wandering position error, m
double last_alt = NAN;

// receiver -> esp32: frame, checksum, queue each byte at the baud rate
void send(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len, double t_start) {
  uint8_t f[8 + 256];
  f[0] = 0xB5; f[1] = 0x62; f[2] = cls; f[3] = id;
  f[4] = len & 0xFF; f[5] = len >> 8;
  memcpy(f + 6, pl, len);
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6 + len; i++) { a += f[i]; b += a; }
  f[6 + len] = a; f[7 + len] = b;
  uint64_t t = (uint64_t)(t_start * 1e6);
  if (t < line_free_us) t = line_free_us;
  for (int i = 0; i < 8 + len; i++) {
    wire.push_back({t, f[i]});
    t += (uint64_t)(BYTE_S * 1e6);
  }
  line_free_us = t;
}

void put_u2(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
void put_u4(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
void put_i4(uint8_t *p, int32_t v)  { memcpy(p, &v, 4); }

// first-order gauss-markov: error with std sigma that wanders over ~tau
void wander(double &e, double sigma, double dt) {
  double k = exp(-dt / gps_p.err_tau);
  e = k * e + sigma * sqrt(1 - k * k) * N01(rng);
}

// esp32 -> receiver: our own ubx parser, from the interface description
uint8_t st = 0, cls, id, cka, ckb, pl[256];
uint16_t len, idx;

void reply(double t) {
  if (gps_p.off) return;
  if (cls == 0x06) {                            // any CFG: ACK-ACK
    uint8_t ack[2] = {cls, id};
    send(0x05, 0x01, ack, 2, t + gps_p.ack_delay_s);
  } else if (cls == 0x0A && id == 0x04) {       // MON-VER poll
    uint8_t v[70] = {};
    strcpy((char *)v, "ROM SPG 5.10 (sil mock)");   // fw per CLAUDE.md
    strcpy((char *)v + 30, "000A0000");
    strcpy((char *)v + 40, "sil mock, not real hardware");
    send(0x0A, 0x04, v, sizeof v, t + gps_p.ack_delay_s);
  }
}

void rx_byte(uint8_t b, double t) {
  switch (st) {
    case 0: st = (b == 0xB5); break;
    case 1: st = (b == 0x62) ? 2 : 0; break;
    case 2: cls = b; cka = ckb = b; st = 3; break;
    case 3: id = b; cka += b; ckb += cka; st = 4; break;
    case 4: len = b; cka += b; ckb += cka; st = 5; break;
    case 5:
      len |= b << 8; cka += b; ckb += cka; idx = 0;
      st = len > sizeof pl ? 0 : (len ? 6 : 7);
      break;
    case 6: pl[idx++] = b; cka += b; ckb += cka; if (idx >= len) st = 7; break;
    case 7: st = (b == cka) ? 8 : 0; break;
    case 8: if (b == ckb) reply(t); st = 0; break;
  }
}

// move arrived bytes into the uart buffer. full buffer drops the new byte, like the real uart
void arrive() {
  while (!wire.empty() && wire.front().t_us <= t_us) {
    if (rxbuf.size() < rx_cap) rxbuf.push_back(wire.front().b);
    else { dropped++; t_last_drop = wire.front().t_us * 1e-6; }
    wire.pop_front();
  }
}

}  // namespace

void gps_init() {
  rng.seed(gps_p.seed);
  wander(e_h, gps_p.alt_sigma, 1e9);   // start from a random point of the error, not 0
  wander(e_n, gps_p.hor_sigma, 1e9);
  wander(e_e, gps_p.hor_sigma, 1e9);
}

void gps_epoch(double t, double lat, double lon, double h_msl, double vn, double ve, double vd) {
  wander(e_n, gps_p.hor_sigma, 0.1);
  wander(e_e, gps_p.hor_sigma, 0.1);
  wander(e_h, gps_p.alt_sigma, 0.1);
  if (gps_p.off) return;

  const double R = 6371000.0, D = 57.29577951308232;
  double la = lat + e_n / R * D;
  double lo = lon + e_e / (R * cos(lat / D)) * D;
  double h  = h_msl + e_h;
  last_alt = h;

  // NAV-PVT, 92 bytes. offsets from the u-blox interface description
  uint8_t p[92] = {};
  put_u4(p + 0,  (uint32_t)lround(t * 1000));                     // iTOW, ms
  p[20] = 3;                                                       // fixType 3d
  p[21] = 0x01;                                                    // flags: gnssFixOK
  p[23] = (uint8_t)gps_p.num_sv;                                   // numSV
  put_i4(p + 24, (int32_t)lround(lo * 1e7));                       // lon, 1e-7 deg
  put_i4(p + 28, (int32_t)lround(la * 1e7));                       // lat
  put_i4(p + 32, (int32_t)lround(h * 1000));                       // height above ellipsoid, mm (geoid = 0 here)
  put_i4(p + 36, (int32_t)lround(h * 1000));                       // hMSL, mm
  put_u4(p + 40, (uint32_t)lround(gps_p.hacc_m * 1000));           // hAcc, mm
  put_u4(p + 44, (uint32_t)lround(gps_p.vacc_m * 1000));           // vAcc, mm
  put_i4(p + 48, (int32_t)lround((vn + gps_p.vel_sigma * N01(rng)) * 1000));   // velN, mm/s
  put_i4(p + 52, (int32_t)lround((ve + gps_p.vel_sigma * N01(rng)) * 1000));   // velE
  put_i4(p + 56, (int32_t)lround((vd + gps_p.vel_sigma * N01(rng)) * 1000));   // velD, down positive
  put_i4(p + 60, (int32_t)lround(sqrt(vn * vn + ve * ve) * 1000)); // gSpeed
  put_u4(p + 68, (uint32_t)lround(gps_p.sacc_mps * 1000));         // sAcc, mm/s
  put_u2(p + 76, (uint16_t)lround(gps_p.pdop * 100));              // pDOP, 0.01
  send(0x01, 0x07, p, sizeof p, t + gps_p.lag_s);
}

double gps_last_alt() { return last_alt; }

// called by the Serial1 mock
int gps_rx_available() { arrive(); return (int)rxbuf.size(); }
int gps_rx_read() {
  arrive();
  if (rxbuf.empty()) return -1;
  uint8_t b = rxbuf.front();
  rxbuf.pop_front();
  return b;
}
void gps_tx(uint8_t b) { rx_byte(b, t_us * 1e-6); }
void gps_rx_cap(size_t n) { rx_cap = n + 128; }
long gps_dropped() { return dropped; }
double gps_last_drop_t() { return t_last_drop; }

}
