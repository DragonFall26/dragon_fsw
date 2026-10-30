#ifndef GPS_MOCK_H
#define GPS_MOCK_H

// u-blox receiver on Serial1: UBX NAV-PVT at 10 Hz, ACK and MON-VER replies.
// message layouts from the u-blox interface description, not from the flight parser (H6).
// errors and timing per H2. see docs/v2_sil_requirements.md

#include <cstdint>

namespace sil {

struct GpsParams {
  double lag_s       = 0.1;    // s, epoch to first byte on the wire. guess, swept in tests
  double alt_sigma   = 0.84;   // m, altitude error. measured static, TC-20261013-1715 (GPS-10)
  double hor_sigma   = 0.6;    // m, horizontal error. guess
  double err_tau     = 60.0;   // s, how slowly the position error wanders. guess
  double vel_sigma   = 0.05;   // m/s, doppler velocity noise. guess
  double vacc_m      = 2.5;    // m, receiver's reported vertical accuracy. guess
  double hacc_m      = 1.5;    // m, reported horizontal accuracy. guess
  double sacc_mps    = 0.3;    // m/s, reported speed accuracy. guess
  int    num_sv      = 12;     // measured (GPS-09)
  double pdop        = 1.2;    // guess
  double ack_delay_s = 0.024;  // measured (GPS-04)
  bool   off         = false;  // fault: receiver silent, no fixes and no replies
  unsigned seed      = 1;
};

extern GpsParams gps_p;

void gps_init();
// harness, every 0.1 s: true position (deg, m MSL) and velocity (NED, m/s) at time t
void gps_epoch(double t, double lat, double lon, double h_msl, double vn, double ve, double vd);
// what the last fix reported, for the truth log
double gps_last_alt();

}

#endif
