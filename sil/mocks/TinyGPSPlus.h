#ifndef TINYGPSPLUS_MOCK_H
#define TINYGPSPLUS_MOCK_H

#include "Arduino.h"

// no nmea parsing, the harness writes the fix directly
struct TinyGPSLocation {
  bool isValid() const { return sil::gps_fix.valid; }
  double lat() const { return sil::gps_fix.lat; }
  double lng() const { return sil::gps_fix.lng; }
};

struct TinyGPSAltitude {
  double meters() const { return sil::gps_fix.alt; }
};

class TinyGPSPlus {
public:
  bool encode(char) { return false; }
  TinyGPSLocation location;
  TinyGPSAltitude altitude;
};

#endif
