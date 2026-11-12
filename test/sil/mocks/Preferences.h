#ifndef PREFERENCES_MOCK_H
#define PREFERENCES_MOCK_H

// STUB (H10): nothing is stored, every get returns its default (same as a fresh board).
// except --mag-cal: bno offsets ("off") read back as saved, zeros, so guide can arm

#include <cstddef>
#include <cstring>
#include "sim_io.h"

class Preferences {
public:
  bool begin(const char *, bool = false) { return true; }
  void end() {}
  bool clear() { return true; }
  bool getBool(const char *, bool d = false) { return d; }
  double getDouble(const char *, double d = 0) { return d; }
  size_t putBool(const char *, bool) { return 0; }
  size_t putDouble(const char *, double) { return 0; }
  size_t getBytesLength(const char *k) { return strcmp(k, "off") ? 0 : sil::mag_cal_bytes; }
  size_t getBytes(const char *k, void *p, size_t n) {
    if (strcmp(k, "off") || n != sil::mag_cal_bytes || !n) return 0;
    memset(p, 0, n);
    return n;
  }
  size_t putBytes(const char *, const void *, size_t) { return 0; }
};

#endif
