#ifndef PREFERENCES_MOCK_H
#define PREFERENCES_MOCK_H

// STUB (H10): nothing is stored, every get returns its default (same as a fresh board)

#include <cstddef>

class Preferences {
public:
  bool begin(const char *, bool = false) { return true; }
  void end() {}
  bool clear() { return true; }
  bool getBool(const char *, bool d = false) { return d; }
  double getDouble(const char *, double d = 0) { return d; }
  float  getFloat(const char *, float d = 0) { return d; }
  size_t putBool(const char *, bool) { return 0; }
  size_t putDouble(const char *, double) { return 0; }
  size_t putFloat(const char *, float) { return 0; }
  size_t getBytesLength(const char *) { return 0; }
  size_t getBytes(const char *, void *, size_t) { return 0; }
  size_t putBytes(const char *, const void *, size_t) { return 0; }
};

#endif
