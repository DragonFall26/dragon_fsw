#ifndef LITTLEFS_MOCK_H
#define LITTLEFS_MOCK_H

// STUB (H10): no filesystem. begin() fails, so V2 prints "log FAIL" and runs without a log

#include "Arduino.h"

class File {
public:
  explicit operator bool() const { return false; }
  size_t write(const uint8_t *, size_t) { return 0; }
  size_t print(const char *) { return 0; }
  size_t printf(const char *, ...) { return 0; }
  void flush() {}
  void close() {}
  int available() { return 0; }
  int read() { return -1; }
  size_t read(uint8_t *, size_t) { return 0; }
  size_t size() const { return 0; }
  const char *name() const { return ""; }
  File openNextFile() { return File(); }
};

class LittleFSFS {
public:
  bool begin(bool = false) { return false; }
  bool exists(const char *) { return false; }
  File open(const char *, const char * = "r") { return File(); }
  bool remove(const char *) { return false; }
  size_t usedBytes() { return 0; }
  size_t totalBytes() { return 0; }
};

extern LittleFSFS LittleFS;

#endif
