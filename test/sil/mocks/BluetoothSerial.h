#ifndef BLUETOOTHSERIAL_MOCK_H
#define BLUETOOTHSERIAL_MOCK_H

// STUB: radio comes up, nobody ever connects

#include <cstddef>
#include <cstdint>

class BluetoothSerial {
public:
  bool begin(const char *) { return true; }
  void end() {}
  bool hasClient() { return false; }
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const uint8_t *, size_t n) { return n; }
};

#endif
