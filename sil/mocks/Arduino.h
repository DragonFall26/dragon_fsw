#ifndef ARDUINO_MOCK_H
#define ARDUINO_MOCK_H

#include <cstdint>
#include <cstddef>
#include <cmath>
#include <math.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>   // the real esp32 Arduino.h pulls these in too
#include "sim_io.h"

#define PI     3.1415926535897932384626433832795
#define TWO_PI 6.283185307179586476925286766559
#define HIGH   1
#define LOW    0
#define INPUT  0
#define OUTPUT 1
#define SERIAL_8N1 0x800001c

unsigned long millis();
unsigned long micros();
void delay(unsigned long ms);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);

class HardwareSerial {
public:
  explicit HardwareSerial(int n) : num(n) {}
  void begin(unsigned long, uint32_t = SERIAL_8N1, int8_t = -1, int8_t = -1) {}
  size_t setRxBufferSize(size_t n) { return n; }
  int available() { return 0; }
  int read() { return -1; }
  size_t write(uint8_t) { return 1; }                      // STUB (H6): bytes to the gps are dropped
  size_t write(const uint8_t *, size_t n) { return n; }
  size_t printf(const char *fmt, ...);
  size_t print(const char *s);
  size_t println(const char *s);
private:
  int num;
};

extern HardwareSerial Serial;

#endif
