#include <cstdarg>
#include "Arduino.h"
#include "Wire.h"
#include "LittleFS.h"

namespace sil {
uint64_t t_us = 0;
int pins[NPINS] = {0};
int servo_us[NPINS] = {0};
bool imu_present = true;
GpsFix gps_fix = {false, 0, 0, 0};
FILE *serial_out = stdout;
}

HardwareSerial Serial(0);
TwoWire Wire;
LittleFSFS LittleFS;

unsigned long millis() { return (unsigned long)(sil::t_us / 1000); }
unsigned long micros() { return (unsigned long)sil::t_us; }
void delay(unsigned long ms) { sil::advance_us(ms * 1000ULL); }

void pinMode(uint8_t, uint8_t) {}

void digitalWrite(uint8_t pin, uint8_t val) {
  if (pin < sil::NPINS) sil::pins[pin] = val;
}

size_t HardwareSerial::printf(const char *fmt, ...) {
  if (num != 0 || !sil::serial_out) return 0;
  va_list ap;
  va_start(ap, fmt);
  int n = vfprintf(sil::serial_out, fmt, ap);
  va_end(ap);
  return n < 0 ? 0 : (size_t)n;
}

size_t HardwareSerial::print(const char *s) {
  if (num != 0 || !sil::serial_out) return 0;
  return (size_t)fprintf(sil::serial_out, "%s", s);
}

size_t HardwareSerial::println(const char *s) {
  if (num != 0 || !sil::serial_out) return 0;
  return (size_t)fprintf(sil::serial_out, "%s\n", s);
}
