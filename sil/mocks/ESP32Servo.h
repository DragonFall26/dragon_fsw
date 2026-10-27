#ifndef ESP32SERVO_MOCK_H
#define ESP32SERVO_MOCK_H

#include "Arduino.h"

// real lib clamps writeMicroseconds to the attach() range, so this does too
class Servo {
public:
  void setPeriodHertz(int) {}
  int attach(int pin, int lo = 544, int hi = 2400) {
    pin_ = pin; lo_ = lo; hi_ = hi;
    return 1;
  }
  void writeMicroseconds(int us) {
    if (pin_ < 0 || pin_ >= sil::NPINS) return;
    if (us < lo_) us = lo_;
    if (us > hi_) us = hi_;
    sil::servo_us[pin_] = us;
  }
private:
  int pin_ = -1, lo_ = 544, hi_ = 2400;
};

#endif
