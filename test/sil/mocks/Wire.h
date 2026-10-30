#ifndef WIRE_MOCK_H
#define WIRE_MOCK_H

#include "Arduino.h"

class TwoWire {
public:
  bool begin(int = -1, int = -1, uint32_t = 0) { return true; }
  void setClock(uint32_t) {}
  void setTimeOut(uint16_t) {}
};

extern TwoWire Wire;

#endif
