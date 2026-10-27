#ifndef ADAFRUIT_SENSOR_MOCK_H
#define ADAFRUIT_SENSOR_MOCK_H

#include "Arduino.h"

// only the fields the flight code touches
typedef struct { float x, y, z; } sensors_vec_t;

typedef struct {
  int32_t version, sensor_id, type, timestamp;
  sensors_vec_t orientation;
  sensors_vec_t gyro;
} sensors_event_t;

#endif
