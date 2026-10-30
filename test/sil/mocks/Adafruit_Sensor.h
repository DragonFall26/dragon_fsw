#ifndef ADAFRUIT_SENSOR_MOCK_H
#define ADAFRUIT_SENSOR_MOCK_H

#include "Arduino.h"

// only the fields the flight code touches. a union, like the real lib
typedef struct { float x, y, z; } sensors_vec_t;

typedef struct {
  int32_t version, sensor_id, type, timestamp;
  union {
    sensors_vec_t acceleration;   // m/s^2
    sensors_vec_t orientation;    // deg
    sensors_vec_t gyro;           // rad/s
  };
} sensors_event_t;

#endif
