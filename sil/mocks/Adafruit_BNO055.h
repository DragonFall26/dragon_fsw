#ifndef ADAFRUIT_BNO055_MOCK_H
#define ADAFRUIT_BNO055_MOCK_H

#include "Arduino.h"
#include "Wire.h"
#include "Adafruit_Sensor.h"

// matches the real lib: euler in deg (x=heading y=roll z=pitch), gyro in rad/s
class Adafruit_BNO055 {
public:
  typedef enum {
    VECTOR_ACCELEROMETER, VECTOR_MAGNETOMETER, VECTOR_GYROSCOPE,
    VECTOR_EULER, VECTOR_LINEARACCEL, VECTOR_GRAVITY
  } adafruit_vector_type_t;

  Adafruit_BNO055(int32_t = -1, uint8_t = 0x28, TwoWire * = &Wire) {}

  bool begin() { return sil::imu_present; }

  bool getEvent(sensors_event_t *e, adafruit_vector_type_t type) {
    sil::ImuOut m = sil::imu_read();
    *e = sensors_event_t{};
    if (type == VECTOR_EULER) {
      e->orientation.x = m.heading;
      e->orientation.y = m.roll;
      e->orientation.z = m.pitch;
    } else if (type == VECTOR_GYROSCOPE) {
      e->gyro.x = m.gx;
      e->gyro.y = m.gy;
      e->gyro.z = m.gz;
    } else if (type == VECTOR_ACCELEROMETER) {
      e->acceleration.x = m.ax;
      e->acceleration.y = m.ay;
      e->acceleration.z = m.az;
    }
    return true;
  }
};

#endif
