#ifndef ADAFRUIT_BNO055_MOCK_H
#define ADAFRUIT_BNO055_MOCK_H

#include "Arduino.h"
#include "Wire.h"
#include "Adafruit_Sensor.h"

// stand-in for utility/imumaths.h, only what the flight code uses
namespace imu {
class Quaternion {
public:
  Quaternion(double w = 1, double x = 0, double y = 0, double z = 0) : w_(w), x_(x), y_(y), z_(z) {}
  double w() const { return w_; }
  double x() const { return x_; }
  double y() const { return y_; }
  double z() const { return z_; }
private:
  double w_, x_, y_, z_;
};
}

typedef struct {
  int16_t accel_offset_x, accel_offset_y, accel_offset_z;
  int16_t mag_offset_x, mag_offset_y, mag_offset_z;
  int16_t gyro_offset_x, gyro_offset_y, gyro_offset_z;
  int16_t accel_radius, mag_radius;
} adafruit_bno055_offsets_t;

// matches the real lib: euler in deg (x=heading y=roll z=pitch), gyro in rad/s,
// quaternion sensor -> ENU
class Adafruit_BNO055 {
public:
  typedef enum {
    VECTOR_ACCELEROMETER, VECTOR_MAGNETOMETER, VECTOR_GYROSCOPE,
    VECTOR_EULER, VECTOR_LINEARACCEL, VECTOR_GRAVITY
  } adafruit_vector_type_t;

  Adafruit_BNO055(int32_t = -1, uint8_t = 0x28, TwoWire * = &Wire) {}

  bool begin() { return sil::imu_present; }

  // calibration: STUB, never calibrated, nothing to save
  void getCalibration(uint8_t *s, uint8_t *g, uint8_t *a, uint8_t *m) { *s = *g = *a = *m = 0; }
  bool getSensorOffsets(adafruit_bno055_offsets_t &) { return false; }
  void setSensorOffsets(const adafruit_bno055_offsets_t &) {}

  imu::Quaternion getQuat() {
    sil::ImuOut m = sil::imu_read();
    return imu::Quaternion(m.qw, m.qx, m.qy, m.qz);
  }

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
