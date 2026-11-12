#ifndef SIM_IO_H
#define SIM_IO_H

// shared state between the arduino mocks and the harness.
// mocks read/write here, harness owns the plant and fills it in.

#include <cstdint>
#include <cstdio>
#include <cstddef>

namespace sil {

extern uint64_t t_us;              // sim clock, us since boot
void advance_us(uint64_t us);      // step the plant, defined by harness

const int NPINS = 64;
extern int pins[NPINS];            // digitalWrite levels
extern int servo_us[NPINS];        // last pulse width per pin, 0 = never written

struct ImuOut {
  float heading, roll, pitch;      // deg, bno euler packing
  float qw, qx, qy, qz;            // bno quaternion, sensor -> ENU
  float gx, gy, gz;                // rad/s, sensor frame
  float ax, ay, az;                // m/s^2, specific force, sensor frame
};
extern bool imu_present;           // false simulates bno.begin() failing
extern size_t mag_cal_bytes;       // --mag-cal: size of the saved bno offsets, 0 = none saved
ImuOut imu_read();                 // defined by harness

// Serial1 <-> gps mock (gps_mock.cpp)
int  gps_rx_available();
int  gps_rx_read();
void gps_tx(uint8_t b);
void gps_rx_cap(size_t n);
long gps_dropped();
double gps_last_drop_t();   // s, -1 = none

extern FILE *serial_out;           // where Serial.printf goes

// Serial (usb) input: --cmd lines, as if typed in the monitor
void usb_type(const char *line);
int  usb_rx_available();
int  usb_rx_read();

}

#endif
