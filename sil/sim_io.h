#ifndef SIM_IO_H
#define SIM_IO_H

// shared state between the arduino mocks and the harness.
// mocks read/write here, harness owns the plant and fills it in.

#include <cstdint>
#include <cstdio>

namespace sil {

extern uint64_t t_us;              // sim clock, us since boot
void advance_us(uint64_t us);      // step the plant, defined by harness

const int NPINS = 64;
extern int pins[NPINS];            // digitalWrite levels
extern int servo_us[NPINS];        // last pulse width per pin, 0 = never written

struct ImuOut {
  float heading, roll, pitch;      // deg, bno euler packing
  float gx, gy, gz;                // rad/s, sensor frame
};
extern bool imu_present;           // false simulates bno.begin() failing
ImuOut imu_read();                 // defined by harness

struct GpsFix { bool valid; double lat, lng, alt; };
extern GpsFix gps_fix;

extern FILE *serial_out;           // where Serial.printf goes

}

#endif
