#ifndef CONTROL_H
#define CONTROL_H

// contract between hardware layer (Josh) and control layer (controls lead)
// hardware provides the state, control returns fin commands in body axes.
// hardware owns the mixer, servo direction, pin map, limits.

struct VehicleState {
  float roll;    // rad
  float pitch;   // rad
  float yaw;     // rad
  float p;       // rad/s
  float q;       // rad/s
  float r;       // rad/s
  float qbar;    // Pa, 0 if unknown
  float dt;      // s since last call
  bool  valid;   // false if imu dropped out
};

struct ControlCmd {
  float d_roll;   // deg, +-45
  float d_pitch;  // deg, +-45
  float d_yaw;    // deg, +-45
};

// called once at boot
void controlInit();

// called every 20 ms while in GUIDED. must return within 5 ms.
// must be side effect free. no delay(), no Serial, no globals that persist
// outside the control layer.
ControlCmd controlUpdate(const VehicleState &s);

#endif
