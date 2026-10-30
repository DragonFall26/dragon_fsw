#ifndef CONTROL_H
#define CONTROL_H

// contract between hardware layer (Josh) and control layer (controls lead)
// hardware provides the state, control returns fin commands in body axes.
// hardware owns the mixer, servo direction, pin map, limits, imu mounting.
//
// frames: body x = nose, y and z across (same as test/sil/plant.h). world = NED.
// nose-down is the normal flight attitude: body x along NED +z.

struct VehicleState {
  float quat[4]; // body -> NED, w x y z, unit length
  float p;       // rad/s, about body x (roll)
  float q;       // rad/s, about body y
  float r;       // rad/s, about body z
  float qbar;    // Pa, 0 if unknown
  float dt;      // s since last call
  bool  valid;   // false if imu dropped out
};

// what guidance wants. no guidance = straight down
struct ControlRef {
  float nose_des[3];   // NED unit vector, (0, 0, 1) = straight down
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
ControlCmd controlUpdate(const VehicleState &s, const ControlRef &ref);

#endif
