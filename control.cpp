#include "control.h"
#include <math.h>

// ==== controls lead owns this file ====
// everything below is placeholder. replace with real lqr.

static const float R2D = 57.2957795f;
static const float QBAR_TRIM = 750.3f;   // Pa at V_trim

// K: state [phi theta psi p q r] rad -> [d_roll d_pitch d_yaw] rad.
// angle columns now act on the quaternion tilt error, not euler angles
static const float K[3][6] = {
  {0.15811f, 0.0f,     0.0f,     0.04922f, 0.0f,     0.0f},
  {0.0f,     1.0f,     0.0f,     0.0f,     0.70564f, 0.0f},
  {0.0f,     0.0f,     1.0f,     0.0f,     0.0f,     0.70564f}
};

void controlInit() {
  // nothing yet
}

ControlCmd controlUpdate(const VehicleState &s, const ControlRef &ref) {
  ControlCmd c = {0, 0, 0};
  if (!s.valid) return c;   // hardware layer will center fins anyway

  // body axes in NED: columns of the body->NED dcm
  float w = s.quat[0], x = s.quat[1], y = s.quat[2], z = s.quat[3];
  float bx[3] = {1 - 2*(y*y + z*z), 2*(x*y + w*z),     2*(x*z - w*y)};
  float by[3] = {2*(x*y - w*z),     1 - 2*(x*x + z*z), 2*(y*z + w*x)};
  float bz[3] = {2*(x*z + w*y),     2*(y*z - w*x),     1 - 2*(x*x + y*y)};

  // rotation that takes the nose onto nose_des (NED), seen about body y and z.
  // roll about the nose is free: the body is symmetric
  const float *n = ref.nose_des;
  float e[3] = {bx[1]*n[2] - bx[2]*n[1], bx[2]*n[0] - bx[0]*n[2], bx[0]*n[1] - bx[1]*n[0]};
  float e_y = by[0]*e[0] + by[1]*e[1] + by[2]*e[2];
  float e_z = bz[0]*e[0] + bz[1]*e[1] + bz[2]*e[2];

  float u[3];
  u[0] = -K[0][3] * s.p;
  u[1] =  K[1][1] * e_y - K[1][4] * s.q;
  u[2] =  K[2][2] * e_z - K[2][5] * s.r;

  // dynamic pressure normalization, skip if no qbar
  if (s.qbar > 50.0f) {
    float g = QBAR_TRIM / s.qbar;
    if (g > 3.0f) g = 3.0f;
    if (g < 0.3f) g = 0.3f;
    for (int i = 0; i < 3; i++) u[i] *= g;
  }

  c.d_roll  = u[0] * R2D;
  c.d_pitch = u[1] * R2D;
  c.d_yaw   = u[2] * R2D;
  return c;
}
