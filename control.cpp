#include "control.h"
#include <math.h>

// ==== controls lead owns this file ====
// everything below is placeholder. replace with real lqr.

static const float R2D = 57.2957795f;
static const float QBAR_TRIM = 750.3f;   // Pa at V_trim

// K: state [phi theta psi p q r] rad -> [d_roll d_pitch d_yaw] rad
static const float K[3][6] = {
  {0.15811f, 0.0f,     0.0f,     0.04922f, 0.0f,     0.0f},
  {0.0f,     1.0f,     0.0f,     0.0f,     0.70564f, 0.0f},
  {0.0f,     0.0f,     1.0f,     0.0f,     0.0f,     0.70564f}
};

void controlInit() {
  // nothing yet
}

ControlCmd controlUpdate(const VehicleState &s) {
  ControlCmd c = {0, 0, 0};
  if (!s.valid) return c;   // hardware layer will center fins anyway

  float x[6] = {s.roll, s.pitch, s.yaw, s.p, s.q, s.r};
  float u[3];

  for (int i = 0; i < 3; i++) {
    float sum = 0;
    for (int j = 0; j < 6; j++) sum -= K[i][j] * x[j];
    u[i] = sum;
  }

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
