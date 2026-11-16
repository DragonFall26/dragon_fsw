#include "guidance.h"
#include <math.h>

const float GUIDE_TILT_MAX = 5.0f * 0.0174532925f;   // rad. raise only after SIL shows the inner loop holds it
const float GUIDE_DEADBAND = 5.0f;                    // m of miss below which the nose stays straight down
const float GUIDE_VD_MIN   = 10.0f;                   // m/s, floor on descent rate for time-to-go
const float CANOPY_VZ      = 6.0f;                    // m/s under canopy. docs/node_parameters.md: 5.1-7.3, unmeasured
const double EARTH_R       = 6371000.0;               // m
const double DEG2RAD       = 0.017453292519943295;

static void straightDown(GuidanceOut &o) {
  o.nose_des[0] = 0.0f; o.nose_des[1] = 0.0f; o.nose_des[2] = 1.0f;
  o.tilt = 0.0f;
}

GuidanceOut guidanceUpdate(const GuidanceIn &in) {
  GuidanceOut o;
  straightDown(o);
  o.miss_n = 0.0f; o.miss_e = 0.0f;

  float h_go = in.h_agl - in.h_chute;
  if (!(h_go > 0.0f)) return o;   // also catches nan
  if (!isfinite(in.rel_n) || !isfinite(in.rel_e) || !isfinite(in.vel_n) ||
      !isfinite(in.vel_e) || !isfinite(in.vel_d)) return o;

  // where we'd be when the chute opens if we stopped steering now
  float vd = in.vel_d > GUIDE_VD_MIN ? in.vel_d : GUIDE_VD_MIN;
  float t_go = h_go / vd;
  float pred_n = in.rel_n + in.vel_n * t_go;
  float pred_e = in.rel_e + in.vel_e * t_go;

  // aim at the target, or upwind of it so the canopy drifts onto it
  float aim_n = 0.0f, aim_e = 0.0f;
  if (in.canopy_offset && in.wind_valid && isfinite(in.wind_n) && isfinite(in.wind_e)) {
    float t_canopy = in.h_chute / CANOPY_VZ;
    aim_n = -in.wind_n * t_canopy;
    aim_e = -in.wind_e * t_canopy;
  }

  o.miss_n = aim_n - pred_n;
  o.miss_e = aim_e - pred_e;
  float miss = sqrtf(o.miss_n * o.miss_n + o.miss_e * o.miss_e);
  if (miss < GUIDE_DEADBAND) return o;

  // a weathervaning body falls along its nose: tilt t moves the landing point
  // h_go * tan(t) sideways over the rest of the fall
  float tilt = atanf(miss / h_go);
  if (tilt > GUIDE_TILT_MAX) tilt = GUIDE_TILT_MAX;
  float s = sinf(tilt);
  o.nose_des[0] = s * o.miss_n / miss;
  o.nose_des[1] = s * o.miss_e / miss;
  o.nose_des[2] = cosf(tilt);
  o.tilt = tilt;
  return o;
}

void latlonToNE(double lat0, double lon0, double lat, double lon, float &n, float &e) {
  n = (float)((lat - lat0) * DEG2RAD * EARTH_R);
  e = (float)((lon - lon0) * DEG2RAD * EARTH_R * cos(lat0 * DEG2RAD));
}

// the corridor is every disc centred on the segment target -> launch, radius growing
// linearly from r_land to r_launch (exactly the two discs plus the tangent lines).
// gap(t) = |p - c(t)| - r(t) is convex in t: find its minimum in closed form, clamp to the segment
bool inCorridor(float p_n, float p_e, float launch_n, float launch_e, float r_launch, float r_land) {
  if (!isfinite(p_n) || !isfinite(p_e) || !isfinite(launch_n) || !isfinite(launch_e) ||
      !isfinite(r_launch) || !isfinite(r_land)) return true;
  float d = sqrtf(launch_n * launch_n + launch_e * launch_e);
  float dr = r_launch - r_land;
  float t;
  if (d < 1.0f) t = 0.0f;                          // launch on the target: one disc
  else if (fabsf(dr) >= d) t = dr > 0.0f ? 1.0f : 0.0f;   // one disc holds the other
  else {
    float u = (p_n * launch_n + p_e * launch_e) / d;      // m along target -> launch
    float v = fabsf(p_n * launch_e - p_e * launch_n) / d; // m off the line
    t = (u + v * dr / sqrtf(d * d - dr * dr)) / d;
  }
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  float dn = p_n - t * launch_n, de = p_e - t * launch_e;
  float r = r_land + t * dr;
  return dn * dn + de * de <= r * r;
}

// h = (vt^2/g) ln cosh(g t / vt), solved for t: t = vt/g * acosh(e^x), x = g h / vt^2.
// acosh(e^x) = log1p(expm1(x) + sqrt(expm1(2x))), exact for small x where acoshf(expf(x))
// loses its digits; ~ x + ln 2 once e^x is huge
float fallTimeDrag(float h, float vt, float g) {
  if (!(h > 0.0f) || !(g > 0.0f)) return 0.0f;
  if (!(vt > 0.0f) || !isfinite(vt)) return sqrtf(2.0f * h / g);
  float x = g * h / (vt * vt);
  float a = x < 20.0f ? log1pf(expm1f(x) + sqrtf(expm1f(2.0f * x))) : x + 0.69314718f;
  return vt / g * a;
}
