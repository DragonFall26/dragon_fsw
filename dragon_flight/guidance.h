#ifndef GUIDANCE_H
#define GUIDANCE_H

// guidance: where should the nose point. pure functions, no hardware, no globals
// (same rules as controlUpdate). output feeds ControlRef.nose_des in control.h.
// frames: NED, positions in m relative to the target. how it works: README.md

struct GuidanceIn {
  float rel_n, rel_e;          // m, vehicle position minus target position
  float vel_n, vel_e, vel_d;   // m/s, gps, vel_d positive down
  float h_agl;                 // m above the ground reference
  float h_chute;               // m AGL where the chute opens and guidance ends
  float wind_n, wind_e;        // m/s, ignored unless wind_valid
  bool  wind_valid;
  bool  canopy_offset;         // parachute wind offset: aim upwind by the drift expected under the parachute
};

struct GuidanceOut {
  float nose_des[3];           // NED unit vector, (0, 0, 1) = straight down
  float tilt;                  // rad from straight down
  float miss_n, miss_e;        // m, aim point minus predicted chute-opening point
};

GuidanceOut guidanceUpdate(const GuidanceIn &in);

// corridor: disc r_land around the target (origin), disc r_launch around the launch
// point (launch_n, launch_e), and the two tangent lines joining them. p = vehicle,
// m from the target. true inside or on the edge; true for nan (no evidence of leaving)
bool inCorridor(float p_n, float p_e, float launch_n, float launch_e, float r_launch, float r_land);

// s to fall h m from rest with quadratic drag, terminal speed vt. vt -> inf gives sqrt(2h/g).
// 0 for h <= 0 or nan, sqrt(2h/g) for vt <= 0 or nan (the faster, safe answer)
float fallTimeDrag(float h, float vt, float g);

// flat-earth offset of (lat, lon) from (lat0, lon0), deg in, m out. fine over a few km
void latlonToNE(double lat0, double lon0, double lat, double lon, float &n, float &e);

#endif
