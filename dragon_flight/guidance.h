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

// flat-earth offset of (lat, lon) from (lat0, lon0), deg in, m out. fine over a few km
void latlonToNE(double lat0, double lon0, double lat, double lon, float &n, float &e);

#endif
