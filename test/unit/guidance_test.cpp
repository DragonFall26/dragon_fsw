// unit test for guidance.cpp, runs on the laptop:
//   g++ -std=c++17 -Wall -Idragon_flight test/unit/guidance_test.cpp dragon_flight/guidance.cpp -o /tmp/gt && /tmp/gt
#include "guidance.h"
#include <cmath>
#include <cstdio>

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("  ok    %s\n", msg); \
                              else { printf("  FAIL  %s\n", msg); fails++; } } while (0)

static const float D2R = 0.0174532925f;

// at rest, 400 m up, chute at 100 m, no wind
static GuidanceIn base() {
  GuidanceIn in = {};
  in.h_agl = 400; in.h_chute = 100; in.vel_d = 40;
  return in;
}

static bool down(const GuidanceOut &o) { return o.nose_des[0] == 0 && o.nose_des[1] == 0 && o.nose_des[2] == 1; }
static float unitErr(const GuidanceOut &o) {
  return fabsf(sqrtf(o.nose_des[0]*o.nose_des[0] + o.nose_des[1]*o.nose_des[1] + o.nose_des[2]*o.nose_des[2]) - 1);
}

int main() {
  printf("guidance\n");

  { GuidanceIn in = base();                         // over the target, still
    GuidanceOut o = guidanceUpdate(in);
    CHECK(down(o), "over the target: straight down"); }

  { GuidanceIn in = base(); in.rel_e = -100;        // target 100 m east
    GuidanceOut o = guidanceUpdate(in);
    CHECK(o.nose_des[1] > 0 && fabsf(o.nose_des[0]) < 1e-6f, "target east: nose tilts east, not north");
    CHECK(fabsf(o.tilt - 5 * D2R) < 1e-4f, "target 100 m away at 300 m to go: clamped at 5 deg");
    CHECK(unitErr(o) < 1e-6f, "nose_des is a unit vector"); }

  { GuidanceIn in = base(); in.rel_n = 200;         // target 200 m south
    GuidanceOut o = guidanceUpdate(in);
    CHECK(o.nose_des[0] < 0 && fabsf(o.nose_des[1]) < 1e-6f, "target south: nose tilts south"); }

  { GuidanceIn in = base(); in.rel_n = -10;         // 10 m off, below the clamp
    GuidanceOut o = guidanceUpdate(in);
    CHECK(fabsf(o.tilt - atanf(10.0f / 300)) < 1e-5f, "10 m miss at 300 m to go: tilt = atan(10/300)"); }

  { GuidanceIn in = base(); in.rel_e = 3;           // inside the deadband
    CHECK(down(guidanceUpdate(in)), "3 m off: inside the 5 m deadband, straight down"); }

  { GuidanceIn in = base(); in.rel_e = -50; in.vel_e = 10;   // already drifting past it
    // t_go = 300/40 = 7.5 s, lands 25 m east of the target if it stops steering
    GuidanceOut o = guidanceUpdate(in);
    CHECK(o.nose_des[1] < 0, "target 50 m east but drifting 75 m east: steers west (predicted landing point)");
    CHECK(fabsf(o.miss_e + 25) < 1e-3f, "predicted miss is 25 m"); }

  { GuidanceIn in = base(); in.vel_d = 0; in.rel_e = -50; in.vel_e = 1;   // just released, not falling yet
    GuidanceOut o = guidanceUpdate(in);
    CHECK(std::isfinite(o.tilt) && fabsf(o.miss_e - 20) < 1e-3f, "vel_d 0: time to go uses the 10 m/s floor, no divide by 0"); }

  { GuidanceIn in = base(); in.wind_e = 5; in.wind_valid = true;   // wind blowing toward the east
    CHECK(down(guidanceUpdate(in)), "parachute wind offset off (default): wind ignored, straight down");
    in.canopy_offset = true;
    GuidanceOut o = guidanceUpdate(in);
    // 100 m / 6 m/s under canopy = 16.7 s, drifts 83 m east: aim 83 m west
    CHECK(o.nose_des[1] < 0, "parachute wind offset on, wind toward east: aims west (upwind)");
    CHECK(fabsf(o.miss_e + 5 * 100 / 6.0f) < 1e-2f, "aim point is wind x time under canopy upwind");
    in.wind_valid = false;
    CHECK(down(guidanceUpdate(in)), "parachute wind offset on but no valid wind: straight down"); }

  { GuidanceIn in = base(); in.h_agl = 90; in.rel_e = -100;
    CHECK(down(guidanceUpdate(in)), "below the chute height: straight down"); }

  { GuidanceIn in = base(); in.rel_e = NAN;
    CHECK(down(guidanceUpdate(in)), "nan position: straight down"); }

  { GuidanceIn in = base(); in.h_agl = NAN;
    CHECK(down(guidanceUpdate(in)), "nan height: straight down"); }

  { float n, e;
    latlonToNE(30.0, -97.0, 30.001, -97.0, n, e);
    CHECK(fabsf(n - 111.19f) < 0.05f && fabsf(e) < 1e-3f, "0.001 deg north = 111.2 m north");
    latlonToNE(30.0, -97.0, 30.0, -96.999, n, e);
    CHECK(fabsf(e - 96.29f) < 0.05f && fabsf(n) < 1e-3f, "0.001 deg east at 30 N = 96.3 m east"); }

  // corridor: target at 0, launch 2000 m north, r 300 at launch, 500 at target
  { const float LN = 2000, LE = 0, RL = 300, RT = 500;
    CHECK(inCorridor(0, 0, LN, LE, RL, RT), "corridor: on the target: inside");
    CHECK(inCorridor(LN, LE, LN, LE, RL, RT), "corridor: on the launch point: inside");
    CHECK(inCorridor(0, 490, LN, LE, RL, RT) && !inCorridor(0, 510, LN, LE, RL, RT), "corridor: target disc edge at 500 m");
    CHECK(inCorridor(2290, 0, LN, LE, RL, RT) && !inCorridor(2310, 0, LN, LE, RL, RT), "corridor: launch disc edge at 300 m past launch");
    // tangent line: 0.1 n + 0.995 e = 500 (normal x = (500 - 300) / 2000), so at 1000 m north e = 402 m
    CHECK(inCorridor(1000, 401, LN, LE, RL, RT) && !inCorridor(1000, 403, LN, LE, RL, RT), "corridor: midway half-width 402 m (on the tangent line)");
    CHECK(!inCorridor(1000, 1000, LN, LE, RL, RT), "corridor: 1 km off the line: outside");
    CHECK(inCorridor(1000, -390, LN, LE, RL, RT) && !inCorridor(1000, -410, LN, LE, RL, RT), "corridor: symmetric on the other side");
    CHECK(!inCorridor(-600, 0, LN, LE, RL, RT), "corridor: 600 m beyond the target: outside");
    CHECK(inCorridor(100, 0, 0, 0, RL, RT) && !inCorridor(600, 0, 0, 0, RL, RT), "corridor: launch on the target: plain 500 m disc");
    CHECK(inCorridor(150, 0, 100, 0, 50, 500) && !inCorridor(0, 510, 100, 0, 50, 500), "corridor: launch disc inside the target disc: target disc only");
    CHECK(inCorridor(NAN, 0, LN, LE, RL, RT), "corridor: nan position: inside (never cuts on nan)"); }

  // backup timer fall time with drag
  { const float G = 9.80665f;
    float t0 = sqrtf(2 * 470 / G);
    CHECK(fabsf(fallTimeDrag(470, 1e5f, G) - t0) < 0.01f * t0, "fall time: huge vt matches sqrt(2h/g)");
    CHECK(fabsf(fallTimeDrag(670, 60, G) - 15.36f) < 0.05f, "fall time: 670 m at vt 60 = 15.4 s (hand calc)");
    CHECK(fallTimeDrag(470, 60, G) > t0, "fall time: drag makes it longer than vacuum");
    CHECK(fallTimeDrag(470, 49, G) > fallTimeDrag(470, 60, G), "fall time: lower vt, longer fall");
    float tb = fallTimeDrag(20000, 60, G);   // far past the expf switch
    CHECK(std::isfinite(tb) && fabsf(tb - (20000 / 60.0f + 60 / G * 0.6931f)) < 0.1f, "fall time: very long fall, no overflow");
    CHECK(fallTimeDrag(0, 60, G) == 0 && fallTimeDrag(NAN, 60, G) == 0, "fall time: no height or nan: 0");
    CHECK(fabsf(fallTimeDrag(470, NAN, G) - t0) < 1e-3f, "fall time: nan vt: vacuum (fastest, safe)"); }

  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
