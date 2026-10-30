# Node parameters

Physical values for the node, where each came from, and how sure we are. The SIL plant and the flight code should take their numbers from here. Started 2026-10-26.

Status: **Measured**, **Derived** (calculated from other values, show the math), **Estimate** (engineering judgment), **Guess** (no basis yet), **Unknown**.

## Vehicle

| Parameter | Value | Source | Status |
|---|---|---|---|
| Mass, flight-ready | 2.20 kg | Joshua, 2026-10-26 | Estimate |
| Diameter | 0.115 m | Paper | Paper |
| Length | 0.785 m | Paper | Paper |

Other mass values: paper 1.64 kg, `The_Code.py` 4.0 kg (notes B28). The SIL plant uses 2.20 kg since 2026-10-27.

## Avionics mounting

| Parameter | Value | Source | Status |
|---|---|---|---|
| Avionics board orientation | Faces the parachute | Team, 2026-10-29 | Measured |
| BNO055 +Z axis | Out the nose (along the long axis) | Bench reading, 2026-10-29 | Measured |
| BNO055 Euler angles with the node nose-down | roll ≈ 0°, pitch ≈ ±180° | Bench reading, 2026-10-29 | Measured |
| BNO055 X/Y axes vs the fins | ? | Tip test toward fin 1, then fin 2 | Unknown. Needed before any flight with fins active |

Bench reading with the node held nose-down (±4° by eye): accelerometer (0.46, −0.23, −9.87) m/s². Gravity is along −Z, so +Z points down, out the nose. Tilt from vertical: `atan(sqrt(0.46² + 0.23²) / 9.87) ≈ 3°`, which agrees with the ±4° estimate. The quaternion gives the same 3.0°.

Nose-down puts Euler pitch at its ±180° wrap, so a small wobble reads as a ~355° jump (seen in the same test). Roll ±90°, the singular angle on this clone, happens with the node horizontal. See notes B13.

## Recovery

| Parameter | Value | Source | Status |
|---|---|---|---|
| Chute diameter | 3.5 ft (1.067 m), area 0.894 m² | Recovery teammate, 2026-10-26 | Measured |
| Chute type | ? (flat or projected diameter also unconfirmed) | Recovery teammate | Unknown |
| Chute CdA | 0.67 m² (flat round, Cd 0.75) to 1.34 m² (elliptical, Cd 1.5) | Derived from diameter; Cd depends on type | Derived |
| Chute CdA in SIL plant | 0.8 m² | Back-calculated from an assumed 6 m/s landing at 1.64 kg | Guess, replace |
| Chute opening time (pin HIGH to full drag) | 0.5 s | SIL plant | Guess |
| Max safe landing speed | ? | See below | Unknown |
| Lowest safe chute altitude (`CHUTE_MIN_AGL`) | 30 m | Set for a drone test (notes, decisions table) | Guess |

CdA from the chute: `CdA = Cd * (pi/4) * D^2`. Flat round chute Cd ≈ 0.75.
Landing speed under canopy: `v = sqrt(2*m*g / (rho*CdA))`.

### Max safe landing speed: estimates

| Method | Value |
|---|---|
| NASA Student Launch limit, 75 ft·lbf (102 J) at 2.2 kg | 9.6 m/s (upper limit) |
| Hobby rocketry practice | 4.5–6 m/s |
| Expected under our chute at 2.2 kg | 7.3 m/s (flat, 58 J) or 5.1 m/s (elliptical, 29 J) |
| Drop test of the data vault from height h (`v = sqrt(2*g*h)`; 6 m/s ≈ 1.8 m) | Not done |

## Cutdowns and timing

| Parameter | Value | Source | Status |
|---|---|---|---|
| Tether nichrome on time (`T_REL_PULSE_MS`) | 0.5 s | Code | Guess, unmeasured |
| Chute nichrome on time (`T_CHUTE_MS`) | 0.8 s | Code | Guess, unmeasured |
| Time to burn through the line | ? | Bench test | Unknown |
| GPS delay (`GPS_LAG_S`) | 0.3 s | Code | Guess, unmeasured |
