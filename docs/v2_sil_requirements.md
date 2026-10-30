# V2 SIL campaign: requirements

Requirements for the V2 hardware layer (`dragon_flight.ino`), verified in the SIL. Started 2026-10-26.

- **Unit under test:** V2 hardware layer: modes, release detection, cutdowns, recovery, sensor validation.
- **Out of scope:** the controller (`control.cpp`, placeholder LQR). Attitude results are recorded, not judged.
- **Physical values:** `docs/node_parameters.md`.
- **TBD** = to be determined (a number still to come from analysis or test).

## Requirements (draft)

| ID | Requirement | Open review comments |
|---|---|---|
| R1 | The software shall drive GPIO13_PARA high for 4 s once armed, after release, and when the vehicle has a true altitude between 110 m and TBD m AGL. | "After release" fixes the ascent firing; write "after release (R2c)" so it uses the shared definition. "Once armed" is now redundant (release implies armed). 4 s is a burn time, from a bench test. Lower bound = lowest safe altitude, from the SIL sweep. |
| R2a | After arming, the software shall drive GPIO14_TETHER high for 2 s when the vehicle has a true altitude between 490 m and 510 m AGL. | Add "first reaches", or the pin can fire again on every pass through the window. 2 s is a burn time, from a bench test. ±10 m needs GPS altitude error well under 10 m. **V2 today does not cut while the IMU is invalid: expected to fail.** |
| R2b | If release (R2c) is not detected within 4 s of the start of a cut, the software shall cut again, up to 4 attempts. | State "4 attempts in total" (first cut + 3 retries). **V2 today: 2 attempts at 1.5 s (`REL_ATTEMPTS`, `T_REL_RETRY_MS`): expected to fail.** |
| R2c | The software shall declare release when the IMU acceleration magnitude is < 6.0 m/s² for TBD ms (TBD samples at 50 Hz), or the GPS descent rate is > TBD m/s for TBD ms (TBD fixes at 10 Hz). | Durations TBD: long enough to reject a jolt on the balloon, short enough to catch the ~2 s free-fall signal. V2 today: < 3.0 m/s² for 300 ms (`FREEFALL_ACC`, `FREEFALL_MS`), GPS descent > 8 m/s on a single fix (`GPS_DESCENT_VZ`). Code not yet changed to 6.0. Used by R1 ("after release"). |
| R2d | After arming and before release, the software shall start the cut sequence of R2a/R2b when the GPS position is more than TBD m from the launch site. | Drafted by reviewer, not yet reviewed by Joshua. Radius TBD. **Not implemented in V2: expected to fail.** |
| R3 | The software shall enter the mode it was in before reset after a mid-flight reboot within 500 ms. | 500 ms is TBD: boot time needs a test on the board (HIL). Covers watchdog reset and brownout. A complete power loss clears RTC memory: V2 cannot meet it today. |
| R4 | The software shall ensure GPIO13_PARA and GPIO14_TETHER are never driven high before it has armed at ≥ 20 m AGL true altitude. | GPIO14 boot pulse (notes B11) happens before the software runs: needs a separate hardware requirement. |
| R5 | After a reset in GUIDED mode, the software shall drive GPIO13_PARA high at once if the last altitude saved before the reset is ≤ 175 m AGL. Otherwise it shall resume GUIDED and meet R1; if it has no valid altitude within TBD s after the reset, it shall drive GPIO13_PARA high. | 175 m = chute altitude 100 m + top speed 50 m/s × sensor start-up 1.5 s (the two `delay()` calls in `setup()`; GPS configuration time not included). Start-up time to be measured on the board. Needs the altitude saved in `Persist` every tick: **not in V2 today (it saves only the release height). V2 fires the chute at once after any reset in the fall: expected to fail above 175 m.** If the GPS does not answer after the reset, `setup()` can block ~15 s (run 1), so the fallback must be an `esp_timer` started before the slow init: R5b. A check in `loop()` cannot run then. |
| R5b | After a reset during the fall, the software shall restart the backup chute timer so that it expires no later than the time a drag-free fall from the post-reset altitude and descent rate takes to reach the floor. With no valid descent rate, it shall use the fastest possible: a drag-free fall from the release altitude. | Rationale: `t = (-v + sqrt(v^2 + 2g(h - h_floor))) / g`; drag-free is the fastest fall, so the timer can only fire early. Worst-case `v = sqrt(2g(h_release - h))`; release altitude is in RTC memory. Floor = lowest safe altitude (TBD). **Not implemented in V2: expected to fail.** |
| R6 | The software shall read the IMU and run the control loop at 50 Hz, and process GPS fixes at 10 Hz. | Durations in other requirements are written in time; sample counts are derived from these rates and must be rechecked if a rate changes. Bench: 3,000 of 3,000 IMU samples at 50 Hz, GPS 10.00 Hz (TC-20261013-1715). |

## Revision history

How each requirement changed in review, and what the review caught.

### R1: parachute

| Rev | Text | Defect found in review |
|---|---|---|
| 1 | The software shall deploy the parachute at the set floor. | Software cannot deploy a chute, only drive a pin. No tolerance. No reference for altitude. Silent on firing too early. |
| 2 | ...drive GPIO13_PARA high when the vehicle state has an altitude ≤ 100 m AGL within ±10 m and after it is in free fall. | "≤ 100" and "±10" disagree. Software's estimate, not true altitude. A dead IMU never sees free fall. No "at most once". |
| 3 | ...drive GPIO13_PARA high when the vehicle has a true altitude ≤ 100 m AGL 4 times at a 2 s interval until deployment is detected by the IMU or GPS. | True on the launch pad (0 ≤ 100): conflicts with R4. No lower bound: passes at 2 m. From 100 m the fall takes ~2 s, so a 2 s retry happens at the ground. |
| 4 | ...drive GPIO13_PARA high for 4 s once armed and when the vehicle has a true altitude between 110 m and TBD m AGL. | Armed on the ascent: fires under the balloon. |

### R2: tether cut

| Rev | Text | Defect found in review |
|---|---|---|
| 1 | The software shall cut the tether to the weather balloon at the ceiling. | Conflicts with code (no cut while the IMU is invalid). No plan if the balloon never reaches the ceiling. No check that the cut worked. |
| 2 | ...drive GPIO14_TETHER high when the vehicle state has an altitude ≥ 500 m AGL + 10 m. Cut no matter what; cut at the landing-zone boundary; IMU free fall or GPS descent confirms. | "500 + 10" unclear. Geofence is new behavior, not in the code. "Knows the cut worked" is a second requirement. |
| 3 | ...true altitude ≥ 500 m AGL, 4 times at a 2 s interval until free fall is detected by the IMU or GPS; also cut if outside a set radius from the launch site. | One bound only: passes at 900 m. Geofence before arming conflicts with R4. |
| 4 | ...drive GPIO14_TETHER high for 2 s once armed and when the vehicle has a true altitude between 490 m and 510 m AGL, 4 times at a 4 s interval, until a large downward acceleration is detected by the IMU or GPS. Also cut once armed if outside a set radius from the launch site. | Free fall reads near 0 on the accelerometer, not large. GPS gives descent rate, not acceleration. Three triggers in one sentence: split. |
| 5 | Split into R2a (altitude cut), R2b (retry), R2c (release detection, shared with R1), R2d (geofence). | See open comments. |

Decision: the balloon is free, not tethered to the ground. A node that is never cut is lost, so the cut happens even with a dead IMU. V2 is tested as it is, expected to fail, then fixed and re-run.

### R3: reboot

| Rev | Text | Defect found in review |
|---|---|---|
| 1 | The software shall survive a mid-flight reboot. | "Survive" is not testable. Reboot type not stated. |
| 2 | ...enter the appropriate mode after a mid-flight reboot within 500 ms. | "Appropriate" is not testable. 500 ms has no source. Brief power loss clears RTC memory. |
| 3 | Current text above. Chute-on-reboot moved to R5. | See open comments. |

### R5: reset during the fall

| Rev | Text | Defect found in review |
|---|---|---|
| 1 | (part of R3) Do not fire the chute at once after a reset in the fall. | Moved to its own requirement. |
| 2 | After a reset in GUIDED mode, the software shall resume GUIDED and meet R1. If it has no valid altitude within TBD s after the reset, it shall drive GPIO13_PARA high. | Sensors take at least 1.5 s after a reset (75 m at 50 m/s). A reset at 150 m would be at 75 m, below the chute altitude, before it can see again. The right action depends on the altitude at the reset, which V2 does not save. |
| 3 | Current text above: fire at once if the last saved altitude is ≤ 175 m, otherwise resume GUIDED. | See open comments. |

### R4: no firing before arming

| Rev | Text | Defect found in review |
|---|---|---|
| 1 | ...never driven high while on the ground. Ranked last. | Software cannot know "on the ground". Hazard to people ranks first in aerospace. Boot pulse is outside software control. |
| 2 | Current text above. | See open comments. |

## Candidate requirements

Ideas raised after baseline 1. Not tested in this campaign until promoted.

| Idea | Raised by |
|---|---|
| Start a backup chute timer at the first cut **command**, not at release detection, so a missed detection still fires the chute. Trade-off: a failed cut fires the chute under the balloon. | R2c hazard review, 2026-10-27 |
| Chute opening shock: at ~50 m/s, chute drag ≈ 1500 Pa × 0.8 m² ≈ 1200 N ≈ 55 g at 2.2 kg (lower in practice: 0.5 s opening). BNO055 accel range in fusion mode believed ±4 g (check datasheet): log will clip. SIL can report the peak for the recovery and mechanical teams. | Harness walkthrough, 2026-10-27 |

## Hazards

Each hazard is a way a requirement can fail. A detector fails two ways: false alarm (declares an event that did not happen) and missed detection.

| Req | Hazard | Cause | Consequence | Mitigation in V2 | SIL test |
|---|---|---|---|---|---|
| R2c | False alarm on the balloon | IMU read error returns 0.0 (seen in TC-20261013-1707) | Retries stop (R2b), node never cut, lost | All-zero read marked invalid (`accOk`, IMU-11 fix) | Inject all-zero reads on the balloon; pass if no release |
| R2c | False alarm on the balloon | Jolt or swing on the balloon; GPS velocity spike | Same | Duration filter (`FREEFALL_MS`) | TBD |
| R2c | Missed detection | Tumbling: IMU off the center of mass reads centripetal ω²r (> 6 m/s² above ~1.2 rev/s at r = 0.1 m); tumble drag also ends the low reading sooner | Chute never fires (R1 needs release) | GPS descent path, independent of rotation | V2 with fin 2 reversed (V1 `servo_flip`) |
| R2c | Missed detection | IMU dead **and** GPS velocity lost or inaccurate (> 1 m/s, `GPS_MAX_SACC`) just after the cut | Chute never fires. **Common cause: all three chute layers start at release detection, so none starts** | **None** | IMU failed at boot + GPS velocity invalid after the cut |
| R2c | Missed detection | Duration filter longer than the ~2 s free-fall signal | Same | Durations TBD in R2c | Sweep the duration in the SIL |

## Harness requirements

What the SIL must do to give a true result.

| ID | Requirement | Why |
|---|---|---|
| H1 | The mock IMU shall add realistic noise to every reading. | An ideal mock reads exactly (0, 0, 0) in free fall and repeats values at rest. V2 rejects both as sensor failure (`accOk`, `FROZEN_N`), so the test would fail for a reason that cannot happen in flight. |
| H2 | The mock GPS shall add realistic noise, the 10 Hz update steps, and a delay to position and velocity. The harness shall log the true altitude next to the software's estimate. | An ideal GPS makes the altitude error zero, so R1/R2a would pass without testing the error budget or the 0.3 s lag compensation (`GPS_LAG_S`). The V1 SIL GPS was ideal. |
| H3 | Before any campaign run, the harness shall pass known-answer checks: drag-free fall from 500 m in 10.1 s (`sqrt(2h/g)`); terminal speed under the chute = `sqrt(2mg / (rho*CdA))` (6.6 m/s at 2.2 kg, CdA 0.8); a chute pin forced HIGH at a known time is logged at that time. | A failure is only a flight-code bug if the simulator is right. Checks the plant and the harness against hand calculations first. |
| H4 | The mock IMU shall return the accelerometer reading (`VECTOR_ACCELEROMETER`): the specific force, about 1 g on the ground and under the balloon, about 0 in free fall. | The V1 mock has no accelerometer branch: it returns (0, 0, 0) and reports success. V2 rejects all-zero reads (`accOk`), so `st.valid` is false all flight and V2 never cuts the tether. A false failure caused by the harness. |
| H5 | The plant shall model the ground phase, the balloon ascent, and the hang under the balloon. Release shall happen when the tether pin has been HIGH for the burn time, not on a harness timer. | The V1 plant does not move before release (`if (!released) return;`) and the harness releases on a timer. V2 must build a ground reference, arm at 20 m on the ascent (R4) and command the cut itself (R2a). |
| H6 | The mock GPS shall send real UBX bytes on `Serial1` (NAV-PVT at 10 Hz, ACK and MON-VER replies at boot), built from the u-blox interface description, not from V2's parser. Golden-data check: real NAV-PVT bytes recorded from our module, fed to the parser, every field matches. | V2's UBX parser is part of the unit under test, so the mock cannot skip it (V1's TinyGPS mock did). A mock copied from the parser shares its mistakes: a wrong byte offset in both would cancel out and every test would pass. |
| H7 | The mock `esp_timer` shall call each timer's function when its deadline passes, checked in every 1 ms step of `advance_us()`. | Chute layer 2 (backup timer) and the cutter turn-off run on `esp_timer`. Without it, the backup never fires and the cutters never turn off. |
| H8 | The mock watchdog shall reset the flight code when `esp_task_wdt_reset()` has not been called for 1 s. Fault injection: a mock that hangs (calls `advance_us()` for the hang time before it returns), e.g. a stuck I2C read. | Chute layer 3. A frozen program can only be simulated by a mock that moves time without returning. |
| H9 | A reset shall restart the flight code with fresh globals: the harness saves the plant state, the simulated time and the `Persist` bytes, restarts the program, restores them, and calls `setup()`. `millis()` restarts at 0; `esp_reset_reason()` reports the cause. A power loss does not restore `Persist`. | Resetting globals one by one by hand would miss some, a harness bug. A real restart matches the chip. Needed for R3, R5, R5b. |
| H10 | The mock flash (`LittleFS`, `Preferences`) shall write to a folder on the laptop. | Lets the test check that the flight log is saved at chute time. |

## What the SIL cannot verify

| Blind spot | Why | Verify with |
|---|---|---|
| Computation time (5 ms `controlUpdate()` budget) | Simulated time moves only in `advance_us()` (`sil::t_us += chunk`). Code inside `loop()` takes zero simulated time, so `micros() - t0` is always 0 and the overrun warning can never fire. A laptop CPU is also not an ESP32 | Board test: time `controlUpdate()` with `micros()` on the ESP32 |
| Race conditions | `esp_timer` callbacks run in their own task and can interrupt `loop()` mid-line on the chip (hence the atomic `chuteFired`). In the SIL they run only between steps | Code review; board test |

## Run log

| Run | Date | Harness state | Result | Findings |
|---|---|---|---|---|
| 1 `first_run` | 2026-10-27 | V2 compiles; all mocks stubs (no GPS bytes, accelerometer reads 0, timers never fire). V1-style release at end of `setup()`, 500 m | As predicted: stayed in STANDBY, chute never fired, impact 49.7 m/s. Red run, harness not yet valid for requirements | Boot took 17 s: with no GPS reply, `setup()` waits on 12 config commands × up to 3 tries (300–1000 ms each). `setup()` blocks, and the watchdog is only started at its end. Affects R3 (500 ms) and R5 (175 m assumes 1.5 s start-up) |
| 2 `run2_gps_boot` | 2026-10-27 | + GPS mock (UBX bytes, measured noise and ACK delay) | Boot 2.7 s (was 17 s), GPS config 12/12 ACKed, MON-VER decoded by V2's parser | 248 bytes dropped, all before `gpsSerial.begin()` (port not open yet): realistic, harmless |
| 3 `run3_ground` + Monte Carlo | 2026-10-27 | Vehicle on the ground 4 min; 600 runs (200 seeds × 3 wander times) | Ground reference 0.02 m from truth in run 3. Monte Carlo: σ 0.57–0.71 m, 95% within ~1.4 m, worst 2.2 m | Ground reference error is missing from GPS-10's chute altitude budget (6.6 m of ±10 m → ~8 m). Error wander time is a guess: measure with a 10–20 min static GPS log |
| 4 `run4_flight` | 2026-10-27 | + accelerometer with noise and BNO055 output steps (H4, H1), ascent and burn-through release (H5), timers (H7), mass 2.2 kg. Watchdog, reset and flash still stubs | Full flight: armed 21 m, cut at 500.5 m true (R2a pass), release detected 0.33 s after burn-through, chute pin HIGH at **176 m** (R1 **fail**), held 0.8 s (`T_CHUTE_MS`) where R1 says 4 s (R1 **fail**; the run 4 check looked at when, not how long; found later the same day), landing 6.6 m/s (H3 hand calc 6.59 m/s: pass). No pin HIGH before arming (R4 pass). IMU valid 100% on the ascent | **The backup timer (layer 2) fires first in every nominal 500 m flight**: it assumes a drag-free fall (9.8 s from 503 m to 30 m); with drag the vehicle is still at ~176 m then. Layer 1 (100 m) never acts. Chute opening peak 13 g, above the BNO055's believed ±4 g range (not modelled). GPS altitude ~10 m above truth at the chute (fix delay + 10 Hz steps at ~45 m/s): lag sweep next. "LANDED" starts 0.8 s after the chute, at ~156 m: by design, misleading name. Controller (out of scope): max true roll 83° with noise and the new mass |
