# DRAGON flight software: decisions, bugs and test status

Last updated 2026-10-29. Covers every branch of `dragon_fsw` and the stashed master work.

Status words used below:
- **Decided, not in code**: agreed, not yet written.
- **Done**: in the code and checked on hardware.
- **In code, untested**: written and compiles, never run past standby.
- **Open**: known problem, not fixed.
- **Superseded**: replaced by a later design. Kept for history.

---

## 1. Where the work lives

| Location | What's there | State |
|---|---|---|
| `master` (GitHub), via branch `merge-into-master` | **Everything in one place** (2026-10-25): iccode's flight sketch (ic-make's `a6e7d99` + `cde6715`), master's build files and bench sketch, the test campaign, `CLAUDE.md`, these notes, and HrishikeshaRout-dev's sim at `.vscode/The_Code.py` | Live once the PR is merged. New work branches off `master` |
| `iccode` @ `cde6715` (GitHub) | The flight sketch before the merge | Frozen. Delete only once ic-make agrees |
| `stash@{0}` (local only) | Master work from 2026-10-13/15. Everything kept from it is now in `merge-into-master`; dropped on purpose: the old sketch's `gps_cfg.h` hook, one README line, diagram tweaks, `Code.py` (older copy of the sim) | Drop after the PR is merged and checked |
| Campaign `raw.log` files (local only) | Raw serial captures of both runs | Gitignored: they hold the test location. Only copy is on the user's laptop |
| `iccode-ours-2026-10-15` (local) | First attempt at the mission changes, built on the old `e2037e0` sketch | Superseded |
| `sil` | Software-in-the-loop harness (`sil/plant.cpp`, mocks, `plot.py`) for the old master sketch | Not updated for iccode |
| `bench_test` | `sil` plus a bench serial console for servos, IMU, GPS, pyros | Not updated for iccode |
| Demo steer sketch (USAGE.md "Demo sketch", env `demo`) | Found running on the avionics board 2026-10-29. USAGE.md is from jkd2274; the sketch source and the `demo` env were never pushed | Overwritten by an IMU dump. Flash image (0x0–0x150000, with its NVS) saved by the user; restore with `esptool write_flash 0x0 <file>` |

---

## 2. Design decisions

### 2.1 Mission and hardware

| Decision | Why | Status |
|---|---|---|
| The paper (`DRAGON_High_Altitude_Balloon_Payload_Drop.pdf`) is the authority unless the team overrides it | One source of truth for altitudes, rates and limits | Standing rule |
| **No barometer.** Altitude from GPS only | Team decision | Standing. Puts the whole ±10 m chute tolerance on GPS (see §6) |
| **Two nichrome cutdowns, no black powder.** Tether on GPIO14, parachute on GPIO13, each switched by an IRLZ44N (220 Ω gate, 10 kΩ pulldown) | Team decision. Simpler and safer than pyrotechnics | Standing. Burn times not measured |
| **Tether stays on GPIO14** (2026-10-15) | User's choice for now. GPIO27 was discussed as quieter at boot and not adopted | Open risk, see bug B11 |
| **Power: 2× 18650 (2S) for avionics and servos, 4× AA in series (6 V) for the cutdowns only** | AA in parallel (1.5 V) can't drive nichrome. A 2S2P pack was rejected as ~90 g of unneeded mass for a short drop | Selected. Not tested under load |
| Flight power enters through VIN, not USB-C | Avoids USB protection circuitry, fewer failure points under shock | Standing |
| Single star ground near the battery negatives; servo ground on its own wire | Servo stall current through a shared thin trace browns out the ESP32 | Standing |
| **Servos: FeeTech 35 kg "core motor"**, most likely **FT5330M** (2026-10-15) | Team selection | Part number not confirmed. Retailer specs: 35.5 kg·cm (3.48 N·m) stall at 7.4 V, 3.9 A stall, 500–2500 µs over 180° |
| **LoRa dropped** (2026-10-13) | Team decision. Frees GPIO18/19 | Done |
| GPS at 38400 baud, UART1: GPS TX (orange) → GPIO32, GPS RX (yellow) → GPIO33 | Found by test (see §3) | Done |
| BNO055 at I2C 0x29, 100 kHz, SDA 21 / SCL 22 | This GY-BNO055 clone needs solder jumpers for I2C and answers at 0x29, not the default 0x28 | Done |
| **Free balloon**, node hung on a tether line cut at 500 m AGL (2026-10-29) | Team. The balloon is not tied to the ground, so GPS velocity under it ≈ wind | Standing. CLAUDE.md said "tethered balloon" (correction C4) |
| **BNO055 +Z points out the nose**; avionics board faces the parachute (2026-10-29) | Tilt test, see `docs/node_parameters.md` | Measured. Sensor X/Y vs the fins **unknown** |
| FRAM for state that survives power-off | Would close R3 and the radio-restart gap (§2.10) | Deferred 2026-10-29 |

### 2.2 Software architecture

| Decision | Why | Status |
|---|---|---|
| Split into a **hardware layer** (`dragon_flight.ino`) and a **control layer** (`control.cpp`) joined only by `control.h` | Software started out of scope for the electronics owner; the controls lead owns the controller | Standing |
| State crosses the interface in **radians**, fin commands come back in **degrees** | Conversion happens in one known place | Standing |
| Controller must return within 5 ms and never touch hardware | Keeps the 50 Hz loop predictable | Standing. The hardware layer times the call and warns |
| Hardware layer clamps everything the controller returns, NaN included | A controller bug can't drive a fin past ±45° | Standing |
| **Mixer lives in the hardware layer** | It encodes fin arrangement and wiring, not vehicle physics | Standing |
| Clamp before **and** after the mixer | Roll stacks on pitch or yaw, so one fin can be asked for 90° | Standing. Quietly costs some authority. The sim doesn't model it |
| `writeMicroseconds()`, not `write()` | Avoids the library's generic degree mapping | Standing |
| `centerFins()` writes trim pulse widths directly, bypassing the mixer | Safe state works even if the mixer is wrong | Standing |
| `readState()` sets `valid = false` first, true only after every check passes | Any early return leaves the state invalid | Standing |
| IMU failure at boot does **not** halt | An earlier draft's `while(1)` would have lost the vehicle. The chute path stays live | Standing |
| Timing with unsigned `now - t_start` | Correct across the `millis()` rollover | Standing |
| Named constants, `f` suffix on floats, terse comments | ESP32 does single precision in hardware; doubles are emulated | Standing |
| **Simple code comments; explanations live in the README** (2026-10-15) | User preference. A comment should never confuse | Standing. The flight sequence is documented in `README.md` |

### 2.3 Controller (placeholder)

| Decision | Why | Status |
|---|---|---|
| LQR, `u = −Kx`, 3×6 gain from `calc_k.py` using the paper's eqs. (2)–(12) | Paper's approach | Placeholder gains from guessed inertias and moment arms |
| `R = diag(400, 2, 2)` | Izz is ~30× smaller than Ixx. With uniform R the roll pole sat at −1675 rad/s, which no servo can follow. This brings it to −119 rad/s | Placeholder |
| q̄ gain scheduling stubbed (`delta = −(qbar_trim / qbar)·K·x`) | q̄ varies ~3× during the guided window | **Off**: `st.qbar` is still 0 |

### 2.3a Python simulation (`.vscode/The_Code.py`, HrishikeshaRout-dev)

A standalone study, not connected to the flight code or `calc_k.py`.

| Decision | Why | Status |
|---|---|---|
| Nonlinear 6-DOF plant with **quaternion** attitude, RK4 integration, crosswind | Quaternions have no gimbal lock. This is where the idea for §2.7's fix comes from | Framework sound |
| Controller: LQR re-linearized every update with a short finite horizon, then a ±45° clamp and a 40°/s fin rate limit | Comments call it "LTV-MPC", but there is no optimizer or constraint solver | Study only |
| State `[α, β, p, q, r]` | Different from `control.cpp`'s `[φ, θ, ψ, p, q, r]` | Results don't transfer directly |
| Guidance: bank toward the origin, at most 3.5° | Gentle bank-to-turn steering | Study only. Not used: banking doesn't steer a nose-down symmetric body, and its Euler heading wraps nose-down (§2.10) |
| GitHub version: plant at 20 µs (50 kHz), controller at 100 Hz with zero-order hold. The local `Code.py` copy steps both at 0.05 s | Timing update; physics unchanged between the two copies | Flight loop is 50 Hz; nothing on the vehicle samples at 50 kHz |

### 2.4 GPS

| Decision | Why | Status |
|---|---|---|
| **UBX NAV-PVT with a custom parser instead of NMEA/TinyGPS++** (ic-make, `8581b23`) | NAV-PVT gives Doppler vertical velocity (`velD`) and the receiver's own accuracy estimates. NMEA has neither | Done |
| GPS + Galileo + GLONASS + SBAS + QZSS; falls back without Galileo if NAKed | More satellites, better vertical accuracy | Done. All 12 config messages ACKed on our M10 |
| **10 Hz** (`cde6715`, was 5 Hz) | The paper asks for 10 Hz. At ~49 m/s, 5 Hz means 9.8 m of fall between fixes: the whole ±10 m chute budget. 10 Hz halves it | Done: 10.00 Hz measured with this config |
| GNSS reconfiguration only on a power-on reset | It restarts the satellite search. A brownout mid-fall must not throw away the fix | In code |
| Config saved to the module's flash at every power-on | So a GPS brownout mid-flight comes back configured | In code. This is what reconfigured the module unexpectedly (bug B6) |
| Dynamic model: pedestrian (3) in standby, airborne <4g (8) otherwise | Tighter filter while measuring ground; fast vertical motion in flight | In code |
| Fix quality gates: ≥ 6 sats, vertical accuracy ≤ 5 m, speed accuracy ≤ 1 m/s for velD | One bad fix must not fire a pyro | In code |
| **Ground reference:** 2 min unbroken good fix, then a 60 s average of still fixes (vAcc ≤ 3 m, \|vz\| < 0.5 m/s), then follows slow drift within 4 m | A careful pad altitude makes every AGL number right | In code. Check progress with `g` |
| **`SITE_ALT_MSL` check** (`cde6715`) | A power-off reset in the air would otherwise learn "ground" at altitude. An average > 50 m from the map elevation is rejected | In code. **`SITE_ALT_MSL` is still NAN (check off)** |

### 2.5 Flight sequence (current: `STANDBY → ARMED → GUIDED → CHUTE → LANDED`)

Full description in `README.md`, "Flight sequence".

| Decision | Why | Status |
|---|---|---|
| **Release is detected, not assumed**: free fall (`|a| < 3 m/s²` for 300 ms), or Doppler descent faster than 8 m/s if the IMU fails (ic-make, `a6e7d99`) | Works the same whether we cut the tether, the line breaks, or a late cut burns through. Replaces fixed timers that fired the chute after impact | In code, untested |
| Arm only above 20 m AGL | Knocking the node off a bench can't count as a release | In code, untested |
| **Cut the tether at 500 m AGL** (3 fixes in a row), 0.5 s pulse, one retry after 1.5 s with no fall (`cde6715`) | Team confirmed the tether is cut at a set altitude by this code. Paper says 500 ± 100 m | In code, untested |
| No tether cut while the IMU is invalid | Don't drop with a blind controller | In code, untested |
| After the retries, stay ARMED and keep watching for a fall | Takes the role of the old HUNG mode: nothing irreversible, but a late release still starts GUIDED | In code, untested |
| **Chute at 100 m AGL** (paper 100 ± 10), `CHUTE_MIN_AGL` 30 m | User's values (was 40 / 25 for a drone test) | In code, untested |
| Chute triggers: drop estimate (release height − integrated velD), GPS altitude, backup timer; 0.3 s look-ahead (`GPS_LAG_S`) for GPS delay | Two independent height estimates plus a timer | In code, untested |
| **Free fall in STANDBY before ground is known → chute** (`cde6715`) | Catches a power blip at the moment of release (e.g. the cutdown jerks a battery connector) | In code, untested. Only works ~3 s into a fall (§6) |

### 2.6 Chute and pyro safety

| Decision | Why | Status |
|---|---|---|
| Pyro pins driven LOW **before anything else** at boot (`cde6715`; was after `Serial.begin()` + 500 ms) | Nothing can stall before the switches are forced off | Done (smoke test) |
| Chute fires **at most once** (atomic flag) | The main loop and the backup timer could both try at the same moment | In code |
| Each nichrome is switched off by its own `esp_timer`, not by `loop()` | Turns off even if the main program freezes | In code |
| **Backup chute timer** = vacuum fall time from release height to 30 m, capped at 20 s | Vacuum is the fastest possible fall, so it can't fire too late. With drag it fires early (from 500 m, ~180 m AGL by our drag model) | In code, untested |
| **Watchdog (1 s) + reboot recovery** (`cde6715`; existed in `e2037e0`, dropped in `a6e7d99`) | Mode, ground, release height and cut count survive a reset or brownout. Reset in GUIDED/CHUTE fires the chute immediately; ARMED keeps watching and cutting | In code, untested. Smoke test shows the watchdog doesn't trip in normal running |
| Recovery decision made before the slow init | A falling vehicle can't wait ~2 s for sensors to start | In code, untested |

### 2.7 IMU

| Decision | Why | Status |
|---|---|---|
| Raw accelerometer (gravity included) for free fall, not linear accel | Reads ~0 in free fall, ~9.8 at rest or on the tether | In code |
| All-zero accel never counts as free fall | A failed I2C read returns zeros | In code |
| **All-zero accel or 4 identical reads in a row → state invalid** (`cde6715`) | An idle or unplugged BNO055 can answer with zeros or repeat values. Seen once in testing (bug B4) | In code, untested on a real dropout |
| `Wire.setTimeOut(10)` | A stuck IMU mustn't hold up the loop | In code |
| No `setExtCrystalUse()` call | Was active in the one run where the IMU went silent. Not proven guilty (20/20 A/B restarts fine), but not needed | In code |
| Euler angles still feed the controller | Not yet changed | **Superseded** 2026-10-29: quaternion replaces them (§2.10, bug B13) |

### 2.8 Logging

| Decision | Why | Status |
|---|---|---|
| One CSV file per boot (`/logNNN.csv`) on LittleFS | Pastes straight into MATLAB; survives power loss once written | In code |
| 1 Hz written straight to flash before release | Ascent and pad data survive a power loss | Bench: file created at boot |
| 50 Hz RAM ring always running; 5 s before release to 30 s after the chute is kept | Full rate where it matters without stalling the loop on flash writes | In code, untested |
| Flight data written to flash **at chute time**, then again 30 s later | Saved before touchdown in case landing cuts power. Replaces a save 30 s after the chute | In code, untested |
| 50 Hz chosen over 25 Hz or lower | 50 Hz loop → fin chatter up to 25 Hz. Logging below ~2× an oscillation aliases it into a fake slow wobble. Writing a record to RAM costs microseconds | Standing |
| **Log columns added: f1–f4 (fin angles after mixer and clamp), flags, chute cause** (`cde6715`) | Commands alone don't show saturation or which fin hit its limit; cause records why the chute fired | In code. Ring now holds 30 s at 50 Hz (was ~34 s) |
| Lat/lon/altitude, sats, vAcc, vz, agl, drop, h_est, acc in every record | Needed for the "measurable guided correction" success criterion | In code |

### 2.9 Tooling

| Decision | Why | Status |
|---|---|---|
| PlatformIO in VS Code instead of Arduino IDE | Command-line builds, multiple envs | Done: envs `bench`, `flight`, `campaign` (2026-10-25 merge) |
| `pio/*.cpp` wrapper files that `#include` the sketches | PlatformIO can't build an `.ino` in a subfolder | Done |
| **`bench` stays the default env** (2026-10-25) | A bare upload can't flash pyro-driving flight code by accident | Standing |
| Test campaign as its own PlatformIO env (`campaign`); `gps_cfg.h` lives in `test/hil/test_campaign/` | Same build system as flight code; only the campaign uses that GPS setup | Done. Campaign still uses NMEA + TinyGPS++; porting to NAV-PVT is a later job |
| PlatformIO's Python environment rebuilt on Python 3.14 (2026-10-15) | The OS upgrade removed Python 3.12 and broke `pio` | Done. Old copy at `~/.platformio/penv.broken-py312` |
| **Custom partition table** `partitions.csv` (2026-10-29): no OTA slot, app 1.5 MB, LittleFS 2.375 MB (was 1.25 / 1.375 MB) | We flash over USB, so the OTA slot was unused. Flight + Bluetooth is ~1.2 MB | In code. The first flash of a repo sketch reformats LittleFS: **dump logs first**. NVS offset unchanged, so the saved target survives |
| **Repo layout** (2026-10-29): flight sketch in `dragon_flight/` (with `control.*`, `guidance.*`, `partitions.csv`, `calc_k.py`); tests under `test/`: `unit/`, `sil/`, `hil/` (bench sketch and sensor campaign); docs, figures and diagrams under `docs/` | 22 top-level entries was hard to navigate. One folder holds everything the flight build needs, which is also what the Arduino IDE expects. `hil/` holds real-hardware tests; strictly these are bench tests, not hardware-in-the-loop (no simulated plant) | Done. All envs, SIL and unit test rebuilt |
| Ground commands over **Bluetooth Classic serial** | USB can't be plugged in while the batteries are | In code, untested on hardware (§2.10) |
| `run.sh` scenarios `cutdown_late` and `imu_fail` | Still use V1-era options: `--release 2` now drops the vehicle 2 s after boot, on the ground | Open (SIL). Same result before and after the 2026-10-29 changes |

### 2.10 Guidance and the `control.h` contract (2026-10-29)

Before this, the flight code had no guidance: the target was stored and logged, nothing steered toward it.

**Architecture**

| Decision | Why | Status |
|---|---|---|
| **Guidance outputs a desired nose direction; the inner loop (controls lead) tracks it** | DRAGON is a nose-down, symmetric body: it steers by tilting a few degrees off the airflow, not by banking. Attitude from the IMU is fast (100 Hz) and needs no wind; α/β would need air velocity, which nothing on the vehicle measures | Decided, not in code |
| `control.h` is the only bridge to the controls lead. They choose their own tools and design | They're rewriting `control.cpp` | Standing |
| **`VehicleState` carries a quaternion `q[4]` (body → NED); Euler fields removed** everywhere: state, log, serial, SIL | Tilt test: nose-down Euler pitch sits at the ±180° wrap and jumped ~355° on a few degrees of wobble (B13). The log gets the quaternion; MATLAB derives angles | Decided, not in code |
| **Body frame: x = nose**. The hardware layer rotates sensor axes to body axes in `readState()` with one constant | Mounting is a hardware fact; a remount changes one constant, not the controller. Same frame as `test/sil/plant.h`. Board must not move after calibration | In code (`Q_BODY_TO_SENSOR`). X/Y part of the constant unverified |
| **Guidance command: `nose_des[3]`, unit vector in NED**; (0, 0, 1) = straight down | Says nothing about roll about the long axis, which a symmetric body doesn't need. No wrap or singularity | Decided, not in code |
| **Guidance in its own pure-function file `guidance.cpp`** (position, velocity, target, wind in → `nose_des` out), same rules as `controlUpdate()` | Unit-testable on its own; the controls lead can build against it | In code. One-off SIL run (scratch harness, not committed) with guide forced on: nose tilted +1.65° east toward a target 150 m east, 0.0° north; centered: 0.0°. Signs correct end to end. Vehicle didn't move: B32 |
| `test/guidance_test.cpp`: 19 checks (directions, clamp, deadband, predicted landing point, vel_d floor, parachute wind offset, below chute, NaN, lat/lon) | A sign error here would carry into the controller built on it | All pass. A planted east-sign error fails 6 of them |

**Guidance law**

| Decision | Why | Status |
|---|---|---|
| **Steer on the predicted landing point**, not the current position error: predict the chute-opening point at constant velocity, tilt = atan(miss / height to go), 5 m deadband, descent rate floored at 10 m/s | Accounts for drift already happening and the time left; doesn't overshoot. A weathervaning body falls along its nose, so tilt θ moves the landing point h·tanθ; descent rate cancels out of the tilt | In code, unit-tested. Gated by `velGood` too |
| **Wind = mean horizontal GPS velocity over the last 20 s in ARMED** (200 fixes, before the first cut), frozen at release, valid with ≥ 100 fixes, in every log record (`wind_n, wind_e`), used as feedforward | Free balloon drifts with the wind. Caveats: swing (averaged out), balloon lag, shear between 500 m and the ground | In code, untested. The SIL balloon climbs straight up with no drift, so it can't check this yet. Log record now 66 B: 27 s at 50 Hz in the SIL, enough for 5 s pre + 20 s fall |
| Outer loop closes on GPS position | Absorbs whatever the wind estimate gets wrong | Decided, not in code |
| `GUIDE_TILT_MAX` = 5° to start | Small enough that a wrong heading or sign can't tumble the vehicle. Raise only after SIL shows the inner loop holds it | In code |
| **Parachute wind offset** (was "canopy offset"): aim the chute-opening point upwind by wind × time under canopy (`CANOPY_VZ` 6 m/s, a guess between the 5.1 and 7.3 m/s estimates) | ~14–17 s under canopy from 100 m; at 5 m/s wind that's ~70–80 m of drift | In code, unit-tested. **`drift on`/`drift off`, off at every power-on** |
| Log records `nose_n, nose_e` (guidance command) | Scoring the correction after a flight | In code. Record now 70 B: 25 s at 50 Hz in the SIL (exactly 5 s pre + 20 s cap); ~28 s on the board with 96 KB, still to check with Bluetooth |
| North from the BNO055 magnetometer, calibrated on the assembled node, offsets saved and loaded at boot | The only heading source. Live calibration status drops back to 0 when still (tilt test), so gate on loaded offsets, not live status | Decided, not in code. Servo bench test pending (§6) |

**Modes, settings and launch checks**

| Decision | Why | Status |
|---|---|---|
| **Fin mode `centered / stabilize / guide`, default `centered`** (`f` command). Mode in effect in every log record (flags 64/128); each change as a `# fin_mode` line | Drop 1 flies centered (open decision 8). `stabilize` tests the inner loop without guidance. The log header is written at boot, before any command, so changes are logged as they happen. Target changes too (`# target`) | In code. SIL: 0 fin command through GUIDED when centered |
| `guide` needs IMU valid, mag offsets loaded, **target marked**, GPS 3D fix. Otherwise it runs as `stabilize`; `f` prints what's missing | Default target 0, 0 is off West Africa | In code, untested. Mag offsets always "not loaded" until that's written, so `guide` can't run yet |
| **Chute height settable on the ground**: `chute <m>`, 60–300 m AGL, at least 100 m below the ceiling (`ceiling` refuses the reverse too). RAM, back to 100 m at power-on, kept in `Persist` across a reset like the ceiling. Drop-estimate and GPS chute triggers, guidance `h_chute` and the corridor's no-cut floor (chute + 50 m, `CORR_CHUTE_GAP`) all follow it; the backup timer still aims at 30 m (2026-11-19) | Team wants the parachute page to offer it. Same rules as the ceiling so a reset in flight can't move it | In code. Flight and SIL build. Not flashed |
| **`ground set`**: ground reference = running mean of the last ~100 still, good fixes, on request in STANDBY (needs ≥ 50). The automatic 2 min settle + 1 min average still runs if nobody presses it (2026-11-19) | Simple UI: crew presses Set on a live number. Same `still` test as the automatic average | In code. Not flashed |
| **Command lines up to 63 characters; longer lines refused with `ERR`** (was: silently cut at 31) (2026-11-19) | `c launch -33.1234567 -117.1234567` is 33 characters and was cut short without a word, so the board could store the wrong point | In code. Not flashed |
| **Launch profiles** (`profiles/*.txt`): plain board commands, one per line, sent by `bt_term.py --file` or prefilled by the web UI's Simple mode. Not a compiled `.h` (2026-11-19) | The launch point changes on the day and the crew doesn't build firmware; a `.h` would need a reflash on site. The cost: ceiling, chute, fins and drift are RAM, so a power cycle drops them. Covered by the UI comparing the board against the profile / today's settings in review and launch check, and a restart banner that re-sends them | In code. Tested against a mock board (playwright walk: all steps to GO; simulated reboot gives NO-GO with each lost setting, re-send brings GO). Not run with the real board |
| **Web UI Simple mode** (`/`, `webui/simple.html`): one page per launch-day step; Advanced (`/advanced`) is the old dashboard plus chute, ground set, zero. Map: to-scale diagram, optional USGS satellite tiles (`webui/fetch_tiles.py`, public domain, zoom 13–16, ~3 MB per site) (2026-11-19) | Teammates new to the code run the launch | As above |
| **IMU zero** (`zero set`, 2026-11-19): node held still nose down on a vertical reference; the leftover tilt becomes a fixed trim rotation after `Q_BODY_TO_SENSOR` (shortest rotation, so tilt only, not roll about the nose; rates rotated the same way). Max 15°, saved in its own NVS namespace (`imuzero`), logged as `# imu_zero` and shown in `go` | Bench: the dashboard read ~6–9° tilt with the node nose down; the board is physically tilted in its mount (tilt test 10-29 already saw 3°). The trim also absorbs any accel bias left at calibration time, so calibrate first | In code. Laptop check of the math: 6.7° mount error reads 0.03° after zeroing, a true 20° tilt reads 20.00°. Flight and SIL build (SIL has no saved trim). Not flashed |
| **Landing target stays saved in NVS** (`t here`, new `t <lat> <lon>`); `go` prints its distance and bearing from the current fix, and with `guide` a target over 2 km away (`GO_TARGET_MAX_M`) is NO-GO | A reboot on the pad must not lose the target, but a saved target can be left over from another site. The distance makes that visible at the launch check | Bench, over Bluetooth: bad input rejected (missing lon, text, lat 95, 0 0); typed target survived a reboot; 15.7 km target NO-GO in guide, CHECK line in centered |
| **Flight ceiling (cut altitude) settable on the ground**: `ceiling <m>`, 200–1609 m AGL, RAM only (500 m at every power-on), kept in `Persist` across a reset, shown in `go` with a warning above 600 m, logged as `# ceiling` | Team wants to fly lower or higher than 500 m without reflashing. 1609 m = 1 mile, the highest planned. A reset on the way up must not move the cut | In code. SIL (scratch harness, ceiling 300 m): cut at 301.7 m, chute at 105.6 m. Not yet flashed |
| **Web dashboard** (`webui/`, branch `webui`): laptop bridge holds the Bluetooth link, serves a page on localhost | Browsers can't use Bluetooth Classic, so a bridge is needed; no firmware cost | Bench: live data, commands, log list/view/download work |
| **Corridor** (branch `corridor`, 2026-11-15): discs around launch (300 m) and target (500 m) joined by tangent lines; 3 fixes in a row outside it in ARMED cut the tether early, then the node guides to the target. `c` commands and the web UI set it; saved in its own NVS namespace (`corridor`) so `t clear` keeps it; logged as `# corridor` and `# cut,ceiling|corridor` | A free balloon drifting away from the field must not carry the node out of reach. Shape ignores altitude by team decision, but no corridor cut below 150 m AGL (`CORR_MIN_AGL`, 2026-11-18): a cut near the ground fired the chute at once, under `CHUTE_MIN_AGL` below 30 m. Radii are placeholders | In code, untested. Unit tests pass (`inCorridor`). Flight and SIL build; the SIL storage stub keeps it off, so not exercised there |
| **Backup chute timer models drag** (branch `corridor`, 2026-11-15): fall time with quadratic drag at `VT_BACKUP` = 60 m/s instead of a vacuum fall | The vacuum timer fired the chute early (SIL R1: 187 m from 500 m; ~295 m from a 700 m ceiling). 60 m/s sits above both terminal-speed numbers (35 paper, ~49 B23), so the timer still can't be late | In code. Unit tests pass (`fallTimeDrag`). SIL nominal: timer 12.0 s (was 9.8), chute now by GPS altitude at 116 m, not the timer at 187 m. Real terminal speed unmeasured |
| Settings in **RAM only**, safe defaults at every power-on | Saved settings would leak from one test into the next (like B6) | Decided, not in code |
| **`go` command** prints GO or NO-GO with reasons (standby, IMU, GPS, ground reference, log; plus mag cal and target for `guide`), logged as `# go`. Launch checklist: operator reads it aloud, launch holds unless GO | The code can't stop a launch; people can. No LED, to avoid board changes | In code, untested on hardware. Steps in USAGE.md |
| **Bluetooth off for good on entering ARMED**; `setup()` starts it only if the mode after reset recovery is BOOT or STANDBY | Removes loop jitter, current spikes and GPS desense in flight; out of range anyway. A full power loss clears `Persist`, so Bluetooth would restart then (needs FRAM) | In code. SIL: on in standby, off at arming. Bench: on in standby. Turn-off at ARMED and the reset path not seen on hardware |
| All console output through `con` (USB + Bluetooth when a client is connected) | Same commands either way. Bluetooth `write()` blocks up to 1 s when its 32-packet queue is full, so `con` sends whole strings and the log dump sends 256-byte chunks, never single bytes | Bench: works, 30 KB dump in 2.7 s without a reset |
| IMU calibration saved in its own NVS namespace (`bnocal`), loaded at boot; `m`, `m save`, `m clear` | `t clear` wipes the `dragon` namespace. The library only hands over offsets when sys, gyro, accel and mag all read 3 | In code, untested on hardware |
| Flight + Bluetooth = 1.20 MB, 76% of the 1.5 MB app slot | Would have been 92% of the old 1.25 MB slot | Built. Heap with Bluetooth and the 96 KB log ring not yet checked on the board |

**Build order** (branch `merge-into-master`): notes → `control.h` + placeholder `control.cpp` + SIL compile fix → `readState()` rotation and quaternion log → fin mode → Bluetooth, mag offsets, `go` → wind estimate → `guidance.cpp` + unit test. All written 2026-10-29. SIL tests and the SIL mount default (+Z nose) wait.

**For the SIL, when it's picked up:** a way to set fin mode, target and calibration from the command line (guide can't run in the SIL as committed); balloon drift with the wind during ascent (the wind estimate reads 0 today); side force in the plant (B32); a reset-in-flight scenario (Bluetooth must stay off); the V1-era `run.sh` options.

---

## 3. Test decisions

| Decision | Why |
|---|---|
| **Requirements-style campaign** (2026-10-13): each requirement has an ID, source, method (Test / Analysis / Inspection), pass criterion and measured value | Traceable, repeatable, shareable as a PDF |
| Thresholds the paper doesn't give are labelled **"Derived, pending team approval"** | Makes vague needs testable without pretending the paper set them |
| Cutdown pins held LOW and servo pins left alone in every test sketch | Cutdowns and servos were disabled for bench work |
| **Listen-only GPS probes** where possible | Diagnose without changing the module |
| GPS config experiments sent to **RAM only**, never saved | A power cycle restores the team's saved config |
| Full flight sketch not flashed until it had altitude-based logic | The old timer sketch would have energized GPIO13 23 s after boot |
| Raw data kept with every report; absolute coordinates withheld from the PDF | Re-scorable later; the GPS position is a home location |
| A failed run is kept, not deleted (`TC-20261013-1707`) | It's evidence of an intermittent fault |
| Recommended test ladder: SIL → bench with LEDs instead of nichrome → component tests (burn time, servos, power) → low drops (30–100 m) → full flight | Each step catches problems at the cheapest point |
| Recommended first flight with fins centered (controller off) | Validates release, chute and logging without depending on placeholder gains; gives the unguided baseline the success criterion compares against |

### Test results on record

| Test | Date | Result |
|---|---|---|
| First IMU check | 10-13 | Chip ID 0xA0, self test 0x0F, fusion running, data plausible |
| GPS wiring / baud scan | 10-13 | Data only on GPIO32, only at 38400 baud. Orange = TX |
| System check | 10-13 | 23 pass, 3 warn (GPS at 1 Hz, LoRa silent ×2), 0 fail |
| GPS config to 10 Hz (VALSET) | 10-13 | ACK in RAM, BBR and flash; readback matched; 10.0 Hz |
| Campaign `TC-20261013-1707` | 10-13 | **All 3000 IMU samples zero** (bug B4). Kept as evidence |
| Campaign `TC-20261013-1715` | 10-13 | 31 requirements: **20 pass, 2 fail (IMU-11, MIS-01), 3 partial (SYS-03, GPS-03, GPS-10), 6 not tested.** IMU: 3000/3000 valid at 50 Hz, read max 8.2 ms, gyro σ ≤ 0.006 rad/s, \|a\| 9.79. GPS: 10.00 Hz, 0 missed epochs, 38% link load, static altitude σ 0.84 m |
| Crystal A/B | 10-13 | 20/20 sensor restarts reached fusion, with and without `setExtCrystalUse()` |
| IMU probe | 10-15 | 2000 ID reads, 0 wrong, 0 I2C errors; 1500 samples, 0 zero; 30/30 fusion checks |
| GPS probe | 10-15 | Module found reconfigured (bug B6). 3D fix, 0 bad checksums |
| Legacy-message test | 10-15 | M10 ACKs M8-style CFG-MSG and CFG-RATE (correction C1) |
| 10 Hz with ic-make's GNSS config | 10-15 | 10.00 Hz steady, 12 sats |
| Smoke test of `cde6715` | 10-15 | One clean boot, 12/12 GPS config ACKed, standby, 45 s with no resets |
| Bluetooth bench check, flight sketch (2026-10-29 build) | 10-29 | Boots to standby, `bluetooth on as DRAGON`. Laptop RFCOMM connect in 1.3 s, no pairing. `l`, `f`, `m`, `go`, `f guide` all answered over Bluetooth; 5 Hz stream intact; `d 3` dumped 30 KB in 2.7 s with no watchdog reset. `go` NO-GO reasons correct. Reconnecting straight after a disconnect fails for a few seconds ("device busy"). LittleFS reformatted to 2,490,368 B. **Log RAM buffer 1228 records = 25 s** (heap-limited), exactly 5 s pre + 20 s cap. Not yet: GPS and loop timing with Bluetooth on vs off |
| IMU tilt test, node nose-down (read-only dump sketch) | 10-29 | Accel (0.46, −0.23, −9.87): +Z out the nose, 3° off vertical. Quaternion tilt matched accel tilt within ~1° at every rest point (3.0/3.1°, 34.4/34.4°, 36.7/36.3°). Euler pitch wrapped ±180° during a spin (B13). Mag calibration 0 nearly throughout. 3 all-zero samples in the first 0.3 s after boot. Both tips were in one plane, so only one tilt axis was exercised |

The campaign's two fails are addressed in the current code, but not re-tested: MIS-01 by the altitude/drop triggers, IMU-11 by the zero/frozen check.

---

## 4. Bugs and problems found

| # | Problem | How it was found | Status |
|---|---|---|---|
| B1 | **GPS is a u-blox M10, not the NEO-M8N it's sold as** | UBX-MON-VER poll in the system check reported hw `000A0000`, fw `ROM SPG 5.10` | Noted. Works with both message styles |
| B2 | GPS output garbled at first | Listen-only scan of both pins at 9600/38400/115200: clean only at 38400. Earlier tools were reading at the wrong baud | Resolved |
| B3 | GPS at factory 1 Hz; all NMEA at 10 Hz would need ~2× the 38400 link | System check measured 0.9 Hz and ~740 B per epoch | Resolved: NAV-PVT only, 10 Hz, ~26% load |
| B4 | **IMU returned all zeros for a whole 60 s run** (status idle) | Campaign run `TC-20261013-1707` | **Open, root cause unknown.** Not reproduced in 20 restarts or later probes. Suspect intermittent wiring or power. Wiggle test suggested, not done |
| B5 | **Flight code accepted an idle IMU's zeros as valid, level attitude** (IMU-11) | Inspection of `readState()` after B4 | Fixed in `cde6715` (also lost and regained between iccode versions). Untested on a real dropout |
| B6 | **GPS module reconfigured with no change from us**: 5 Hz, airborne <4g, NMEA off, NAV-PVT on, saved to flash | Read-only probe 10-15 found settings differing from 10-13 | Explained: ic-make's `8581b23` saves its config at every power-on and had run on this board |
| B7 | `e2037e0` sketch would sit in PAD forever with the module as configured | Read its TinyGPS++ code against the module's NMEA-off config | Superseded by the NAV-PVT parser |
| B8 | **Chute fired after impact**: fixed timers totalling ~23 s vs a ~13.5 s fall (MIS-01) | Team's fall integration (CLAUDE.md §7.2); campaign analysis | Fixed by detected release and altitude/drop triggers. Untested |
| B9 | Cutdown pins set LOW only after `Serial.begin()` and a 500 ms delay (SYS-03) | Campaign inspection of `setup()` | Fixed in `cde6715` (also lost and regained) |
| B10 | **No reboot recovery** in `a6e7d99`: a reset mid-fall restarted in STANDBY and never fired the chute | Comparing `a6e7d99` with `e2037e0` | Fixed in `cde6715`. Untested |
| B11 | **GPIO14 is reported to output PWM during ESP32 boot**, before our code runs, on the tether cutdown gate | Known ESP32 behaviour, flagged in `e2037e0`'s comments | **Open.** Never scoped. Now matters, since the code drives the tether |
| B12 | **Unplanned fall on the tether got no chute** (old ASCENT state only watched altitude) | Walking through "what if the chip reboots on the tether" | Fixed: any fall in ARMED → GUIDED → chute. Untested |
| B13 | **Gimbal lock nose-down** | Team analysis (CLAUDE.md §7.1) | **Re-diagnosed 2026-10-29 (tilt test): wraparound, not gimbal lock.** With +Z out the nose, nose-down gives roll ≈ 0, pitch ≈ ±180°, and pitch jumped ~355° on a few degrees of wobble. The singular angle (roll ±90°) is the node horizontal. The README's "pitch at −90°" is wrong for this mounting. Fix: quaternion (§2.10), decided, not in code |
| B14 | Flight log saved 30 s after the chute in `e2037e0` | Review of the log design | Fixed by `a6e7d99` (save at chute) |
| B15 | Flight log lacked fin angles, flags and chute cause in `a6e7d99` | Comparing logs against what performance validation needs | Fixed in `cde6715` |
| B16 | Log flush blocks ~1 s, longer than the new 1 s watchdog | Reasoning while adding the watchdog | Fixed: watchdog fed inside flush, dump and erase |
| B17 | **`sv[i].attach(pin, 1000, 2000)` silently clamps pulses** to 1000–2000 µs. Once a trim moves off 1500, one side loses travel (e.g. trim 1530 → only ~+42°) | Reading servo code against FT5330M's 500–2500 µs range | **Open** (proposed `500, 2500`) |
| B18 | `US_PER_DEG = 10` vs ~11.1 µs/° for FT5330M | Servo spec | **Open** (bench-calibrate anyway) |
| B19 | Servo stall torque 3.48 N·m vs the paper's 5.89 N·m | Comparing spec to paper Table 1 | **Open question**: is the paper's figure a requirement or just its servo's rating? Needs a hinge-moment calculation |
| B20 | A full 2S pack is 8.4 V; listings disagree whether the servo's max is 7.4 or 8.4 V | Servo spec vs battery chemistry | **Open**: check the servo label or Feetech docs |
| B21 | Four servos at stall ≈ 15.6 A from the shared 2S pack; ESP32's AMS1117 would dissipate ~0.6 W if fed 8.4 V on VIN | Power budget arithmetic | **Open**: which 18650 cells? Is there a 5 V buck before VIN? |
| B22 | Schematic feeds BNO055, GPS (and old LoRa) from the 5 V net | Team schematic review (`overall_v2.kicad_sch` rev A) | **Open**: move `ESP_VDD` to the 3.3 V pin, remove LoRa, draw the battery and regulators |
| B23 | Terminal velocity ~49 m/s vs paper's 35 m/s trim; K designed continuous-time but run at 50 Hz | Team analysis (CLAUDE.md §7.3, 7.5); `sil` runs showed roll diverging late in the fall | **Open** (controls) |
| B28 | **The sim's vehicle doesn't match DRAGON**: m = 4.0 kg (paper 1.64), V_trim 30.4 m/s, roll inertia Ixx 0.90 kg·m² (a uniform 0.115 m × 0.785 m, 1.64 kg cylinder gives ~0.003), and pitch vs yaw inertia 0.0985 vs 0.866 although the body is symmetric | Reading `Code.py` / `The_Code.py`; inertia checked against a uniform-cylinder estimate | **Open** (controls). Gains tuned in the sim would be wrong on the vehicle |
| B29 | **The sim starts flying level at 30.4 m/s**, not hanging still then falling nose-down from 0 m/s | Reading the initial state | **Open**. Skips the low-q̄ seconds after release, when fins have almost no authority |
| B30 | Sim comment says the horizon is ~0.25 s at 200 Hz; the call runs it at 100 Hz, so 0.5 s | Reading `The_Code.py` | Open, cosmetic |
| B31 | The sim was uploaded into `.vscode/` (VS Code's settings folder) | GitHub commit `4d704ed` | Open. Suggest moving to e.g. `sim/` after checking with the author |
| B32 | **The SIL plant can't produce side force**, so no guidance can move it. Drag acts along the velocity; all aero side force is at the fins, at the same lever arm as the control force, so in any steady tilt the two cancel. Missing: body lift (centre of pressure ahead of the fins) and axial drag along the tilted body axis (large for grid fins) | One-off guide run, 2026-10-29: nose held 1.65° toward a target 150 m east, lateral motion 0.00 m | **Open** (SIL, controls). Also a physics question: side force per degree of tilt decides how far 5° can move the landing point. Needs the paper's normal-force data or a wind-tunnel number |
| B33 | Placeholder controller holds 1.65° of a 5° tilt command | Same run. Proportional only, fighting the vehicle's static stability | Expected for a placeholder. For the controls lead: needs integral action or feedforward to track `nose_des` |
| B34 | **Bluetooth log dumps lost 256-byte chunks**: `con.out()` ignored `bt.write()` returning 0, so a chunk was silently dropped (cause: out of RAM, B35) | Web UI download of log006: one row spliced from two, 2 rows missing; a second download was complete. File on the board fine | Fixed: bridge checks every download against the file size and retries (bench: 4/4 complete, incl. 434 KB). Firmware retries a refused write and paces dumps at 25 ms per chunk: built, not yet flashed. Open risk: one blocked write can take 1 s, the same as the watchdog (ground only) |
| B35 | **Bluetooth stack ran out of RAM during log dumps and crashed the chip** (`SPP TX Packet Malloc Failed`, then `assert failed: fixed_queue_enqueue`, SW reset). Every bt write mallocs a packet copy; the 50 Hz log buffer had taken all but ~16 KB at boot. Also the real cause of B34's dropped chunks | USB capture during a web UI download, 2026-10-30 | Fixed: log buffer is 16 KB (4.7 s) while Bluetooth runs and grows to the full size at ARMED after Bluetooth shuts down (records kept); a warm reset in flight goes straight to full size. Board: heap free with Bluetooth 100 KB (was ~16); 104 KB and 347 KB downloads complete at ~9.5 KB/s, 0 malloc failures. Ring growth at ARMED seen in the SIL only |
| B36 | **Watchdog reset ~12 s after a large dump finished**: loop silent after `# end`, then `task_wdt: loopTask`, reboot, recovered in standby. No malloc or Bluetooth error before it; backtrace corrupted | Same capture, after the 347 KB dump | **Open**. Ground only (Bluetooth on). Next: instrument where loop() blocks |
| B24 | **Stale comment**: `PIN_TETHER` still says "not driven yet" | Found while writing these notes | Fixed 2026-10-29 |
| B25 | `bench_test` sketch didn't compile (`LINE_MAX` vs `CMD_LEN`) | Compile error | Fixed by jkd2274, `50e9f72` |
| B26 | PlatformIO broke: OS upgraded Python 3.12 → 3.14 | `pio` failed with "No module named platformio" | Fixed by rebuilding its environment |
| B27 | Two uploads failed with "No serial data received" | Upload errors | Transient (board re-plugged); retry worked |

### Test-tool bugs (caught before they mis-reported)

| # | Problem | How found | Fix |
|---|---|---|---|
| T1 | Report parser expected 19 IMU fields; firmware sends 18, so every sample was dropped | IMU requirements missing from the output | Fixed |
| T2 | IMU-03 counted only NaN as invalid; **all-zero data would have passed** | Run 1707 inspection | Zero quaternion now counts as invalid |
| T3 | Noise and drift stats on all-zero data passed (zeros have no noise) | Re-scoring run 1707 | Stats computed on valid samples only |
| T4 | Hardcoded "everything passed" summary text and a wrong root-cause guess in a finding | Report review | Summary and findings generated from data |

### Corrections to earlier claims

| # | Earlier claim | Correction |
|---|---|---|
| C1 | "The M10 ignores M8-style config messages (CFG-RATE, CFG-NAV5, CFG-MSG)" | **Wrong.** All ACKed and took effect (10-15). Fixed in `CLAUDE.md` and `test_campaign/gps_cfg.h` (2026-10-25) |
| C2 | A free-fall check can catch a power loss anywhere in the fall | Only the first ~3 s: by then drag pushes the accelerometer back toward 1 g, the same as sitting still. After a full power-off the GPS also cold-starts (~30 s) |
| C3 | `setExtCrystalUse()` caused the IMU dropout (B4) | Not supported: 20/20 A/B restarts were fine |
| C4 | CLAUDE.md: "dropped from a tethered balloon" | **Wrong.** The balloon is free; the tether is the line from balloon to node. Fixed in CLAUDE.md (2026-10-29) |

---

## 5. Analysis results behind the numbers

These are estimates from the team's fall model (CdA ≈ 0.0106 m², 500 m drop), not measurements.

| Quantity | Value | Used for |
|---|---|---|
| Fall time 500 m → ground | ~13.5 s | Showed the old timers fired after impact |
| Terminal speed | ~49 m/s | Sampling and lag error budgets |
| Fall per GPS fix | 9.8 m at 5 Hz, 4.9 m at 10 Hz | Chose 10 Hz |
| Chute height error per 0.1 s of wrong `GPS_LAG_S` | ~4.9 m | Why the lag must be measured |
| Backup timer firing height (500 m release, 30 m target) | ~180 m AGL | Safe but well above the ±10 m tolerance; it's only a backup |
| Free-fall detection window | \|a\| < 3 m/s² until ~3 s after release | Limits the boot-fall feature |
| Static GPS altitude noise (campaign) | σ 0.84 m, peak-to-peak 3.4 m | Static part of the chute budget |
| GPS sentence arrival jitter (campaign) | 60–140 ms apart vs 100 ms epochs (~2 m at 49 m/s) | Part of the lag budget |

---

## 6. Not tested yet

**Flight logic (all in code, never exercised past standby)**
- [ ] STANDBY → ARMED at 20 m, and disarm below 10 m
- [ ] Tether cut at 500 m, the retry, the IMU-invalid hold
- [ ] Release detection by free fall and by Doppler descent
- [ ] GUIDED: drop integration, both chute triggers, the backup timer
- [ ] Reboot recovery from every mode; the watchdog actually firing on a hang
- [ ] Boot-fall chute; `SITE_ALT_MSL` check (and the value itself is unset)
- [ ] Flight log flush at chute and +30 s; `d` dump of a real flight file
- [ ] Landing target `t here` / `t clear`; dynamic model switching
- [ ] Corridor cut: balloon drifting out of the corridor in ARMED cuts the tether; `go` NO-GO outside it

The software-in-the-loop harness on `sil` would cover most of this list, but it was written for the old master sketch and needs porting to iccode.

**Hardware**
- [ ] Nichrome burn times for both cutdowns with the real wire, line and AA pack, ideally cold. The 0.5 s / 0.8 s pulses are guesses
- [ ] Oscilloscope on the GPIO14 gate through power-on resets (B11)
- [ ] FT5330M servos: direction (`SV_DIR`), trim (`TRIM_US`), µs/° (`US_PER_DEG`), and the attach clamp (B17)
- [ ] Full power system under servo stall: battery sag, ESP32 brownout, regulator heat (B20, B21)
- [ ] Cutdown circuits under load
- [ ] Wiggle test for the IMU dropout (B4)
- [ ] **Which fin lines up with which sensor axis (X/Y)**: tip the node toward fin 1, then fin 2. Required before any flight with fins active
- [ ] Magnetometer heading with servos sweeping vs still, node assembled. Over ~20° shift rules out the magnetometer as north (§2.10)
- [ ] Bluetooth on vs off: GPS sats and signal strength, 50 Hz loop timing

**Sensors in motion**
- [x] Attitude with the node nose down (B13): done 10-29, wraparound found, not gimbal lock
- [ ] GPS altitude error and latency while descending fast (`GPS_LAG_S`)
- [ ] Free-fall threshold on a real drop
- [ ] GPS retention after a full power cycle with no backup battery

**Control**
- [ ] Real inertias and moment arms, a discrete-time K, q̄ scheduling
- [ ] Sim updated to DRAGON's mass and inertias, starting from rest nose-down, controller at 50 Hz with `control.cpp`'s state and gains (then usable as the SIL plant)
- [ ] Anything with the controller active

**Build**
- [ ] Campaign re-run against the merged tree (it still expects NMEA)

---

## 7. Open decisions

1. Exact servo part number, and its maximum voltage (7.4 or 8.4 V).
2. Which 18650 cells (need ~16 A peak), and whether a 5 V buck feeds the ESP32's VIN.
3. Whether 3.48 N·m covers the real fin hinge moment.
4. Move the tether cutdown off GPIO14 (GPIO27 or 18/19 are quiet at boot)?
5. Apply the servo fixes: `attach(…, 500, 2500)` and `US_PER_DEG` ≈ 11.1.
6. Where the sim should live, and who owns bringing it in line with the vehicle.
7. ~~Merge plan~~ Done 2026-10-25 on `merge-into-master`; the user merges the PR on GitHub. Still to decide with ic-make: deleting `iccode`.
8. ~~Fly the first drop with fins centered?~~ Yes: fin mode defaults to `centered` (§2.10, 2026-10-29).
9. Set `SITE_ALT_MSL` and the landing target for the launch site.
