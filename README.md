# DRAGON Flight Software

ESP32 flight code for DRAGON, a grid-fin-stabilized descent vehicle dropped from a balloon at about 500 m. UT Austin senior design.

## Files

| Path | Purpose |
|---|---|
| `dragon_flight/` | **The flight sketch**, everything the flight build needs |
| `dragon_flight/dragon_flight.ino` | Hardware layer: IMU, GPS, servos, fin mixer, mode state machine, logging |
| `dragon_flight/control.h`, `control.cpp` | Interface between the hardware and control layers / LQR controller (placeholder gains) |
| `dragon_flight/guidance.h`, `guidance.cpp` | Guidance: where the nose should point to reach the target |
| `dragon_flight/partitions.csv` | Flash layout: 1.5 MB app, 2.375 MB logs, no OTA slot |
| `dragon_flight/calc_k.py` | Computes the LQR gain `K` on a laptop |
| `test/unit/` | Laptop unit tests (guidance) |
| `test/sil/` | Software-in-the-loop: the flight code against a simulated fall |
| `test/hil/imu_servo_test/` | Bench sketch: tip the IMU and the fins follow |
| `test/hil/test_campaign/` | Sensor test campaign from 2026-10-13: firmware, scripts. Results stay local |
| `docs/` | Node parameters, SIL and FRR requirements, figures, diagrams |
| `bt_term.py` | Bluetooth terminal for the flight sketch (Linux) |
| `webui/` | Browser dashboard for the flight sketch: a laptop bridge to Bluetooth (`python3 webui/bridge.py`, then http://localhost:8765) |
| `platformio.ini`, `pio/` | PlatformIO build setup. `pio/*.cpp` pull in the sketches, since PlatformIO can't build an `.ino` in a subfolder |
| `.vscode/The_Code.py` | HrishikeshaRout-dev's 6-DOF Python sim (standalone study) |
| `DRAGON_notes.md` | Every decision, bug and test result so far |

## Old branches

Both target the flight sketch from before the 2026-10-25 merge and aren't maintained. `test/sil/` replaces `sil`.

| Branch | Adds |
|---|---|
| `sil` | Software-in-the-loop: runs the flight code against a simulated fall. Renames the sketch to `flight_code.ino`. |
| `bench_test` | `sil` plus a bench-only serial console for testing servos, IMU, GPS and pyros |

## Run

**Gains:** `python3 dragon_flight/calc_k.py` (needs numpy and scipy). Paste the printed C array into `K` in `dragon_flight/control.cpp`.

**Building (PlatformIO):** each build target is an env in `platformio.ini`.

| Env | Builds | Drives cutdowns? |
|---|---|---|
| `bench` (default) | `test/hil/imu_servo_test/`: tip the IMU, fins follow | No |
| `flight` | `dragon_flight/`: `dragon_flight.ino` + `control.cpp` + `guidance.cpp` | **Yes** |
| `campaign` | `test/hil/test_campaign/campaign.ino`: IMU and GPS tests | No, holds them LOW |

```
pio run -e flight              # build only
pio run -e flight -t upload    # build and flash
pio device monitor             # serial console, 115200 baud
```

A bare `pio run` or the VS Code upload button uses `bench`, so flashing the flight code always takes `-e flight`. Close the serial monitor before flashing. The first flash after the 2026-10-29 partition change reformats the log filesystem: pull old logs first.

**Guidance unit test:** `g++ -std=c++17 -Wall -Idragon_flight test/unit/guidance_test.cpp dragon_flight/guidance.cpp -o /tmp/gt && /tmp/gt`

**SIL:** `cd test/sil && make && ./build/sil` (scenarios: `./run.sh`).

**Flight code without PlatformIO:** Arduino IDE, board **ESP32 Dev Module**: open `dragon_flight/dragon_flight.ino`. The IDE uses `dragon_flight/partitions.csv` from the sketch folder (the sketch is ~1.2 MB with Bluetooth, too big for the default layout). Install these libraries: Adafruit BNO055, Adafruit Unified Sensor, ESP32Servo.

**GPS:** u-blox at 38400 baud. Ours is sold as a NEO-M8N but is an M10 (SPG 5.10), which accepts the M8 config messages. At boot the sketch sets it to GPS + Galileo + GLONASS + SBAS, UBX NAV-PVT only at 10 Hz, and saves that to the module. This restarts the satellite search, so expect a fresh fix to take a minute or more. The ground reference needs 2 minutes of unbroken good fix, then a 60 s average while sitting still in standby. Check progress with `g`.

## Flight sequence

`dragon_flight.ino` runs a state machine. The vehicle is always in exactly one mode, and each mode has its own rules for what it does and when it moves on. Numbers below are current values. The named constants at the top of the sketch are the source of truth.

```
STANDBY ─► ARMED ─► GUIDED ─► CHUTE ─► LANDED
   │                            ▲
   └── fall before ground known ┘
```

### Terms

- **MSL**: height above mean sea level. This is what the GPS reports.
- **AGL**: height above the launch site, `GPS altitude − ground reference`.
- **Ground reference**: the launch site's MSL altitude, measured in STANDBY.
- **Free fall**: the raw accelerometer reads near 0, because nothing is holding the vehicle up. On the tether or on the ground it reads about 9.8 m/s². Detected as `|a| < 3 m/s²` (`FREEFALL_ACC`) for 300 ms (`FREEFALL_MS`). Only works for the first ~3 s of a drop. After that, drag pushes the reading back toward 1 g.
- **velD / vz**: vertical speed measured by the GPS from Doppler shift, not by differencing altitude. Much less noisy.

### Modes

**STANDBY**: on the ground.
- *Does:* fins centered, nothing fires. Builds the ground reference: 2 min of unbroken good fix (`GROUND_SETTLE_MS`), then a 60 s average of still fixes (`GROUND_AVG_MS`), then follows slow drift. If the average is more than 50 m (`SITE_TOL`) from `SITE_ALT_MSL`, it assumes it rebooted in the air and uses `SITE_ALT_MSL` instead.
- *Leaves:* AGL ≥ 20 m (`ARM_AGL`) for 3 fixes → **ARMED**. Free fall before the ground reference exists → **CHUTE** (power blip right after release).

**ARMED**: on the tether, climbing.
- *Does:* fins centered. At AGL ≥ the ceiling (500 m `RELEASE_AGL` by default; `ceiling <m>` sets 200–1609 m on the ground, back to 500 at power-on, kept across a reset) for 3 fixes, fires the tether nichrome for 0.5 s (`T_REL_PULSE_MS`). No fall within 1.5 s (`T_REL_RETRY_MS`) → fires again, 2 tries total (`REL_ATTEMPTS`). Also cuts early when 3 fixes in a row fall outside the corridor at or above the chute height + 50 m (below). Never cuts while the IMU is invalid.
- *Leaves:* free fall, or GPS descent faster than 8 m/s (`GPS_DESCENT_VZ`) → **GUIDED**. This is the same whether we cut the tether, it broke, or a late cut finally burned through. AGL below 10 m for 3 fixes → back to **STANDBY**.

**GUIDED**: falling, steering.
- *Does:* drives the fins at 50 Hz as the fin mode says, and integrates velD to track how far it has dropped since release. Fin modes, set on the ground with `f`, back to `centered` at every power-on:
  - `centered` (default): fins at trim, controller not called. For the first drop.
  - `stabilize`: `controlUpdate()` holds the nose straight down.
  - `guide`: guidance sets the nose direction (not written yet). Needs a valid IMU, magnetometer calibration loaded, a marked target and a GPS 3D fix; without them it flies as `stabilize`. `f` says what's missing.
- *Leaves → CHUTE* at the first of:
  1. Drop estimate: release height − drop ≤ the chute height (100 m `CHUTE_AGL` by default; `chute <m>` sets 60–300 m on the ground, back to 100 at power-on, kept across a reset), looking 0.3 s ahead (`GPS_LAG_S`) for GPS delay.
  2. GPS altitude ≤ the chute height, same look-ahead.
  3. The backup timer (see below), capped at 20 s (`T_GUIDE_MS`).

**CHUTE**: chute nichrome on for 0.8 s (`T_CHUTE_MS`), fins centered → **LANDED**.

**LANDED**: writes the flight log to flash straight away (before touchdown, in case landing cuts power), then again 30 s later. Nothing moves or fires.

### Chute safety layers

1. **Drop estimate and GPS altitude** (GUIDED, above). The normal path.
2. **Backup timer.** Started at release, runs on its own hardware timer (`esp_timer`), so it fires even if `loop()` freezes or GPS is lost. It waits for the time a fall with quadratic drag at terminal speed `VT_BACKUP` (60 m/s) takes to reach `CHUTE_MIN_AGL` (30 m): `t = (v_t/g)·acosh(e^(g·h/v_t²))` (`fallTimeDrag()` in `guidance.cpp`), from the actual release height. 60 m/s is faster than the real node (35 m/s paper, ~49 m/s calculated, notes B23), so the modelled fall is faster than the real one and the timer can't fire too late. If the real terminal speed turns out above `VT_BACKUP`, raise it: too low means the chute opens late. From 500 m it now waits 12.0 s (was 9.8 s with no drag) and, at a real 49 m/s, would fire at about 80 m, under the 100 m GPS and drop triggers, so it stays a backup. From 700 m: about 115 m (was 295 m).
3. **Watchdog and recovery.** If `loop()` stops checking in for 1 s (`WDT_MS`), the chip resets. The mode, ground reference, release height and cut count are kept in memory that survives a reset or brownout, but not a full power-off. Coming back in GUIDED or CHUTE fires the chute at once. ARMED keeps watching for a fall and keeps cutting. STANDBY and LANDED carry on.

The chute fires at most once. Both nichrome outputs are switched off by their own timers, not by `loop()`. Both are driven LOW before anything else at boot.

### Ground commands

Over USB or Bluetooth (`DRAGON`, on until it arms), in STANDBY or LANDED only: `t` / `t here` / `t <lat> <lon>` / `t clear` landing target (saved, survives power-off), `f` fin mode, `m` IMU calibration, `zero` / `zero set` / `zero clear` IMU mount tilt trim (saved), `drift on|off` parachute wind offset, `ceiling [m]` cut altitude, `chute [m]` chute height (60–300 m, RAM like the ceiling), `ground` / `ground set` ground reference, `c` / `c launch here` / `c launch <lat> <lon>` / `c radius <launch m> <target m>` / `c clear` corridor (saved, survives power-off), `go` launch check, `g` GPS and arm status, `l` list logs, `d [n]` dump a log, `x` erase logs. Lines over 63 characters are refused with `ERR`, never run cut short. A launch profile (`profiles/*.txt`) is a list of these commands. Step by step: `USAGE.md`.

## Control layer rules

`controlUpdate(state, ref)` takes the state in radians and returns fin commands in degrees. It must return within 5 ms and must not touch hardware (no `Serial`, `delay()` or pins). The hardware layer clamps its output.

- Attitude comes as a quaternion, body → NED, body x = nose. The hardware layer rotates the IMU's axes into body axes (`Q_BODY_TO_SENSOR`), so the controller never sees how the board is mounted.
- `ref.nose_des` is where guidance wants the nose: a unit vector in NED, (0, 0, 1) = straight down. Roll about the nose is free (the body is symmetric).

## Guidance

`guidanceUpdate()` runs every tick in `guide` mode and sets `ref.nose_des`. It steers on the **predicted landing point**, not the current position:

1. Height left to steer: `h_go = h − chute height`. Time left: `t_go = h_go / v_down`, with `v_down` floored at 10 m/s just after release.
2. Where the chute would open with no more steering: position + horizontal velocity × `t_go`.
3. Aim point: the target, or, with the parachute wind offset on (`drift on`), upwind of it by wind × time under the parachute.
4. Miss = aim − predicted point. Inside 5 m: straight down.
5. **Tilt = atan(miss / `h_go`)** toward the miss, at most 5° (`GUIDE_TILT_MAX`). A weathervaning body falls along its nose, so tilt θ moves the landing point `h_go · tan θ` over the rest of the fall.

How much side force the real vehicle gets per degree of tilt is still open (notes B32).

### Corridor

A geofence for the ascent. Draw a disc around the launch point (`r_launch`, 300 m by default) and one around the landing target (`r_land`, 500 m), and join them with the two outer tangent lines. In ARMED, if 3 GPS fixes in a row fall outside that shape at or above the chute height + 50 m (`CORR_CHUTE_GAP`; 150 m AGL by default), the tether is cut where the balloon is and the node guides itself to the target. Below that it never cuts, so the chute always has room to open; a balloon outside the corridor lower down is cut once it climbs past it. The corridor is off until `c launch` is set, and it needs a marked target.

`inCorridor()` in `guidance.cpp` does the test. The shape is every disc centred on the segment target → launch, its radius changing linearly from `r_land` to `r_launch`. `gap(t) = |p − c(t)| − r(t)` is convex in t, so the closest disc has a closed form: `t = (u + v·Δr / √(d² − Δr²)) / d`, clamped to 0…1, where u is the distance along the line, v the distance off it, d the launch-to-target distance and Δr = `r_launch − r_land`. NaN, no fix or corridor off all count as inside, so it never cuts without evidence. `go` gives NO-GO when the pad is outside the corridor, which catches a launch point left over from another site.

## Log

The serial log is CSV at 115200 baud, 5 Hz:
`millis, mode, qw, qx, qy, qz, cmd_roll, cmd_pitch, cmd_yaw, fin1..fin4, lat, lon, alt, vz, vacc, sats, agl, drop, h_est, acc`

The flash log columns are:
`ms, mode, qw, qx, qy, qz, p, q, r, qbar, dt, valid, d_roll, d_pitch, d_yaw, f1, f2, f3, f4, flags, cause, lat, lon, alt, vz, vacc, sats, agl, drop, h_est, acc, wind_n, wind_e`

`wind_n, wind_e` (m/s): the free balloon drifts with the wind, so while ARMED and before the first cut, the mean GPS north/east velocity over the last 20 s (`WIND_N` fixes) is the wind estimate. It freezes at release and stays in every record after that. Empty if fewer than 10 s of fixes (`WIND_MIN_N`) were collected.

`qw..qz` is the attitude quaternion, body → NED, body x = nose (no Euler angles: they wrap nose-down). `p, q, r` are body rates. In MATLAB, the nose's tilt from straight down is `acosd(2*(qx.*qz - qw.*qy))`.

`f1..f4` are the fin angles actually sent to the servos, after the mixer and the ±45° clamp (deg). `flags` adds up: 1 IMU valid, 2 GPS 3D fix, 4 a fin was clamped, 8 chute fired, 16 in free fall, 32 tether nichrome on, 64 fin mode stabilize, 128 fin mode guide (the mode in effect after the guide checks; neither = centered). Lines starting with `#` record ground changes as they happen: `# target,...` and `# fin_mode,<mode>,<ms>`. `cause` is why the chute fired: 0 not yet, 1 drop estimate, 2 GPS altitude, 3 backup timer, 4 reboot, 5 boot fall.

`vz` is GPS doppler vertical speed (m/s, up positive), `vacc` the receiver's vertical accuracy estimate (m), `agl` height above the ground reference, `drop` metres fallen since release from integrated `vz`, `h_est` release height minus `drop`, `acc` raw accelerometer magnitude (m/s², ~0 in freefall).

The flash log (`/logNNN.csv`, one file per boot) is 1 Hz before release and 50 Hz from 5 s before release to 30 s after the chute. The 50 Hz part lives in RAM until the chute fires, so a full power loss mid-fall loses it.

## Open issues

1. **Unstable at high q̄.** `K` was designed in continuous time but runs at 50 Hz. Gusts late in the fall make roll diverge and pitch oscillate with the fins slamming ±45° (see the `sil` branch). Redesign `K` with a discrete LQR (dt = 0.02 s).
2. **Euler wraparound.** The BNO055's +Z points out the nose, so nose-down flight puts Euler pitch at ±180°, where a small wobble reads as a ~355° jump (tilt test, 2026-10-29). Fix decided: quaternions (notes §2.10).
3. **Not flight-tested.** Bench smoke test only. Nichrome burn times (`T_REL_PULSE_MS`, `T_CHUTE_MS`), the free-fall threshold and `GPS_LAG_S` are unmeasured.
4. **q̄ is hard-coded to 0**, which turns off gain scheduling. q̄ ranges from about 430 to 1470 Pa during guided flight.
5. **Terminal velocity doesn't match.** The fall calculation gives about 49 m/s; the paper's trim velocity is 35 m/s.
6. **These values are guesses:** inertias, moment arms, `TRIM_US`, `US_PER_DEG` and `SV_DIR`.
7. **Flight data is in RAM until the chute.** A full power loss mid-fall loses the 50 Hz flight log (the 1 Hz lines are already on flash).
8. **`SITE_ALT_MSL` and the landing target** must be set before flying.
