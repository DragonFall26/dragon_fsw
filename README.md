# DRAGON Flight Software

ESP32 flight code for DRAGON, a grid-fin-stabilized descent vehicle dropped from a balloon at about 500 m. UT Austin senior design.

## Files

| File | Purpose |
|---|---|
| `dragon_flight.ino` | Hardware layer: IMU, GPS, servos, fin mixer, mode state machine, logging |
| `control.h` | Interface between the hardware and control layers |
| `control.cpp` | LQR controller (placeholder gains) |
| `calc_k.py` | Computes the LQR gain `K` on a laptop |

## Branches

| Branch | Adds |
|---|---|
| `sil` | Software-in-the-loop: runs the flight code against a simulated fall. Renames the sketch to `flight_code.ino`. |
| `bench_test` | `sil` plus a bench-only serial console for testing servos, IMU, GPS and pyros |

## Run

**Gains:** `python3 calc_k.py` (needs numpy and scipy). Paste the printed C array into `K` in `control.cpp`.

**Flight code:** Arduino IDE, board **ESP32 Dev Module**. Install these libraries: Adafruit BNO055, Adafruit Unified Sensor, ESP32Servo. The sketch folder must be named `dragon_flight/`. Close the serial monitor before flashing.

**GPS:** must be a u-blox M8 at 38400 baud. At boot the sketch sets it to GPS + Galileo + GLONASS + SBAS, UBX NAV-PVT only at 5 Hz, and saves that to the module. This restarts the satellite search, so expect a fresh fix to take a minute or more. The ground reference needs 2 minutes of unbroken good fix, then a 60 s average while sitting still in standby. Check progress with `g`.

## Control layer rules

`controlUpdate()` takes the state in radians and returns fin commands in degrees. It must return within 5 ms and must not touch hardware (no `Serial`, `delay()` or pins). The hardware layer clamps its output.

## Log

The serial log is CSV at 115200 baud, 5 Hz:
`millis, mode, roll, pitch, yaw, cmd_roll, cmd_pitch, cmd_yaw, fin1..fin4, lat, lon, alt, vz, vacc, sats, agl, drop, h_est, acc`

`vz` is GPS doppler vertical speed (m/s, up positive), `vacc` the receiver's vertical accuracy estimate (m), `agl` height above the ground reference, `drop` metres fallen since release from integrated `vz`, `h_est` release height minus `drop`, `acc` raw accelerometer magnitude (m/s², ~0 in freefall).

The flash log (`/logNNN.csv`, columns listed in `logOpen()`) is 1 Hz before release and 50 Hz from 5 s before release to 30 s after the chute. See the comment at the top of `dragon_flight.ino` for the flight sequence.

## Open issues

1. **Unstable at high q̄.** `K` was designed in continuous time but runs at 50 Hz. Gusts late in the fall make roll diverge and pitch oscillate with the fins slamming ±45° (see the `sil` branch). Redesign `K` with a discrete LQR (dt = 0.02 s).
2. **Gimbal lock.** Nose-down flight puts the BNO055's Euler pitch at −90°. Switch to quaternions or remount the IMU.
3. **Timers are too long.** The fall takes about 13.5 s, but the timers add up to 23.8 s, so the chute would fire after impact. The chute needs a barometer trigger, and there's no barometer on board yet.
4. **q̄ is hard-coded to 0**, which turns off gain scheduling. q̄ ranges from about 430 to 1470 Pa during guided flight.
5. **Terminal velocity doesn't match.** The fall calculation gives about 49 m/s; the paper's trim velocity is 35 m/s.
6. **These values are guesses:** inertias, moment arms, `TRIM_US`, `US_PER_DEG` and `SV_DIR`.
7. **Logs are lost after the drop.** They only go to serial. Log to onboard flash with LittleFS.
8. **Undecided:** servo selection and the LoRa transmit policy.
