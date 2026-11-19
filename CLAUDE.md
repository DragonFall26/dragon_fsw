# DRAGON flight software: working context

Context for AI coding assistants working in `dragon_fsw`. Updated 2026-10-29.

## 1. What this is

DRAGON is a grid-fin-stabilized, unpowered descent vehicle ("the node"), hung from a free balloon on a tether line, which is cut at about 500 m AGL. The balloon is not tied to the ground. UT Austin senior design.

- **The paper is the authority** (`DRAGON_High_Altitude_Balloon_Payload_Drop.pdf`) unless the team has overridden it. Overrides so far: no barometer (altitude from GPS only); two nichrome cutdowns instead of black powder.
- `README.md` explains how the flight code works: modes, chute safety layers, log format, build commands.
- `DRAGON_notes.md` holds every decision, bug, test result and open question. Check it before proposing a change; many questions are already answered there.

## 2. Repo map

| Path | What | PlatformIO env |
|---|---|---|
| `dragon_flight/dragon_flight.ino` | Hardware layer: sensors, servos, mixer, mode state machine, cutdowns, logging | `flight` |
| `dragon_flight/control.h` / `control.cpp` | Interface / controller (LQR, placeholder gains) | `flight` |
| `dragon_flight/guidance.h` / `guidance.cpp` | Guidance: nose direction toward the target. Pure functions | `flight` |
| `dragon_flight/partitions.csv` | Flash layout, used by PlatformIO and the Arduino IDE | — |
| `dragon_flight/calc_k.py` | Computes `K` for `control.cpp` | — |
| `test/unit/` | Laptop unit tests (`guidance_test.cpp`) | — |
| `test/sil/` | Software-in-the-loop: compiles the flight sketch against mocks and a 6-DOF plant (`make`) | — |
| `test/hil/imu_servo_test/` | Bench sketch, fins follow the IMU | `bench` (default) |
| `test/hil/test_campaign/` | 2026-10-13 sensor campaign. Uses NMEA + TinyGPS++, unlike the flight sketch. `results/` is gitignored | `campaign` |
| `docs/` | Node parameters, SIL and FRR requirements, figures, diagrams. `docs/agents/` is gitignored | — |
| `bt_term.py` | Bluetooth terminal for the flight sketch | — |
| `webui/` | Browser UI: `bridge.py` holds the Bluetooth link, serves `simple.html` (launch-day wizard, `/`) and `advanced.html` (`/advanced`) on localhost:8765. `fetch_tiles.py` downloads offline satellite tiles into `webui/tiles/` | — |
| `profiles/` | Launch profiles: plain board commands, one per line (`bt_term.py --file`, or Simple mode) | — |
| `pio/*.cpp` | Wrappers that `#include` the sketches | — |
| `.vscode/The_Code.py` | HrishikeshaRout-dev's sim. Standalone; its vehicle numbers don't match DRAGON (notes B28) | — |

Build: `pio run -e <env>`. Other branches (`sil`, `bench_test`) target the old sketch.

## 3. Architecture rules

- The hardware layer (`dragon_flight.ino`) and the control layer (`control.cpp`) meet only through `control.h`.
- State goes in as **radians**; fin commands come back as **degrees**. Attitude is a quaternion body → NED, body x = nose; guidance's command is `nose_des`, a NED unit vector.
- Guidance (`guidance.cpp`) follows the same rules as `controlUpdate()`: pure, fast, no hardware.
- Fin mode (`centered / stabilize / guide`), the parachute wind offset and the ceiling (cut altitude) live in RAM and reset to safe at power-on (the ceiling also survives a reset via `Persist`). Bluetooth runs only on the ground and is off for good from ARMED.
- `controlUpdate()` returns within 5 ms and never touches hardware: no `Serial`, `delay()` or pins.
- The mixer lives in the hardware layer. The hardware layer clamps every command, NaN included, before and after the mixer.
- `centerFins()` writes trim pulse widths directly, bypassing the mixer. It is the safe state.
- `readState()` sets `valid = false` first, and true only after every check passes.
- Cutdown pins are driven LOW before anything else in `setup()`. Each nichrome is switched off by its own `esp_timer`, not by `loop()`.
- An IMU failure at boot must not halt: the chute path stays live.

## 4. Code conventions

- Named constants, never inline magic numbers. Float literals carry `f` (the ESP32 does single precision in hardware, double in software).
- Time as unsigned `now - t_start`, which is correct across the `millis()` rollover. Never `now > t_start + T`.
- Simple, terse comments. Explanations go in `README.md`.
- Logs are CSV so they paste into MATLAB.

## 5. Working agreements

- No Claude co-author or "Generated with" lines in commits or PRs.
- This machine has no GitHub credentials. The user pushes from their own terminal.
- Teammates (ic-make, HrishikeshaRout-dev, jkd2274) push to this repo too. Never rewrite pushed history.
- Test sketches hold the cutdown pins LOW and leave the servos alone.
- GPS config experiments go to RAM only, never saved to the module.
- Campaign `raw.log` files hold the test location. They stay out of git.
- Status words in the notes are literal: "in code, untested" means never run past standby.

## 6. Hardware quirks that bite

- **GPS sold as NEO-M8N is a u-blox M10** (fw `ROM SPG 5.10`). It accepts both `UBX-CFG-VALSET` and the M8 messages (`CFG-RATE`, `CFG-NAV5`, `CFG-MSG`), checked 2026-10-15. 38400 baud on UART1; the orange wire is GPS TX → GPIO32.
- The flight sketch saves its GPS config to the module's flash at every power-on. Any other sketch then finds the module in that state (notes B6).
- **BNO055 clone** needs solder jumpers for I2C, answers at **0x29**, runs at 100 kHz. Its +Z points out the nose, so nose-down Euler pitch sits at the ±180° wrap (tilt test 2026-10-29, notes B13). The flight code uses its quaternion (sensor → ENU), never Euler. Sensor X/Y vs the fins is unverified.
- An idle BNO055 can return all zeros or repeat values; `readState()` treats both as invalid.
- **GPIO14 (tether cutdown) may output PWM during boot**, before our code runs (notes B11). Not yet scoped.
- `sv[i].attach(pin, 1000, 2000)` clamps pulses to 1000–2000 µs (notes B17).

Pins: SDA 21, SCL 22, GPS RX 32 / TX 33, servos 26 25 16 17, tether 14, chute 12.

## Agent skills

### Issue tracker

Issues and specs live as local markdown files under `.scratch/<feature>/` (gitignored). See `docs/agents/issue-tracker.md`.

### Triage labels

Default vocabulary: `needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, `wontfix`, recorded as a `Status:` line in each issue file. See `docs/agents/triage-labels.md`.

### Domain docs

Single-context: one `GLOSSARY.md` and `docs/adr/` at the repo root, created lazily. See `docs/agents/domain.md`.
