# DRAGON usage

How to load, run and talk to the board. How the code works is in `README.md`.

## Setup (once)

PlatformIO comes with the VS Code extension but is not on the shell path. Add it:

```bash
echo 'export PATH="$PATH:$HOME/.platformio/penv/bin"' >> ~/.bashrc
source ~/.bashrc
pio --version
```

If the serial port says "permission denied":

```bash
sudo usermod -aG dialout $USER   # then log out and back in
```

## Load a sketch

The board holds one sketch at a time. Flashing one replaces the other.

| Sketch | What it does | Flash with |
|---|---|---|
| flight | Full flight code | `pio run -e flight -t upload` |
| bench | Fins follow the IMU | `pio run -e bench -t upload` |
| demo | Fins steer toward a GPS coordinate | `pio run -e demo -t upload` |
| campaign | IMU + GPS sensor test, no servos | see [Sensor campaign](#sensor-campaign) |

Run these from the repo root. Add `-t monitor` to open the serial monitor after flashing. With more than one board plugged in, add `--upload-port /dev/ttyUSB0`.

Flashing does not erase the flight logs. Only `x`, or `pio run -t erase`, does that. Exception: the first flash after the 2026-10-29 partition change reformats the log storage, so pull old logs first.

## Talk to it

```bash
pio device list        # find the port
pio device monitor     # 115200 baud; exit with Ctrl+C
```

Opening the monitor usually resets the board.

## Flight sketch

### Turn it on

1. Power on **at the launch site**, on the ground. It starts in STANDBY with fins centered.
2. Connect over Bluetooth (below) or USB. Bluetooth is the only way once the batteries are in.
3. Wait about 3 minutes while it measures the ground altitude from GPS. Type `g`, then Enter:
   - `arm ready, arms above 20 m agl`: ready.
   - `arm NO, no ground reference yet`: keep waiting.
   - `arm NO, imu failed`: will not arm or cut. Fix the IMU.
4. Set up the fall. Every power-on starts with fins `centered`:
   - `f stabilize` or `f guide` if this drop flies the fins.
   - For `guide`: a target (`t here` standing on it, or `t <lat> <lon>`) and saved IMU calibration (`m`). The target is saved and survives power-off, so check the distance `go` prints: a target left from another site shows up there.
5. Type `go`. One person reads the answer aloud. **Hold the launch unless it says `GO`.**
6. Launch. Bluetooth turns off for good when it arms. Do not power-cycle it; that restarts the 3-minute wait and resets the fin mode.

### Bluetooth

The board shows up as `DRAGON` from power-on until it arms. Range is about 10–30 m.

- Android: pair, then any Bluetooth serial terminal app.
- Linux (tested 2026-10-29, no pairing or sudo needed):
  1. Bluetooth on: `rfkill unblock bluetooth` and `bluetoothctl power on`.
  2. First time only: `bluetoothctl --timeout 15 scan on`, note the address next to `DRAGON`, then `bluetoothctl trust <MAC>`.
  3. `/usr/bin/python3 bt_term.py <MAC>` from the repo root. Status lines are hidden; add `--csv` to see them. Ctrl+C quits. `--file profiles/<name>.txt` sends a launch profile first (below). Use the system Python: conda/miniforge Python has no Bluetooth sockets.
- Windows: pair; it appears as a COM port.

Same commands and output as USB. After a disconnect, wait a few seconds before reconnecting ("device busy" otherwise).

### Launch profile

A plain text file in `profiles/`, made the day before: one board command per line, `#` for comments. Copy `profiles/example.txt`. It holds the target, launch point, geofence radii, ceiling, chute height, fin mode and wind offset. On the day, usually only the launch point changes.

- Terminal: `/usr/bin/python3 bt_term.py --file profiles/<name>.txt`. Sends each line, waits for the reply, stops at the first `ERR`.
- Web UI, Simple mode: pick it on the first page. It fills in every page; you still press Set on each, and the review and launch check compare the board against it.

Ceiling, chute, fins and wind offset live in RAM: **after any power cycle, send the profile again** (Simple mode notices the restart and offers it). Target and corridor are saved on the board.

Satellite map for the review page, once per site, with internet: `python3 webui/fetch_tiles.py <lat> <lon>` (USGS imagery, public domain, ~3 MB in `webui/tiles/`). Without tiles the map is a to-scale diagram.

### Web dashboard (Linux)

Two modes. **Simple** (http://localhost:8765/) walks a new crew through launch day one page at a time: GPS and IMU calibration, ground zero, flight ceiling, launch site / target / geofence, steering, parachute, review with a map, then the launch check (GO / NO-GO with a Fix button per problem). Every button shows the board command it sends. **Advanced** (/advanced) is everything on one page.

Advanced: a browser page with live attitude and GPS, the GO / NO-GO banner, fin mode, parachute wind offset, flight ceiling, target and IMU calibration buttons, a log list with view and download, and a console.

Logs: **Refresh list**, then **View** (summary and notes), **Data .csv** (column names + rows, straight into MATLAB `readtable`) or **Notes**. About 11 KB/s, so a full flight log takes a minute or two. The bridge checks every download against the file size on the board and fetches again if Bluetooth dropped anything. Downloads hold the location: keep them out of git.

Target: once one is set, **Mark here** and **Clear** grey out and **Set** becomes **Unset**; Unset clears it.

1. Bluetooth on and `DRAGON` trusted (steps 1–2 above).
2. `/usr/bin/python3 webui/bridge.py` from the repo root, then open http://localhost:8765.
3. Ctrl+C stops it. The bridge holds the board's one Bluetooth connection, so `bt_term.py` can't connect while it runs. It reconnects by itself if the link drops.

The page only answers on the laptop itself. Erase and clear buttons need a second click.

### IMU calibration (for `guide`)

Do this with the node fully assembled, away from steel. Redo it if anything near the board is moved.

1. `m` shows `cal sys gyro accel mag`, each 0–3.
2. Move the node in a slow figure 8 until mag reads 3. Then hold it still in about 6 different orientations, a few seconds each, until accel reads 3.
3. `m save` when all four read 3. It's loaded at every boot from then on. `m clear` forgets it.

### IMU zero (board tilted in its mount)

Calibrate first (above). Then stand the node nose down on something you've checked is vertical with a level, hold it still, and send `zero set`. From then on that pose reads tilt 0. It only trims tilt, up to 15°; rotation about the nose is not changed. Saved, loaded at every boot. Redo it if the board moves in its mount. `zero` shows it, `zero clear` removes it.

There is no arm command. Everything after power-on is automatic:

| AGL | What happens |
|---|---|
| 20 m (3 fixes) | Arms |
| below 10 m (3 fixes) | Back to standby |
| the ceiling, 500 m by default (3 fixes) | Cuts the tether, steers |
| 100 m | Fires the chute |

It arms whenever it sits 20 m above where it was powered on, for example carried up a hill or building.

### Mode numbers

The serial monitor prints a CSV line 5 times a second. The second column is the mode:

| 0 | 1 | 5 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| boot | standby | armed | guided | chute | landed |

### Commands

Type the command and press Enter. They work only in boot, standby and landed.

| Command | What it does |
|---|---|
| `g` | GPS fix and arm status |
| `t` | Show landing target |
| `t here` | Set landing target to current GPS fix |
| `t clear` | Back to the hardcoded target |
| `t <lat> <lon>` | Set landing target to these coordinates, decimal degrees (`t 30.2849 -97.7341`) |
| `f` | Show the fin mode, and why `guide` would fly as `stabilize` |
| `f centered` / `f stabilize` / `f guide` | Set the fin mode for the fall. Back to `centered` at every power-on |
| `m` | IMU calibration status |
| `m save` / `m clear` | Save IMU calibration (all four must read 3) / forget it |
| `zero` / `zero set` / `zero clear` | IMU mount tilt trim: show / node held still nose down on a vertical reference reads tilt 0 from now on (max 15°, saved) / remove |
| `drift on` / `drift off` | Parachute wind offset for `guide`: aim upwind by the drift expected under the parachute. Off at every power-on |
| `ceiling` / `ceiling 300` | Show / set the cut altitude, 200–1609 m AGL, at least 100 m above the chute. Back to 500 m at every power-on; kept across a reset |
| `chute` / `chute 120` | Show / set the chute deploy height, 60–300 m AGL, at least 100 m below the ceiling. Back to 100 m at every power-on; kept across a reset |
| `ground` / `ground set` | Show the ground reference and the live GPS average / make the live average the ground reference now (standby, good fix, held still ~5 s). The board also sets it by itself after ~3 min of good fixes |
| `go` | Launch check: `GO`, or `NO-GO:` and the reasons. Also prints the target's distance and bearing from here; with `guide`, a target over 2 km away is NO-GO |
| `l` | List log files and flash use |
| `d` | Print the newest log |
| `d 3` | Print `/log003.csv` |
| `x` | **Erase all logs. No confirmation.** |
| anything else | Help |

### Pull a log

Each power-on starts a new file: `/log000.csv`, `/log001.csv`, ... After a flight, the flight log may not be the newest, so list first.

1. Record the monitor to a file:
   ```bash
   pio device monitor --filter log2file
   ```
2. Type `l`, find the log number, then `d <n>`. Wait for `# end`, then Ctrl+C.
3. Cut the log out of the capture:
   ```bash
   sed -n '/^# target,/,/^# end/p' platformio-device-monitor-*.log > capture.txt
   grep -v '^#' capture.txt > flight.csv     # data, column names on the first line
   grep '^#' capture.txt > notes.txt         # target, fin mode, go checks, calibration
   ```
4. In MATLAB: `T = readtable('flight.csv');`

Lines starting with `#` record the landing target and every ground change (`# fin_mode`, `# target`, `# go`, `# mag_cal`, `# parachute_wind_offset`) when it happened. Keep logs out of git: they hold the location.

Column meanings are in `README.md`, section "Log".

## Bench sketch (servo follow)

Flash with `pio run -e bench -t upload`, then open the monitor. It starts in follow mode: tip the IMU and the fins move.

Commands are one key, no Enter.

| Key | What it does |
|---|---|
| `f` | Follow mode |
| `c` | Center all fins, stop following |
| `s` | Sweep each servo +30 / -30 / 0, one at a time |
| `r` | Take the current attitude as zero |
| `+` / `-` | Gain up / down by 0.25 |
| `1` `2` `3` `4` | Jog that servo +5° |
| `!` `@` `#` `$` | Jog that servo -5° (Shift + 1-4) |
| `z` | Center, go limp, deep sleep. Press EN to wake |
| `?` | Help |

Jogging or sweeping stops follow mode. Press `f` to resume. If the IMU fails at boot, the servo commands still work.

## Demo sketch (steer to a coordinate)

For demonstrations only. The fins turn toward a GPS coordinate you set. It compares the GPS bearing to the target with the IMU compass heading, and the yaw fins (2 and 4) deflect in proportion to the difference. Fins 1 and 3 stay centered.

1. Flash with `pio run -e demo -t upload`, then open the monitor. Go outside for a GPS fix.
2. Move the board in a figure 8 until the last column (`calmag`) reads 3. Until then the heading is wrong.
3. Set a target: `t here` at the spot, then walk away, or `t 30.28 -97.73`.
4. Turn the vehicle. The fins steer toward the target. Within 3 m they center.

Commands: type the command and press Enter.

| Command | What it does |
|---|---|
| `t` | Show target, distance and bearing |
| `t here` | Target = current GPS fix |
| `t <lat> <lon>` | Target = these coordinates, decimal degrees |
| `g` | Steer toward the target (default) |
| `c` | Center fins, stop steering |
| `k <gain>` | Degrees of fin per degree of heading error (default 1) |
| `q` | Pause / resume the status lines, so you can see what you type |
| anything else | Help |

The target is not saved. A reboot clears it. With no target, no fix, or a failed IMU, the fins stay centered.

Status line, 2 times a second:
`ms, sats, lat, lon, heading, bearing, dist_m, err, yaw_cmd, calsys, calmag`

`err` is bearing minus heading: + means the target is to the right.

Settings at the top of `demo_target/demo_target.ino`:
- `YAW_SIGN`: flip to `-1.0f` if the fins steer away from the target.
- `HEADING_OFFSET`: the angle from the IMU's heading to the vehicle nose. Set this if the IMU is mounted turned.
- `TARGET_LAT` / `TARGET_LON`: a default target, so you don't have to type one.

## Sensor campaign

Builds every sketch, flashes the campaign sketch, records about 2.5 minutes of IMU and GPS data, then scores it:

```bash
cd test/hil/test_campaign
pip install -r requirements.txt     # once
python run_campaign.py --port /dev/ttyUSB0
python report.py results/<id>       # writes report.pdf
```

The `raw.log` in each results folder holds the test location. Keep it out of git.

Reflash the flight sketch afterwards.
