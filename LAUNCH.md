# DRAGON launch day

This branch holds only what flies: the flight code, the web UI and the launch profiles.
Development (tests, simulator, notes) is on `develop` and `master`.

## The day before

1. Copy `profiles/example.txt` to `profiles/<site>.txt`. Set the landing target, the expected launch point, the geofence radii, the ceiling, the chute height, the steering (`f guide`) and the wind offset. Every line is explained in the file.
2. Satellite map, with internet: `python3 webui/fetch_tiles.py <lat> <lon>` with the launch site's coordinates. Commit `webui/tiles/` and the profile.
3. Flash the board over USB **with the battery disconnected**: `pio run -e flight -t upload`. Unplug USB before reconnecting the battery. Battery and USB together is only safe if the board has a diode between USB 5 V and VIN (see `USAGE.md`).
4. Charge the battery.

## At the site

1. Laptop Bluetooth on: `rfkill unblock bluetooth`, then `bluetoothctl power on`.
2. Power DRAGON from its battery.
3. From the repo folder: `/usr/bin/python3 webui/bridge.py`. Use exactly that Python; others can't do Bluetooth.
4. Open http://localhost:8765 and pick the profile on the first page.
5. Follow the pages. Press **Set** on each one. On the launch site page, the launch position fills itself in from DRAGON's GPS: press **Set** when DRAGON is on the pad.
6. On **Review**, check every line, then **Confirm**.
7. **Launch check** must say **GO**. Read it aloud. Anything else: press **Fix** on each line, then **Check again**.
8. Launch. Bluetooth turns off for good once DRAGON is 20 m up, and the page then says "not connected". That is expected.

## If something goes wrong

- **The page says DRAGON restarted:** ceiling, chute, steering and wind offset went back to their defaults. Press **Send the settings again**, then redo **Ground zero**.
- **Not connected before launch:** is DRAGON powered? Is the bridge running? Wait 5 s after a disconnect; it reconnects by itself.
- **Without the web page:** `/usr/bin/python3 bt_term.py --file profiles/<site>.txt` sends the profile, then type `ground set` and `go`. Every page in the web UI shows the command it sends.
- **Commands and details:** `USAGE.md`. How the flight code works: `README.md`.
