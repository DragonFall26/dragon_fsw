#!/usr/bin/env python3
# run the test campaign: build every env, flash campaign firmware, capture log.
# then: python report.py results/<id>
# usage: python run_campaign.py [--port /dev/ttyUSB0]

import argparse, datetime, json, os, pathlib, subprocess, sys, time
import serial

ROOT = pathlib.Path(__file__).resolve().parents[3]
PIO = os.path.expanduser("~/.platformio/penv/bin/pio")
ENVS = ["flight", "bench", "campaign"]
BAUD = 115200
CAPTURE_TIMEOUT_S = 150


def sh(cmd):
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    a = ap.parse_args()

    now = datetime.datetime.now()
    cid = "TC-" + now.strftime("%Y%m%d-%H%M")
    out = ROOT / "test" / "hil" / "test_campaign" / "results" / cid
    out.mkdir(parents=True, exist_ok=True)

    info = {"id": cid, "start": now.isoformat(timespec="seconds"), "port": a.port}
    _, info["git_head"] = sh(["git", "rev-parse", "--short", "HEAD"])
    _, info["git_status"] = sh(["git", "status", "--porcelain"])
    info["git_head"] = info["git_head"].strip()

    builds = {}
    for env in ENVS:
        print(f"build {env} ...", flush=True)
        t = time.time()
        rc, log = sh([PIO, "run", "-e", env])
        builds[env] = {"rc": rc, "s": round(time.time() - t, 1),
                       "summary": [l for l in log.splitlines() if l.startswith(("RAM:", "Flash:"))]}
        (out / f"build_{env}.log").write_text(log)
    info["builds"] = builds
    if builds["campaign"]["rc"]:
        sys.exit("campaign build failed, see build_campaign.log")

    print("upload campaign ...", flush=True)
    rc, log = sh([PIO, "run", "-e", "campaign", "-t", "upload", "--upload-port", a.port])
    (out / "upload.log").write_text(log)
    if rc:
        sys.exit("upload failed, see upload.log")

    print("capture ...", flush=True)
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = a.port, BAUD, 0.2
    s.dtr = s.rts = False
    s.open()
    s.rts = True; time.sleep(0.1); s.rts = False     # reset into a clean run
    buf, t0 = b"", time.time()
    while time.time() - t0 < CAPTURE_TIMEOUT_S:
        buf += s.read(8192)
        if b"E,done" in buf:
            buf += s.read(2048)
            break
    s.close()
    raw = buf.decode(errors="replace")
    (out / "raw.log").write_text(raw)
    info["end"] = datetime.datetime.now().isoformat(timespec="seconds")
    info["complete"] = "E,done" in raw
    (out / "run.json").write_text(json.dumps(info, indent=2))
    print(f"{'complete' if info['complete'] else 'INCOMPLETE'}: {out}")


if __name__ == "__main__":
    main()
