#!/usr/bin/env python3
# score a campaign log against the requirements and write report.pdf
# usage: python report.py results/<id>
# deps: pip install -r requirements.txt

import json, math, pathlib, re, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate,
                                Spacer, Table, TableStyle)

ROOT = pathlib.Path(__file__).resolve().parents[3]

# ---------------- thresholds ----------------
IMU_RATE_HZ      = 50
STREAM_S         = 60
IMU_READ_MAX_US  = 10000      # half the 20 ms frame
PERIOD_TOL_US    = 1000
PERIOD_FRAC_MIN  = 0.99
GYRO_SD_MAX      = 0.02       # rad/s
G                = 9.81
AMAG_TOL         = 0.3        # m/s^2
QNORM_TOL        = 0.01
JUMP_DEG         = 20.0
DRIFT_MAX_DEG    = 1.0
GPS_HZ           = 10
GPS_HZ_TOL       = 0.2
UART_BYTES_S     = 38400 / 10  # 8N1, 10 bits per byte
LINK_UTIL_MAX    = 0.50
SATS_MIN         = 6
HDOP_MAX         = 2.0
V_TERM           = 49.0       # m/s, CLAUDE.md 7.2 integration
CHUTE_TOL_M      = 10.0
FALL_S           = 13.5
CFG_NAMES = ["RATE-MEAS", "RATE-NAV", "DYNMODEL", "GGA", "RMC", "GSA", "GSV", "GLL", "VTG"]

# ---------------- parse ----------------
def parse(d):
    raw = (d / "raw.log").read_text(errors="replace")
    run = json.loads((d / "run.json").read_text())
    meta, imu, nmea = {}, [], []
    for ln in raw.splitlines():
        ln = ln.strip("\r\x00")
        if ln.startswith("M,"):
            _, k, v = ln.split(",", 2)
            meta.setdefault(k, []).append(v)
        elif ln.startswith("I,"):
            f = ln.split(",")[1:]
            if len(f) == 18:
                try: imu.append([float(x) for x in f])
                except ValueError: pass
        elif ln.startswith("N,"):
            _, ms, s = ln.split(",", 2)
            nmea.append((int(ms), s))
    return run, meta, np.array(imu), nmea


def nmea_ok(s):
    m = re.match(r"^\$([^*]+)\*([0-9A-Fa-f]{2})$", s)
    if not m: return False
    c = 0
    for ch in m.group(1): c ^= ord(ch)
    return c == int(m.group(2), 16)


def utc_s(t):
    return int(t[0:2]) * 3600 + int(t[2:4]) * 60 + float(t[4:])


def dm2deg(v, hemi):
    if not v: return math.nan
    d = int(float(v) / 100); deg = d + (float(v) - d * 100) / 60
    return -deg if hemi in "SW" else deg

# ---------------- analyse ----------------
def wrapd(a):
    return (a + 180.0) % 360.0 - 180.0


def analyse(run, meta, imu, nmea):
    r = {}
    m1 = lambda k: meta.get(k, [""])[0]
    mlast = lambda k: meta.get(k, [""])[-1]

    # imu
    if len(imu):
        ms, per, rd = imu[:, 0], imu[:, 1], imu[:, 2]
        h, rl, pt = imu[:, 3], imu[:, 4], imu[:, 5]
        gyr, amag, q = imu[:, 6:9], imu[:, 9], imu[:, 10:14]
        cal = imu[-1, 14:18]
        per = per[1:]
        qn = np.linalg.norm(q, axis=1)
        # nan, or a zero quaternion: bno idle or not in fusion mode
        nan = int((np.isnan(imu[:, 3:14]).any(axis=1) | (qn < 0.5)).sum())
        zero = int((np.abs(imu[:, 3:14]) == 0).all(axis=1).sum())
        ok = ~(np.isnan(imu[:, 3:14]).any(axis=1) | (qn < 0.5))
        r["imu_valid"] = int(ok.sum())
        if ok.sum() < 2:
            ok[:] = True     # keep arrays non-empty; requirements see imu_valid == 0
        h, rl, pt, gyr, amag, qn = h[ok], rl[ok], pt[ok], gyr[ok], amag[ok], qn[ok]
        jumps = 0
        for a in (h, rl, pt):
            jumps += int((np.abs(wrapd(np.diff(a))) > JUMP_DEG).sum())
        n50 = IMU_RATE_HZ
        drift = [abs(wrapd(np.mean(a[-n50:]) - np.mean(a[:n50]))) for a in (h, rl, pt)]
        r["imu"] = dict(
            n=len(imu), nan=nan, zero=zero, dur=(ms[-1] - ms[0]) / 1000,
            per_mean=per.mean(), per_sd=per.std(), per_min=per.min(), per_max=per.max(),
            per_frac=float((np.abs(per - 1e6 / IMU_RATE_HZ) <= PERIOD_TOL_US).mean()),
            rd_mean=rd.mean(), rd_p99=np.percentile(rd, 99), rd_max=rd.max(),
            g_mean=gyr.mean(axis=0), g_sd=gyr.std(axis=0),
            a_mean=amag.mean(), a_sd=amag.std(),
            qn_min=qn.min(), qn_max=qn.max(), q_unique=len(np.unique(np.round(q, 5), axis=0)),
            jumps=jumps, drift=drift, att0=(h[0], rl[0], pt[0]), cal=cal,
            ms=ms[ok], per=per, rd=rd, gyr=gyr, h=h, rl=rl, pt=pt)

    # gps
    ok = [(ms, s) for ms, s in nmea if nmea_ok(s)]
    bad = len(nmea) - len(ok)
    types = {}
    gga, rmc = [], []
    for ms, s in ok:
        f = s.split("*")[0].split(",")
        t = f[0][3:]
        types[t] = types.get(t, 0) + 1
        if t == "GGA" and len(f) >= 10:
            gga.append(dict(ms=ms, utc=utc_s(f[1]) if f[1] else math.nan, fix=int(f[6] or 0),
                            sats=int(f[7] or 0), hdop=float(f[8] or "nan"), alt=float(f[9] or "nan"),
                            lat=dm2deg(f[2], f[3]), lon=dm2deg(f[4], f[5])))
        if t == "RMC" and len(f) >= 8:
            rmc.append(dict(ms=ms, utc=utc_s(f[1]) if f[1] else math.nan, st=f[2],
                            kn=float(f[7] or "nan")))
    g = dict(n=len(nmea), bad=bad, types=types, n_gga=len(gga), n_rmc=len(rmc))
    if rmc:
        dur = (rmc[-1]["ms"] - rmc[0]["ms"]) / 1000
        g["rate"] = (len(rmc) - 1) / dur if dur > 0 else 0
        du = np.diff([x["utc"] for x in rmc])
        g["utc_steps"] = du
        g["gaps"] = int((np.round(du, 2) != round(1 / GPS_HZ, 2)).sum())
        g["arr"] = np.diff([x["ms"] for x in rmc])
        g["spd"] = np.array([x["kn"] for x in rmc]) * 0.514444
        g["rmc_A"] = sum(x["st"] == "A" for x in rmc) / len(rmc)
    if gga:
        alt = np.array([x["alt"] for x in gga])
        lat = np.array([x["lat"] for x in gga]); lon = np.array([x["lon"] for x in gga])
        n_m = (lat - np.nanmean(lat)) * 111320.0
        e_m = (lon - np.nanmean(lon)) * 111320.0 * math.cos(math.radians(np.nanmean(lat)))
        g.update(alt=alt, alt_t=(np.array([x["ms"] for x in gga]) - gga[0]["ms"]) / 1000,
                 alt_sd=np.nanstd(alt), alt_p2p=np.nanmax(alt) - np.nanmin(alt),
                 n_m=n_m, e_m=e_m, h_sd=float(np.sqrt(np.nanvar(n_m) + np.nanvar(e_m))),
                 sats_min=min(x["sats"] for x in gga), sats_max=max(x["sats"] for x in gga),
                 hdop_mean=float(np.nanmean([x["hdop"] for x in gga])),
                 hdop_max=float(np.nanmax([x["hdop"] for x in gga])),
                 fixq=sorted(set(x["fix"] for x in gga)))
    gb = m1("gps_bytes").split(",")
    if len(gb) == 2:
        g["bytes_s"] = int(gb[0]) / (int(gb[1]) / 1000)
        g["util"] = g["bytes_s"] / UART_BYTES_S
    r["gps"] = g
    r["meta"] = {k: v for k, v in meta.items()}
    r["m1"], r["mlast"] = m1, mlast
    return r

# ---------------- requirements ----------------
REQ_TEXT = {
    "IMU-06": "Gyro noise at rest shall be ≤ 0.02 rad/s (1σ) per axis.",
    "IMU-07": "Accelerometer magnitude at rest shall read 9.81 ± 0.3 m/s².",
    "IMU-08": "Quaternion output shall be unit norm, so the nose-down fix (quaternion attitude) is available.",
    "IMU-09": "At rest, attitude shall show no discontinuities and drift < 1° over 60 s.",
}
ORDER = ["SYS", "IMU", "GPS", "MIS", "ACT", "CUT", "LOG", "PWR"]
def fmt(x, n=2): return f"{x:.{n}f}"


def requirements(run, r, flight_src):
    m1, mlast = r["m1"], r["mlast"]
    im, g = r.get("imu"), r["gps"]
    R = []
    def add(i, text, src, meth, crit, meas, res, tp=""):
        R.append(dict(id=i, text=text, src=src, meth=meth, crit=crit, meas=meas, res=res, tp=tp))

    # --- system ---
    b = run["builds"]
    add("SYS-01", "All PlatformIO environments shall build without error.", "Derived", "T",
        "rc = 0 for flight, bench, campaign",
        ", ".join(f"{k}: rc {v['rc']}" for k, v in b.items()),
        "PASS" if all(v["rc"] == 0 for v in b.values()) else "FAIL", "TP-01")
    fl = b["flight"]["summary"]
    pct = [float(re.search(r"(\d+\.\d)%", s).group(1)) for s in fl] if fl else [100, 100]
    add("SYS-02", "Flight image shall use < 50 % of RAM and of flash, to leave growth margin.",
        "Derived", "T", "RAM < 50 %, flash < 50 %", f"RAM {pct[0]} %, flash {pct[1]} %",
        "PASS" if max(pct) < 50 else "FAIL", "TP-01")

    cuts = meta_pairs(r, "cut_tether") + meta_pairs(r, "cut_para")
    hw_ok = all(c.get("out") == "0" and c.get("en") == "1" for c in cuts) and len(cuts) >= 4
    setup = re.search(r"void setup\(\)\s*\{(.*?)\n\}", flight_src, re.S).group(1)
    i_low = setup.find("digitalWrite(PIN_TETHER, LOW)")
    i_ser = setup.find("Serial.begin")
    i_dly = setup.find("delay(")
    first = 0 <= i_low < i_ser
    add("SYS-03", "Cutdown outputs (GPIO14 tether, GPIO13 parachute) shall be driven LOW from "
        "reset until commanded.", "Team", "T, I",
        "Output register LOW + output enabled at start and end of run; flight setup() drives "
        "them LOW before any other action",
        "Campaign: LOW + enabled at start and end. Flight setup(): driven LOW "
        + ("first." if first else "after Serial.begin() and a 500 ms delay; pins float, "
           "held off only by 10 kΩ pulldowns, for ~0.5 s after reset."),
        "PASS" if hw_ok and first else ("PARTIAL" if hw_ok else "FAIL"), "TP-02")
    halts = re.search(r"while\s*\(\s*(1|true)\s*\)", setup)
    add("SYS-04", "Flight software shall not halt if the IMU fails at boot; chute path stays live.",
        "Team", "I", "No unconditional wait loop in setup()",
        "found " + halts.group(0) if halts else "none found; bno.begin() failure only logs",
        "FAIL" if halts else "PASS", "TP-02")

    # --- imu ---
    ids = m1("bno_ids")
    add("IMU-01", "BNO055 shall respond on I2C at 0x29 (SDA GPIO21, SCL GPIO22, 100 kHz) with "
        "chip ID 0xA0 and sub-sensor IDs 0xFB/0x32/0x0F.", "Team", "T",
        "scan finds 0x29; IDs A0 FB 32 0F", f"scan: {m1('i2c_scan').strip()}; IDs {ids}",
        "PASS" if "0x29" in m1("i2c_scan") and ids == "A0 FB 32 0F" else "FAIL", "TP-03")
    st = dict(kv.split("=") for kv in m1("bno_status").split())
    modes = {k: dict(kv.split("=") for kv in r["meta"][k][0].split())
             for k in ("bno_mode_init", "bno_mode_stream_start", "bno_mode_stream_end") if k in r["meta"]}
    fusion = bool(modes) and all(v["opr"] == "0x0C" and v["sys"] == "5" for v in modes.values())
    self_ok = st.get("self") == "0x0F" and st.get("err") == "0"
    add("IMU-02", "BNO055 shall pass its power-on self test and run NDOF fusion from init to end "
        "of run.", "Derived", "T",
        "self test 0x0F, err 0; opr_mode 0x0C and sys status 5 at init, stream start, stream end",
        f"self test {st.get('self')}, err {st.get('err')}; "
        + ("; ".join(f"{k.replace('bno_mode_', '')}: mode {v['opr']} status {v['sys']}"
                     for k, v in modes.items()) if modes else "mode not logged"),
        "PASS" if self_ok and fusion else "FAIL", "TP-03")
    setup_src = flight_src
    rs = re.search(r"void readState\(\)\s*\{(.*?)\n\}", flight_src, re.S).group(1)
    detects = bool(re.search(r"(opr|OPR|getSystemStatus|qn|norm|== 0\.0?f?\b|getQuat)", rs))
    add("IMU-11", "Flight software shall detect an IMU that answers but is not producing fusion "
        "data, and mark the state invalid.", "Team §11", "I",
        "readState() rejects idle-mode / all-zero output, not only NaN",
        "readState() checks only isnan(). All-zero output from an idle BNO055 (seen in "
        "TC-20261013-1707) passes as valid, level attitude." if not detects else "check present",
        "PASS" if detects else "FAIL")
    if im:
        nv = r.get("imu_valid", 0)
        novalid = "no valid samples; statistic not computed"
        exp = IMU_RATE_HZ * STREAM_S
        add("IMU-03", "Attitude and body rates shall be available at 50 Hz with no invalid "
            "samples over 60 s, while GPS streams at 10 Hz.", "Team", "T",
            f"{exp} samples, 0 invalid (NaN or |q| = 0)",
            f"{im['n']} samples, {im['nan']} invalid, {im['zero']} all-zero",
            "PASS" if im["n"] >= exp * 0.995 and im["nan"] == 0 else "FAIL", "TP-04")
        add("IMU-04", "Worst-case IMU read time shall be under half the 20 ms control frame.",
            "Derived", "T", f"max < {IMU_READ_MAX_US} µs",
            f"mean {im['rd_mean']:.0f} µs, p99 {im['rd_p99']:.0f} µs, max {im['rd_max']:.0f} µs",
            "PASS" if im["rd_max"] < IMU_READ_MAX_US else "FAIL", "TP-04")
        add("IMU-05", "IMU sample period shall hold 20 ms ± 1 ms with GPS traffic present.",
            "Derived", "T", f"≥ {PERIOD_FRAC_MIN*100:.0f} % of periods within ±{PERIOD_TOL_US} µs",
            f"{im['per_frac']*100:.2f} % within; range {im['per_min']:.0f}–{im['per_max']:.0f} µs",
            "PASS" if im["per_frac"] >= PERIOD_FRAC_MIN else "FAIL", "TP-04")
        if nv == 0:
            add("IMU-06", REQ_TEXT["IMU-06"], "Derived" if "IMU-06" != "IMU-08" else "Team §7.1", "T", "-", novalid, "FAIL", "TP-04")
        else:
            add("IMU-06", "Gyro noise at rest shall be ≤ 0.02 rad/s (1σ) per axis.", "Derived", "T",
                "σ ≤ 0.02 rad/s, each axis",
                "σ x/y/z " + " / ".join(f"{v:.4f}" for v in im["g_sd"]) + " rad/s",
                "PASS" if max(im["g_sd"]) <= GYRO_SD_MAX else "FAIL", "TP-04")
        if nv == 0:
            add("IMU-07", REQ_TEXT["IMU-07"], "Derived" if "IMU-07" != "IMU-08" else "Team §7.1", "T", "-", novalid, "FAIL", "TP-04")
        else:
            add("IMU-07", "Accelerometer magnitude at rest shall read 9.81 ± 0.3 m/s².", "Derived", "T",
                "|a| mean in 9.51–10.11", f"{im['a_mean']:.3f} m/s² (σ {im['a_sd']:.3f})",
                "PASS" if abs(im["a_mean"] - G) <= AMAG_TOL else "FAIL", "TP-04")
        if nv == 0:
            add("IMU-08", REQ_TEXT["IMU-08"], "Derived" if "IMU-08" != "IMU-08" else "Team §7.1", "T", "-", novalid, "FAIL", "TP-04")
        else:
            add("IMU-08", "Quaternion output shall be unit norm, so the nose-down fix (quaternion "
                "attitude) is available.", "Team §7.1", "T", "|q| = 1 ± 0.01",
                f"|q| {im['qn_min']:.4f} to {im['qn_max']:.4f}",
                "PASS" if abs(im["qn_min"] - 1) <= QNORM_TOL and abs(im["qn_max"] - 1) <= QNORM_TOL else "FAIL",
                "TP-04")
        if nv == 0:
            add("IMU-09", REQ_TEXT["IMU-09"], "Derived" if "IMU-09" != "IMU-08" else "Team §7.1", "T", "-", novalid, "FAIL", "TP-04")
        else:
            add("IMU-09", "At rest, attitude shall show no discontinuities and drift < 1° over 60 s.",
                "Derived", "T", f"0 steps > {JUMP_DEG:.0f}°; drift < {DRIFT_MAX_DEG}° per axis",
                f"{im['jumps']} steps; drift h/r/p " + " / ".join(f"{v:.2f}" for v in im["drift"]) + "°",
                "PASS" if im["jumps"] == 0 and max(im["drift"]) < DRIFT_MAX_DEG else "FAIL", "TP-04")
    add("IMU-10", "Attitude shall be valid with the vehicle nose down (falling attitude).",
        "Team §7.1", "T", "No Euler flips while tipped about nose-down",
        "Not run: needs an operator to orient the node. Current Euler mapping is expected to "
        "hit the pitch −90° singularity (§7.1).", "NOT TESTED")

    # --- gps ---
    ver = m1("gps_ver")
    want = m1("gps_cfg_want").split()
    lay = {l: m1(f"gps_cfg_{l}").split() for l in ("ram", "bbr", "flash")}
    if "rate" in g:
        add("GPS-01", "GPS navigation solutions shall update at 10 Hz.", "Paper Tbl 1", "T",
            "10 ± 0.2 Hz over 60 s", f"{g['rate']:.2f} Hz ({g['n_rmc']} RMC in 60 s)",
            "PASS" if abs(g["rate"] - GPS_HZ) <= GPS_HZ_TOL else "FAIL", "TP-06")
    add("GPS-02", "GPS receiver shall run an airborne dynamic model.", "Team §7.2", "T",
        "NAVSPG-DYNMODEL = 6 (airborne <1g) in RAM", f"RAM value {lay['ram'][2] if len(lay['ram']) > 2 else '-'}",
        "PASS" if len(lay["ram"]) > 2 and lay["ram"][2] == "6" else "FAIL", "TP-05")
    nv = all(lay[l] == want for l in ("bbr", "flash"))
    add("GPS-03", "GPS configuration shall be stored in non-volatile memory.", "Derived", "T",
        "BBR and flash readback match the 9 flight keys",
        "BBR " + ("match" if lay["bbr"] == want else "MISMATCH") + ", flash "
        + ("match" if lay["flash"] == want else "MISMATCH")
        + ". Retention across a GPS power cycle not exercised.",
        "PARTIAL" if nv else "FAIL", "TP-05")
    ack = m1("gps_cfg_ack").split(",")
    deg, rest = float(m1("gps_rate_degraded") or 0), float(m1("gps_rate_restored") or 0)
    add("GPS-04", "Flight software shall re-apply GPS configuration at boot, confirm the ACK, and "
        "so restore 10 Hz if the receiver lost its settings.", "Derived", "T",
        "ACK received; rate 1 Hz → 10 Hz",
        f"ACK {'yes' if ack[0] == '1' else 'NO'} in {ack[1] if len(ack) > 1 else '-'} ms; "
        f"{deg:.2f} Hz → {rest:.2f} Hz",
        "PASS" if ack[0] == "1" and abs(rest - GPS_HZ) <= GPS_HZ_TOL and deg < 2 else "FAIL", "TP-05")
    if "util" in g:
        add("GPS-05", "GPS serial link load at 10 Hz shall be ≤ 50 % of 38400 baud capacity.",
            "Derived", "T", "≤ 50 % of 3840 B/s",
            f"{g['bytes_s']:.0f} B/s = {g['util']*100:.1f} %",
            "PASS" if g["util"] <= LINK_UTIL_MAX else "FAIL", "TP-06")
    tgp = dict(kv.split("=") for kv in m1("tgp").split())
    ovf = m1("gps_rx_overflow")
    add("GPS-06", "GPS data shall arrive intact: no checksum failures, no receive overflow.",
        "Derived", "T", "0 bad complete sentences; no overflow",
        f"{g['bad']} bad of {g['n']} complete; TinyGPS++ {tgp.get('failed')} failed{' (see findings)' if tgp.get('failed') != '0' else ''}; "
        f"overflow {'yes' if ovf == '1' else 'no'}",
        "PASS" if g["bad"] == 0 and ovf == "0" else "FAIL", "TP-06")
    add("GPS-07", "The flight GPS parser (TinyGPS++) shall decode position and altitude from this "
        "receiver.", "Derived", "T", "location and altitude valid",
        f"location {'valid' if tgp.get('loc_valid') == '1' else 'INVALID'}, altitude "
        f"{'valid' if tgp.get('alt_valid') == '1' else 'INVALID'}, {tgp.get('passed')} sentences parsed",
        "PASS" if tgp.get("loc_valid") == "1" and tgp.get("alt_valid") == "1" else "FAIL", "TP-06")
    if "gaps" in g:
        add("GPS-08", "No navigation epochs shall be missed over 60 s.", "Derived", "T",
            "every RMC UTC step = 0.10 s", f"{g['gaps']} irregular steps of {len(g['utc_steps'])}",
            "PASS" if g["gaps"] == 0 else "FAIL", "TP-06")
    if "sats_min" in g:
        add("GPS-09", "Static fix quality shall be ≥ 6 satellites and HDOP ≤ 2.0 (indoor, near "
            "window).", "Derived", "T", f"sats ≥ {SATS_MIN}, HDOP ≤ {HDOP_MAX}",
            f"sats {g['sats_min']}–{g['sats_max']}, HDOP mean {g['hdop_mean']:.2f} max {g['hdop_max']:.2f}, "
            f"fix quality {g['fixq']}",
            "PASS" if g["sats_min"] >= SATS_MIN and g["hdop_max"] <= HDOP_MAX else "FAIL", "TP-06")
        epoch_m = V_TERM / GPS_HZ
        used = 2 * g["alt_sd"] + epoch_m
        add("GPS-10", "Parachute shall deploy at 100 ± 10 m AGL from GPS altitude (no barometer).",
            "Paper §VII, Team", "T, A",
            "Static 2σ altitude + one epoch of descent ≤ 10 m (necessary, not sufficient)",
            f"static σ {g['alt_sd']:.2f} m, p2p {g['alt_p2p']:.1f} m; 2σ + {epoch_m:.1f} m/epoch "
            f"at {V_TERM:.0f} m/s = {used:.1f} m of ±{CHUTE_TOL_M:.0f} m. Dynamic error and latency "
            "not tested.", "PARTIAL" if used <= CHUTE_TOL_M else "FAIL", "TP-06")

    # --- not enabled / analysis ---
    tm = {k: int(v) for k, v in re.findall(r"const uint32_t (T_\w+_MS)\s*=\s*(\d+);", flight_src)}
    tsum = (tm.get("T_ARM_MS", 0) + tm.get("T_GUIDE_MS", 0)) / 1000
    add("MIS-01", "Mission events shall occur within the ~13.5 s fall from 500 m (chute before "
        "impact).", "Paper §VII", "A",
        f"chute trigger time < {FALL_S} s after release",
        f"Flight code uses fixed timers: T_ARM {tm.get('T_ARM_MS')} + T_GUIDE "
        f"{tm.get('T_GUIDE_MS')} ms = chute at {tsum:.1f} s, after impact. No GPS-altitude trigger.",
        "FAIL" if tsum >= FALL_S else "PASS")
    for i, t, s, why in [
        ("ACT-01", "Grid fins shall deflect ±45° on command through the mixer.", "Paper Tbl 1",
         "Servos not selected or enabled."),
        ("CUT-01", "Tether cutdown shall fire at 500 ± 100 m from GPS altitude.", "Paper §III.B, Team",
         "Cutdowns disabled for this campaign."),
        ("CUT-02", "Parachute nichrome shall release the chute when energized for T_CHUTE.",
         "Team", "Cutdowns disabled for this campaign."),
        ("LOG-01", "Flight data shall be logged onboard and survive power loss.", "Team §7.7",
         "Flight image not run on hardware (it would energize GPIO13 after 23 s)."),
        ("PWR-01", "Power system shall supply servos, avionics and cutdowns at peak load.",
         "Team §3", "Servos not selected; avionics powered from USB."),
    ]:
        add(i, t, s, "T", "-", why, "NOT TESTED")
    R.sort(key=lambda x: (ORDER.index(x["id"][:3]), int(x["id"][4:])))
    return R


def meta_pairs(r, k):
    return [dict(kv.split("=") for kv in v.split()) for v in r["meta"].get(k, [])]

# ---------------- plots ----------------
def plots(r, d):
    im, g, out = r.get("imu"), r["gps"], {}
    plt.rcParams.update({"font.size": 8, "axes.grid": True, "grid.alpha": 0.3,
                         "axes.spines.top": False, "axes.spines.right": False})
    if im:
        fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.4))
        ax[0].hist(im["per"] / 1000, bins=60, color="#3b6ea5")
        ax[0].axvspan(19, 21, color="#3c9a5f", alpha=0.12, label="±1 ms")
        ax[0].set_xlabel("IMU sample period (ms)"); ax[0].set_ylabel("count"); ax[0].legend()
        ax[1].hist(im["rd"] / 1000, bins=60, color="#3b6ea5")
        ax[1].axvline(IMU_READ_MAX_US / 1000, color="#c0392b", ls="--", label="limit 10 ms")
        ax[1].set_xlabel("IMU read time (ms)"); ax[1].legend()
        fig.tight_layout(); p = d / "fig_imu_timing.png"; fig.savefig(p, dpi=200); plt.close(fig)
        out["imu_timing"] = p

        t = (im["ms"] - im["ms"][0]) / 1000
        fig, ax = plt.subplots(2, 1, figsize=(7.2, 3.6), sharex=True)
        for k, (lab, c) in enumerate(zip(("p (x)", "q (y)", "r (z)"), ("#3b6ea5", "#e08a1e", "#3c9a5f"))):
            ax[0].plot(t, im["gyr"][:, k], lw=0.6, label=lab, color=c)
        ax[0].set_ylabel("rate (rad/s)"); ax[0].legend(ncol=3, loc="upper right")
        for a, lab, c in ((im["h"], "heading", "#3b6ea5"), (im["rl"], "roll", "#e08a1e"),
                          (im["pt"], "pitch", "#3c9a5f")):
            ax[1].plot(t, wrapd(a - a[0]), lw=0.8, label=lab, color=c)
        ax[1].set_ylabel("Δ attitude from t=0 (°)"); ax[1].set_xlabel("time (s)")
        ax[1].legend(ncol=3, loc="upper right")
        fig.tight_layout(); p = d / "fig_imu_rest.png"; fig.savefig(p, dpi=200); plt.close(fig)
        out["imu_rest"] = p

    if "alt" in g:
        fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.6), gridspec_kw={"width_ratios": [1.6, 1]})
        ax[0].plot(g["alt_t"], g["alt"] - np.nanmean(g["alt"]), lw=0.8, color="#3b6ea5")
        ax[0].axhspan(-CHUTE_TOL_M, CHUTE_TOL_M, color="#3c9a5f", alpha=0.08, label="±10 m chute tol.")
        ax[0].set_xlabel("time (s)"); ax[0].set_ylabel("altitude − mean (m)"); ax[0].legend(loc="upper right")
        ax[0].set_ylim(-12, 12)
        ax[1].scatter(g["e_m"], g["n_m"], s=3, color="#3b6ea5")
        lim = max(1.0, np.nanmax(np.abs(np.concatenate([g["e_m"], g["n_m"]]))) * 1.2)
        ax[1].set_xlim(-lim, lim); ax[1].set_ylim(-lim, lim); ax[1].set_aspect("equal")
        ax[1].set_xlabel("east (m)"); ax[1].set_ylabel("north (m)")
        fig.tight_layout(); p = d / "fig_gps_static.png"; fig.savefig(p, dpi=200); plt.close(fig)
        out["gps_static"] = p

    if "arr" in g:
        fig, ax = plt.subplots(1, 1, figsize=(7.2, 2.2))
        ax.hist(g["arr"], bins=40, color="#3b6ea5")
        ax.set_xlabel("time between RMC sentences at the ESP32 (ms)"); ax.set_ylabel("count")
        fig.tight_layout(); p = d / "fig_gps_epoch.png"; fig.savefig(p, dpi=200); plt.close(fig)
        out["gps_epoch"] = p
    return out

# ---------------- pdf ----------------
RES_COL = {"PASS": "#2e7d4f", "FAIL": "#b03a2e", "PARTIAL": "#b7791f", "NOT TESTED": "#6b7280"}


def fonts():
    base = pathlib.Path("/usr/share/fonts/truetype/dejavu")
    try:
        pdfmetrics.registerFont(TTFont("Sans", str(base / "DejaVuSans.ttf")))
        pdfmetrics.registerFont(TTFont("Sans-B", str(base / "DejaVuSans-Bold.ttf")))
        pdfmetrics.registerFont(TTFont("Mono", str(base / "DejaVuSansMono.ttf")))
        pdfmetrics.registerFontFamily("Sans", normal="Sans", bold="Sans-B")
        return "Sans", "Sans-B", "Mono"
    except Exception:
        return "Helvetica", "Helvetica-Bold", "Courier"


def build_pdf(run, r, R, figs, d):
    F, FB, FM = fonts()
    ss = getSampleStyleSheet()
    S = lambda name, **k: ParagraphStyle(name, parent=ss["Normal"], **{"fontName": F, **k})
    body = S("b", fontSize=9, leading=12)
    small = S("s", fontSize=7.5, leading=9.5)
    smallb = S("sb", fontSize=7.5, leading=9.5, fontName=FB)
    h1 = S("h1", fontSize=13, leading=16, fontName=FB, spaceBefore=10, spaceAfter=6,
           textColor=colors.HexColor("#1f3a5f"))
    h2 = S("h2", fontSize=10.5, leading=13, fontName=FB, spaceBefore=8, spaceAfter=4,
           textColor=colors.HexColor("#1f3a5f"))
    title = S("t", fontSize=18, leading=22, fontName=FB, alignment=TA_CENTER)
    sub = S("st", fontSize=11, leading=14, alignment=TA_CENTER, textColor=colors.HexColor("#444444"))
    cap = S("c", fontSize=8, leading=10, textColor=colors.HexColor("#555555"))
    m1 = r["m1"]
    im, g = r.get("imu"), r["gps"]
    cid = run["id"]

    def grid(rows, widths, header=True, style=small):
        data = [[c if not isinstance(c, str) else Paragraph(c, smallb if header and i == 0 else style)
                 for c in row] for i, row in enumerate(rows)]
        t = Table(data, colWidths=widths, repeatRows=1 if header else 0)
        ts = [("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#b8c2cc")),
              ("VALIGN", (0, 0), (-1, -1), "TOP"),
              ("LEFTPADDING", (0, 0), (-1, -1), 3), ("RIGHTPADDING", (0, 0), (-1, -1), 3),
              ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2)]
        if header:
            ts.append(("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e6ecf2")))
        t.setStyle(TableStyle(ts))
        return t

    def kv(rows, w=(1.9 * inch, 5.1 * inch)):
        return grid(rows, w, header=False)

    def res_cell(res):
        return Paragraph(f'<font color="{RES_COL[res]}"><b>{res}</b></font>', small)

    counts = {k: sum(x["res"] == k for x in R) for k in RES_COL}
    story = []

    # title block
    story += [Spacer(1, 0.5 * inch), Paragraph("DRAGON Flight Software", title), Spacer(1, 4),
              Paragraph("Avionics Bench Test Report: IMU and GPS", sub), Spacer(1, 18)]
    dirty = [l[3:] for l in run["git_status"].splitlines() if l.strip()]
    story.append(kv([
        ["Document", cid],
        ["Date", run["start"].replace("T", " ") + " (local)"],
        ["Revision", "A, initial release"],
        ["Test conductor", "Claude Code (automated run); hardware set up by the DRAGON team"],
        ["Software under test", f"dragon_fsw @ {run['git_head']} plus uncommitted changes: "
                                + ", ".join(dirty)],
        ["Campaign firmware", "test/hil/test_campaign/campaign.ino (env: campaign)"],
        ["Raw data", f"test/hil/test_campaign/results/{cid}/"],
    ]))
    story.append(Spacer(1, 14))

    story.append(Paragraph("1. Summary", h1))
    summ = [["Result", "Count"]] + [[res_cell(k), str(v)] for k, v in counts.items()]
    story.append(grid(summ, [1.4 * inch, 0.8 * inch]))
    story.append(Spacer(1, 8))
    fails = [x for x in R if x["res"] == "FAIL"]
    parts = [x for x in R if x["res"] == "PARTIAL"]
    hw = [x for x in R if x["id"][:3] in ("IMU", "GPS") and x["res"] in ("PASS", "FAIL")]
    hw_fail = [x["id"] for x in hw if x["res"] == "FAIL"]
    if hw_fail:
        head = f"<b>IMU/GPS bench tests: {len(hw) - len(hw_fail)} of {len(hw)} pass</b> ({', '.join(hw_fail)} failed)."
    else:
        head = f"<b>IMU/GPS: all {len(hw)} bench-testable requirements pass.</b>"
    bullets = [head + (f" The BNO055 delivered {im['n']} samples at 50 Hz, {im['nan']} invalid. " if im else " ")
               + f"The GPS held {g.get('rate', 0):.2f} Hz with {g.get('gaps', '?')} missed epochs, "
               "with both sensors running together."]
    if fails:
        bullets.append("<b>Failed:</b> " + "; ".join(f"{x['id']} ({x['text'].rstrip('.')})" for x in fails) + ".")
    if parts:
        bullets.append("<b>Partial:</b> " + ", ".join(x["id"] for x in parts)
                       + ". Each is verified only up to what a static bench can show; see the matrix.")
    bullets.append(f"<b>Not tested:</b> {counts['NOT TESTED']} requirements. Servos and cutdowns "
                   "were disabled for this campaign, and the nose-down check needs an operator.")
    for b in bullets:
        story.append(Paragraph("• " + b, body)); story.append(Spacer(1, 3))

    story.append(Paragraph("2. Scope and configuration", h1))
    story.append(Paragraph("2.1 Unit under test", h2))
    story.append(kv([
        ["Flight computer", f"{m1('chip')}, {m1('cpu_mhz')} MHz, {m1('flash_mb')} MB flash, "
                            f"Arduino-ESP32 SDK {m1('sdk')}"],
        ["IMU", f"BNO055 (GY-BNO055 clone), I2C 0x29, 100 kHz, firmware {m1('bno_rev')}"],
        ["GPS", f"Sold as u-blox NEO-M8N. Reports {m1('gps_ver')}: a u-blox <b>M10</b>. "
                "UART1 38400 baud; TX→GPIO32 (orange), RX←GPIO33 (yellow)"],
        ["Servos", "Not connected (not yet selected). Servo pins not driven by campaign firmware"],
        ["Cutdowns", "Disabled. GPIO14 and GPIO13 driven LOW for the whole run"],
        ["Power", "USB from the test laptop"],
        ["Environment", "Indoors, static, board at rest on a bench; GPS antenna near a window"],
    ]))
    story.append(Paragraph("2.2 Methods and sources", h2))
    story.append(kv([
        ["T  Test", "Measured on hardware during this campaign"],
        ["A  Analysis", "Computed from code constants or the descent model"],
        ["I  Inspection", "Read from source code"],
        ["Paper", "DRAGON High Altitude Balloon Payload Drop paper (mission authority)"],
        ["Team", "Team decisions and working notes (CLAUDE.md, §n = section)"],
        ["Derived", "Threshold set for this campaign to make a qualitative need testable. "
                    "<b>Pending team approval.</b>"],
    ]))

    story.append(PageBreak())
    story.append(Paragraph("3. Requirements verification matrix", h1))
    hdr = ["ID", "Requirement", "Source", "Meth.", "Criterion", "Measured", "Result"]
    rows = [hdr] + [[x["id"], x["text"], x["src"], x["meth"], x["crit"], x["meas"], res_cell(x["res"])]
                    for x in R]
    W = [0.55, 1.69, 0.6, 0.44, 1.3, 1.95, 0.72]
    t = grid(rows, [w * inch for w in W])
    story.append(t)

    story.append(PageBreak())
    story.append(Paragraph("4. Test procedures executed", h1))
    tps = [
        ("TP-01 Build", "run_campaign.py builds the flight, bench and campaign environments with "
         "PlatformIO and records the return code and memory use of each."),
        ("TP-02 Safe state", "Campaign firmware drives GPIO14 and GPIO13 LOW as its first action, then "
         "reads back the GPIO output and output-enable registers at the start and end of the run. "
         "dragon_flight.ino setup() is inspected for pin order and for wait loops."),
        ("TP-03 IMU static", "I2C bus scan; read chip ID and sub-sensor IDs directly; bno.begin(); "
         "read system status, self-test result and firmware revision."),
        ("TP-04 IMU stream", "60 s at a 50 Hz schedule. Each sample reads Euler, gyro, accelerometer "
         "and quaternion, and records read time and the period since the previous sample. Runs "
         "concurrently with TP-06, so timing includes GPS traffic. Board at rest."),
        ("TP-05 GPS config", "Poll UBX-MON-VER. Read all nine flight keys back from the RAM, BBR and "
         "flash layers with UBX-CFG-VALGET. Measure the as-found rate, force RAM to 1 Hz, call the "
         "flight gpsConfig() from gps_cfg.h, and measure again."),
        ("TP-06 GPS stream", "60 s concurrent with TP-04. Every NMEA sentence is time-stamped and "
         "logged, and also fed to TinyGPS++ as the flight code does. Host checks checksums, "
         "update rate, UTC continuity, fix quality, static scatter and link load."),
    ]
    story.append(grid([["Procedure", "Steps"]] + [[a, b] for a, b in tps], [1.3 * inch, 5.7 * inch]))

    story.append(Paragraph("5. Detailed results", h1))
    if im:
        story.append(Paragraph("5.1 IMU timing", h2))
        story.append(Image(str(figs["imu_timing"]), width=7.0 * inch, height=7.0 * inch * 2.4 / 7.2))
        story.append(Paragraph(
            f"Figure 1. Left: sample period, mean {im['per_mean']:.0f} µs, σ {im['per_sd']:.0f} µs. "
            f"Right: time to read Euler + gyro + accel + quaternion, mean {im['rd_mean']/1000:.2f} ms. "
            "The flight loop reads only Euler + gyro, so its read time is lower.", cap))
        story.append(Paragraph("5.2 IMU at rest", h2))
        story.append(Image(str(figs["imu_rest"]), width=7.0 * inch, height=7.0 * inch * 3.6 / 7.2))
        story.append(Paragraph(
            "Figure 2. Body rates and attitude change over 60 s at rest. Gyro bias x/y/z "
            + " / ".join(f"{v:+.4f}" for v in im["g_mean"]) + " rad/s. Final calibration "
            f"sys/gyr/acc/mag = {'/'.join(str(int(c)) for c in im['cal'])} (0–3).", cap))
    if "alt" in g:
        story.append(KeepTogether([
            Paragraph("5.3 GPS static scatter", h2),
            Image(str(figs["gps_static"]), width=7.0 * inch, height=7.0 * inch * 2.6 / 7.2),
            Paragraph(f"Figure 3. Left: altitude about its mean, σ {g['alt_sd']:.2f} m, peak to "
                      f"peak {g['alt_p2p']:.1f} m. Right: horizontal position about its mean, "
                      f"RMS {g['h_sd']:.2f} m. Absolute coordinates are withheld from this report "
                      "and kept in raw.log.", cap)]))
    if "arr" in g:
        story.append(KeepTogether([
            Paragraph("5.4 GPS epoch arrival", h2),
            Image(str(figs["gps_epoch"]), width=7.0 * inch, height=7.0 * inch * 2.2 / 7.2),
            Paragraph(f"Figure 4. Time between RMC sentences as received by the ESP32: mean "
                      f"{np.mean(g['arr']):.1f} ms, range {np.min(g['arr']):.0f}–{np.max(g['arr']):.0f} ms. "
                      f"Sentences: " + ", ".join(f"{k} {v}" for k, v in sorted(g['types'].items()))
                      + f". Reported ground speed at rest: mean {np.nanmean(g['spd']):.2f} m/s, "
                      f"max {np.nanmax(g['spd']):.2f} m/s. The UTC time tags step exactly 0.100 s "
                      f"(GPS-08), so the spread is in delivery, not in the solution. At {V_TERM:.0f} m/s, "
                      f"{max(100 - np.min(g['arr']), np.max(g['arr']) - 100):.0f} ms of extra delay is "
                      f"{V_TERM * max(100 - np.min(g['arr']), np.max(g['arr']) - 100) / 1000:.1f} m of altitude.", cap)]))

    story.append(Paragraph("6. Findings and open items", h1))
    st = dict(kv_.split("=") for kv_ in m1("bno_status").split())
    tgp = dict(kv_.split("=") for kv_ in m1("tgp").split())
    findings = []
    if tgp.get("failed", "0") != "0":
        findings.append(("F-2", "Observation",
            f"TinyGPS++ counted {tgp.get('failed')} checksum failure. The host found 0 bad complete "
            "sentences, so this is the partial sentence cut off when the stream started mid-line. "
            "Expected once per start-up; not a data integrity problem."))
    findings += [
        ("F-3", "Open, safety",
         "dragon_flight.ino drives the cutdown pins LOW only after Serial.begin() and a 500 ms "
         "delay. Until then they float and only the 10 kΩ gate pulldowns hold the MOSFETs off. "
         "Move the two pinMode/digitalWrite lines to the first lines of setup(). Separately, "
         "GPIO14 is reported to output a PWM signal during ESP32 boot. Put a scope on the "
         "tether-cutdown gate through a power-on reset before connecting nichrome."),
        ("F-4", "Open, mission",
         "MIS-01: chute fires on a fixed 23 s timer, after the ~13.5 s fall. It needs a "
         "GPS-altitude trigger with the timer as backup only (CLAUDE.md §7.2). The GPS now "
         "supports this: 10 Hz, airborne model."),
        ("F-5", "Open, test gap",
         "GPS-10 shows only that static GPS noise fits inside the ±10 m chute tolerance. "
         "GPS altitude error and latency at 49 m/s descent are untested and could use up most "
         "of the budget. Consider a drive or drone test, or a pre-drop comparison against a "
         "known altitude."),
        ("F-6", "Open, test gap",
         "IMU-10 nose-down attitude not run. With Euler angles it is expected to fail (pitch "
         "−90° singularity). Fix by quaternion attitude or by remounting the sensor (CLAUDE.md "
         "§7.1), then run with an operator tipping the node nose down."),
        ("F-7", "Note",
         "The GPS module is a u-blox M10, not an M8N as sold. Only UBX-CFG-VALSET/VALGET "
         "configure it; the M8 messages (CFG-RATE, CFG-NAV5, CFG-MSG) are ignored. Any code "
         "copied from M8 tutorials or the iccode branch must be checked."),
        ("F-8", "Open, test gap",
         "GPS-03: settings are stored in BBR and flash, but retention across a full GPS power "
         "cycle was not exercised. Repeat TP-05 after unplugging the board; gpsConfig() covers "
         "the flight regardless."),
    ]
    notes = d / "notes.json"
    if notes.exists():
        findings = json.loads(notes.read_text()) + findings
    findings = [(f"F-{i + 1}", t, txt) for i, (_, t, txt) in enumerate(findings)]
    story.append(grid([["ID", "Type", "Description"]] + [list(f) for f in findings],
                      [0.45 * inch, 1.0 * inch, 5.55 * inch]))

    story.append(Paragraph("7. Reproducing this campaign", h1))
    story.append(Paragraph(
        "With the ESP32 on USB, IMU and GPS wired as in §2.1, and the board at rest:", body))
    story.append(Spacer(1, 4))
    code = S("code", fontName=FM, fontSize=8, leading=10, backColor=colors.HexColor("#f2f4f7"),
             borderPadding=5)
    story.append(Paragraph(
        "pip install -r test/hil/test_campaign/requirements.txt<br/>"
        "python test/hil/test_campaign/run_campaign.py --port /dev/ttyUSB0<br/>"
        "python test/hil/test_campaign/report.py test/hil/test_campaign/results/&lt;id&gt;", code))
    story.append(Spacer(1, 6))
    story.append(Paragraph(
        "The campaign leaves campaign firmware on the board. Restore the bench sketch with "
        "<font name='%s'>pio run -e bench -t upload</font>." % FM, body))

    def deco(c, doc):
        c.saveState()
        c.setFont(F, 7.5); c.setFillColor(colors.HexColor("#666666"))
        c.drawString(0.6 * inch, 0.45 * inch, f"DRAGON FSW  ·  {cid}  ·  Rev A")
        c.drawRightString(letter[0] - 0.6 * inch, 0.45 * inch, f"Page {doc.page}")
        c.restoreState()

    doc = SimpleDocTemplate(str(d / "report.pdf"), pagesize=letter, leftMargin=0.6 * inch,
                            rightMargin=0.6 * inch, topMargin=0.6 * inch, bottomMargin=0.7 * inch,
                            title=f"DRAGON FSW Test Report {cid}", author="DRAGON team")
    doc.build(story, onFirstPage=deco, onLaterPages=deco)
    return d / "report.pdf"


def main():
    d = pathlib.Path(sys.argv[1]).resolve()
    run, meta, imu, nmea = parse(d)
    r = analyse(run, meta, imu, nmea)
    R = requirements(run, r, (ROOT / "dragon_flight" / "dragon_flight.ino").read_text())
    (d / "results.json").write_text(json.dumps(R, indent=2, ensure_ascii=False))
    figs = plots(r, d)
    pdf = build_pdf(run, r, R, figs, d)
    for x in R:
        print(f"{x['id']:7} {x['res']:10} {x['meas']}")
    print(pdf)


if __name__ == "__main__":
    main()
