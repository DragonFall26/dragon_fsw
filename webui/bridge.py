# laptop web ui for DRAGON: browser <-> this bridge <-> bluetooth serial <-> esp32.
# linux, stdlib only, no sudo.
#   /usr/bin/python3 webui/bridge.py [MAC]      then open http://localhost:8765
#   (system python: conda/miniforge python has no bluetooth sockets)
# holds the one bluetooth connection, so bt_term.py / bt_live.py can't run at the same time.
import http.server, json, math, pathlib, re, socket, socketserver, sys, threading, time, urllib.parse

MAC = sys.argv[1] if len(sys.argv) > 1 else "20:50:0D:1B:74:4A"
PORT = 8765
DUMP_TRIES = 3      # a dump whose size is wrong is retried this many times in all
HERE = pathlib.Path(__file__).parent
PAGES = {"/": "simple.html", "/simple": "simple.html", "/advanced": "advanced.html"}
TILES = HERE / "tiles"                 # satellite tiles, {z}/{x}/{y}.jpg, from fetch_tiles.py
PROFILES = HERE.parent / "profiles"    # launch profiles: board commands, one per line
# read-only commands the pages may ask in the background, without filling the console
QUERIES = {"g", "m", "ground", "t", "c", "f", "ceiling", "chute", "zero", "go"}

cond = threading.Condition()
state = {"connected": False, "status": None, "rate": 0.0, "dl": None}   # dl: download progress
lines = []          # (seq, text) of everything that isn't a status line
seq = 0
sock = None
stat_times = []
capture = None      # {"lines": [], "end": regex, "done": Event} while a command's reply is collected
cap_lock = threading.Lock()   # one capture at a time
dump_cache = {}     # log number -> (size, lines)

def num(v):   # board prints "nan" for unknowns; browsers can't parse NaN in JSON
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except ValueError: return None

def parse_status(t):
    p = t.split(",")
    if len(p) != 23 or not p[0].isdigit(): return None   # log rows in a dump have 30+ fields
    v = [num(x) for x in p]
    if None in v[0:6]: return None
    w, x, y, z = v[2:6]
    nose = (1 - 2*(y*y + z*z), 2*(x*y + w*z), 2*(x*z - w*y))   # body x in NED
    side = (2*(x*y - w*z), 1 - 2*(x*x + z*z), 2*(y*z + w*x))   # body y in NED
    return {
        "ms": v[0], "mode": int(v[1]), "q": [w, x, y, z],
        "tilt": math.degrees(math.acos(max(-1, min(1, nose[2])))),
        "lean": (math.degrees(math.atan2(nose[1], nose[0])) + 360) % 360,
        "spin": (math.degrees(math.atan2(side[1], side[0])) + 360) % 360,
        "cmd": v[6:9], "fins": v[9:13],
        "lat": v[13], "lon": v[14], "alt": v[15], "vz": v[16], "vacc": v[17], "sats": v[18],
        "agl": v[19], "drop": v[20], "h_est": v[21], "acc": v[22],
    }

def add_line(text):
    global seq
    seq += 1
    lines.append((seq, text))
    del lines[:-500]

def bt_loop():
    global sock
    while True:
        s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        s.settimeout(10)
        try:
            s.connect((MAC, 1))
            s.settimeout(None)
        except OSError as e:
            with cond:
                add_line(f"[bridge] can't connect ({e}), retrying in 5 s")
                cond.notify_all()
            s.close()
            time.sleep(5)
            continue
        with cond:
            sock = s
            state["connected"] = True
            add_line(f"[bridge] connected to {MAC}")
            cond.notify_all()
        s.send(b"f\nt\nc\nceiling\nchute\nzero\n")   # the advanced page learns its panels from these replies
        buf = b""
        try:
            while True:
                d = s.recv(4096)
                if not d: break
                buf += d
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    t = raw.decode(errors="replace").rstrip("\r")
                    st = parse_status(t)
                    with cond:
                        if capture is not None and not st:
                            capture["lines"].append(t)
                            if state["dl"] is not None: state["dl"]["bytes"] += len(raw) + 1
                            if capture["end"].match(t): capture["done"].set()
                            cond.notify_all()
                            continue
                        if st:
                            now = time.time()
                            stat_times[:] = [x for x in stat_times if now - x < 2] + [now]
                            state["status"] = st
                            state["rate"] = (len(stat_times) - 1) / 2
                        elif t.strip():
                            add_line(t)
                        cond.notify_all()
        except OSError:
            pass
        with cond:
            sock = None
            state["connected"] = False
            add_line("[bridge] disconnected (armed, powered off or out of range), retrying")
            cond.notify_all()
        s.close()
        time.sleep(5)

def send(cmd, echo=True):
    with cond:
        if not sock: return False
        try:
            sock.send((cmd + "\n").encode())
            if echo: add_line(f"> {cmd}")
            cond.notify_all()
            return True
        except OSError:
            return False

def collect(cmd, end, timeout):
    """send cmd, return the reply lines up to the one matching end (inclusive), or None"""
    global capture
    with cap_lock:
        cap = {"lines": [], "end": re.compile(end), "done": threading.Event()}
        with cond:
            if not sock: return None
            capture = cap
        try:
            if not send(cmd): return None
            if not cap["done"].wait(timeout): return None
            return cap["lines"]
        finally:
            with cond:
                capture = None
                state["dl"] = None
                cond.notify_all()

def query(cmd, wait):
    """send cmd and return every reply line that arrives within wait seconds, or None"""
    global capture
    with cap_lock:
        cap = {"lines": [], "end": re.compile(r"(?!)"), "done": threading.Event()}
        with cond:
            if not sock: return None
            capture = cap
        try:
            if not send(cmd, echo=False): return None
            time.sleep(wait)
            return list(cap["lines"])
        finally:
            with cond:
                capture = None
                cond.notify_all()

def profile_lines(text):
    """board commands from a profile: # starts a comment, blank lines skipped"""
    out = []
    for l in text.splitlines():
        l = l.split("#", 1)[0].strip()
        if l: out.append(l)
    return out

def profile_name(name):
    return re.fullmatch(r"[A-Za-z0-9_-]{1,40}", name or "") is not None

def list_logs():
    r = collect("l", r"^(used \d+ of \d+ bytes|ERR)", 8)
    if r is None: return None
    logs = [{"n": int(m.group(1)), "name": m.group(0).split()[0], "size": int(m.group(2))}
            for m in (re.match(r"^log(\d+)\.csv (\d+)$", l) for l in r) if m]
    u = re.match(r"^used (\d+) of (\d+) bytes", r[-1])
    return {"logs": logs, "used": int(u.group(1)) if u else None, "total": int(u.group(2)) if u else None}

def dump_log(n, size):
    """whole log or None. bluetooth can drop a chunk, so the byte count must match the file size"""
    if n in dump_cache and dump_cache[n][0] == size: return dump_cache[n][1]
    for attempt in range(DUMP_TRIES):
        with cond:
            state["dl"] = {"n": n, "bytes": 0, "size": size}
        r = collect(f"d {n}", r"^(# end|ERR)", 30 + size / 4000)   # ~11 KB/s measured, generous
        if r is None or not r or r[-1] != "# end": return None
        lines = r[:-1]
        got = sum(len(l.encode()) + 1 for l in lines)
        if got in (size, size + 1):   # +1: last line without a newline
            dump_cache[n] = (size, lines)
            return lines
        with cond:
            add_line(f"[bridge] log{n:03d}: got {got} of {size} bytes, transfer dropped data, retrying")
            cond.notify_all()
    return None

class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        if path in PAGES:
            self.file((HERE / PAGES[path]).read_bytes(), "text/html; charset=utf-8")
        elif path.startswith("/tiles/"):
            m = re.fullmatch(r"/tiles/(\d{1,2})/(\d{1,7})/(\d{1,7})\.jpg", path)
            f = TILES / m.group(1) / m.group(2) / (m.group(3) + ".jpg") if m else None
            if not f or not f.is_file(): return self.send_error(404)
            self.file(f.read_bytes(), "image/jpeg", cache=True)
        elif path == "/profiles":
            names = sorted(p.stem for p in PROFILES.glob("*.txt")) if PROFILES.is_dir() else []
            self.reply(200, {"profiles": names})
        elif path == "/profile":
            name = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query).get("name", [""])[0]
            f = PROFILES / (name + ".txt")
            if not profile_name(name) or not f.is_file(): return self.reply(404, {"error": "no such profile"})
            text = f.read_text()
            self.reply(200, {"name": name, "text": text, "commands": profile_lines(text)})
        elif self.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            last = max(0, seq - 100)   # a new page gets recent history
            try:
                while True:
                    with cond:
                        cond.wait(timeout=0.25)
                        new = [l for l in lines if l[0] > last]
                        msg = {"connected": state["connected"], "status": state["status"],
                               "rate": state["rate"], "dl": state["dl"], "lines": [l[1] for l in new]}
                        if new: last = new[-1][0]
                    self.wfile.write(f"data: {json.dumps(msg, allow_nan=False)}\n\n".encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif self.path == "/logs":
            r = list_logs()
            if r is None: return self.reply(409, {"error": "no answer: not connected, or not in standby/landed"})
            self.reply(200, r)
        elif self.path.startswith("/log?"):
            q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
            try:
                n, size, kind = int(q["n"][0]), int(q["size"][0]), q.get("kind", ["data"])[0]
            except (KeyError, ValueError):
                return self.send_error(400)
            log_lines = dump_log(n, size)
            if log_lines is None: return self.reply(409, {"error": "download failed: timed out, or bluetooth kept dropping data (see console)"})
            if kind == "notes":
                body, name, ctype = "\n".join(l for l in log_lines if l.startswith("#")) + "\n", f"DRAGON_log{n:03d}_notes.txt", "text/plain"
            elif kind == "view":
                data = [l for l in log_lines if l and not l.startswith("#")]
                rows = data[1:]
                ms = [int(r.split(",")[0]) for r in rows if r.split(",")[0].isdigit()]
                return self.reply(200, {"notes": [l for l in log_lines if l.startswith("#")], "header": data[0] if data else "",
                                        "rows": len(rows), "t0": ms[0] / 1000 if ms else None, "t1": ms[-1] / 1000 if ms else None,
                                        "head": rows[:5], "tail": rows[-5:]})
            else:   # data: column names + rows, straight into MATLAB readtable
                body, name, ctype = "\n".join(l for l in log_lines if l and not l.startswith("#")) + "\n", f"DRAGON_log{n:03d}.csv", "text/csv"
            b = body.encode()
            self.send_response(200)
            self.send_header("Content-Type", ctype + "; charset=utf-8")
            self.send_header("Content-Disposition", f'attachment; filename="{name}"')
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        else:
            self.send_error(404)

    def file(self, body, ctype, cache=False):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        if cache: self.send_header("Cache-Control", "max-age=86400")
        self.end_headers()
        self.wfile.write(body)

    def body(self):
        n = int(self.headers.get("Content-Length", 0))
        try: return json.loads(self.rfile.read(n))
        except ValueError: return None

    def reply(self, code, obj):
        b = json.dumps(obj, allow_nan=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_POST(self):
        b = self.body()
        if not isinstance(b, dict): return self.send_error(400)
        if self.path == "/cmd":
            cmd = str(b.get("cmd", "")).strip()
            sent = cmd_ok(cmd) and send(cmd)
            return self.reply(200 if sent else 409, {"sent": bool(sent)})
        if self.path == "/query":   # background read: reply lines, not echoed to the console
            cmd = str(b.get("cmd", "")).strip()
            if cmd not in QUERIES: return self.reply(400, {"error": "not a read-only command"})
            r = query(cmd, 1.5 if cmd == "go" else 0.6)
            if r is None: return self.reply(409, {"error": "not connected"})
            return self.reply(200, {"lines": r})
        if self.path == "/run":     # a setting: sent, echoed, replies returned too
            cmd = str(b.get("cmd", "")).strip()
            if not cmd_ok(cmd): return self.reply(400, {"error": "bad command"})
            with cond:
                add_line(f"> {cmd}")
                cond.notify_all()
            r = query(cmd, 0.8)
            if r is None: return self.reply(409, {"error": "not connected"})
            with cond:
                for l in r: add_line(l)
                cond.notify_all()
            return self.reply(200, {"lines": r, "ok": not any(l.startswith("ERR") for l in r)})
        if self.path == "/profile/save":
            name, text = str(b.get("name", "")), str(b.get("text", ""))
            if not profile_name(name): return self.reply(400, {"error": "name: letters, digits, - and _ only"})
            PROFILES.mkdir(exist_ok=True)
            (PROFILES / (name + ".txt")).write_text(text)
            return self.reply(200, {"saved": f"profiles/{name}.txt"})
        self.send_error(404)

def cmd_ok(cmd):
    return 0 < len(cmd) < 64 and all(32 <= ord(c) < 127 for c in cmd)   # board takes 63 chars

class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True

threading.Thread(target=bt_loop, daemon=True).start()
print(f"DRAGON ui on http://localhost:{PORT}  (bluetooth {MAC}). Ctrl+C quits.")
try:
    Server(("127.0.0.1", PORT), Handler).serve_forever()   # this laptop only
except KeyboardInterrupt:
    pass
