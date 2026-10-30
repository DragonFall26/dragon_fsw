# laptop web ui for DRAGON: browser <-> this bridge <-> bluetooth serial <-> esp32.
# linux, stdlib only, no sudo.
#   python3 webui/bridge.py [MAC]      then open http://localhost:8765
# holds the one bluetooth connection, so bt_term.py / bt_live.py can't run at the same time.
import http.server, json, math, pathlib, socket, socketserver, sys, threading, time

MAC = sys.argv[1] if len(sys.argv) > 1 else "20:50:0D:1B:74:4A"
PORT = 8765
PAGE = pathlib.Path(__file__).with_name("index.html")

cond = threading.Condition()
state = {"connected": False, "status": None, "rate": 0.0}
lines = []          # (seq, text) of everything that isn't a status line
seq = 0
sock = None
stat_times = []

def num(v):   # board prints "nan" for unknowns; browsers can't parse NaN in JSON
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except ValueError: return None

def parse_status(t):
    p = t.split(",")
    if len(p) < 23 or not p[0].isdigit(): return None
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
        s.send(b"f\n")   # learn the fin mode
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

def send(cmd):
    with cond:
        if not sock: return False
        try:
            sock.send((cmd + "\n").encode())
            add_line(f"> {cmd}")
            cond.notify_all()
            return True
        except OSError:
            return False

class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def do_GET(self):
        if self.path == "/":
            body = PAGE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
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
                               "rate": state["rate"], "lines": [l[1] for l in new]}
                        if new: last = new[-1][0]
                    self.wfile.write(f"data: {json.dumps(msg, allow_nan=False)}\n\n".encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/cmd": return self.send_error(404)
        n = int(self.headers.get("Content-Length", 0))
        try:
            cmd = json.loads(self.rfile.read(n))["cmd"].strip()
        except (ValueError, KeyError):
            return self.send_error(400)
        ok = 0 < len(cmd) < 31 and all(32 <= ord(c) < 127 for c in cmd)   # board takes < 32 chars
        sent = ok and send(cmd)
        self.send_response(200 if sent else 409)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(json.dumps({"sent": bool(sent)}).encode())

class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True

threading.Thread(target=bt_loop, daemon=True).start()
print(f"DRAGON ui on http://localhost:{PORT}  (bluetooth {MAC}). Ctrl+C quits.")
try:
    Server(("127.0.0.1", PORT), Handler).serve_forever()   # this laptop only
except KeyboardInterrupt:
    pass
