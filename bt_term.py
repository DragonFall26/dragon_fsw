# bluetooth terminal for the flight sketch (DRAGON). linux, no sudo, no pairing.
# usage: /usr/bin/python3 bt_term.py [MAC] [--csv] [--file profiles/<name>.txt]
#   type commands, Enter. Ctrl+C to quit.
#   --file sends a launch profile first: one board command per line, # comments,
#   waits for each reply and stops at the first ERR. then the terminal stays open.
#   without --csv the 5 Hz status lines are hidden so replies are readable.
#   MAC: the board's bluetooth address (bluetoothctl scan on, look for DRAGON).
#   default is the bench board's.
import socket, sys, threading, time

args = sys.argv[1:]
prof = None
if "--file" in args:
    i = args.index("--file")
    if i + 1 >= len(args): sys.exit("--file needs a path")
    prof = args[i + 1]
    del args[i:i + 2]
MAC = next((a for a in args if not a.startswith("--")), "20:50:0D:1B:74:4A")
REPLY_S = 0.8   # wait this long for a command's reply
CH = 1   # rfcomm channel BluetoothSerial listens on
show_csv = "--csv" in sys.argv

s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
s.settimeout(10)
try:
    s.connect((MAC, CH))
    s.settimeout(None)
except OSError as e:
    sys.exit(f"can't connect to {MAC}: {e}\n"
             "powered on and not yet armed? 'device busy' right after a disconnect: wait a few seconds")
print(f"connected to {MAC}. ? for help, Ctrl+C to quit")

replies = []   # reply lines since the last profile command

def rx():
    buf = b""
    while True:
        try:
            d = s.recv(4096)
        except OSError:
            d = b""
        if not d:
            print("\n[disconnected: armed, powered off or out of range]")
            return
        buf += d
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            t = line.decode(errors="replace").rstrip("\r")
            if show_csv or not t[:1].isdigit():
                print(t)
                replies.append(t)

threading.Thread(target=rx, daemon=True).start()

def send_profile(path):
    try:
        text = open(path).read()
    except OSError as e:
        print(f"can't read {path}: {e}"); return
    cmds = [l.split("#", 1)[0].strip() for l in text.splitlines()]
    cmds = [c for c in cmds if c]
    print(f"sending {path}: {len(cmds)} commands")
    for c in cmds:
        replies.clear()
        print(f"> {c}")
        s.send((c + "\n").encode())
        time.sleep(REPLY_S)
        if any(l.startswith("ERR") for l in replies):
            print(f"STOPPED at '{c}': the board refused it. fix the profile and send it again")
            return
    print("profile sent. check it: go")

time.sleep(1.0)   # the board's first status lines
if prof: send_profile(prof)
try:
    for line in sys.stdin:
        s.send(line.encode())
except (KeyboardInterrupt, OSError):
    pass
s.close()
