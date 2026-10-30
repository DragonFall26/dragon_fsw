# bluetooth terminal for the flight sketch (DRAGON). linux, no sudo, no pairing.
# usage: python3 tools/bt_term.py [MAC] [--csv]
#   type commands, Enter. Ctrl+C to quit.
#   without --csv the 5 Hz status lines are hidden so replies are readable.
#   MAC: the board's bluetooth address (bluetoothctl scan on, look for DRAGON).
#   default is the bench board's.
import socket, sys, threading

MAC = next((a for a in sys.argv[1:] if not a.startswith("--")), "20:50:0D:1B:74:4A")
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

threading.Thread(target=rx, daemon=True).start()
try:
    for line in sys.stdin:
        s.send(line.encode())
except (KeyboardInterrupt, OSError):
    pass
s.close()
