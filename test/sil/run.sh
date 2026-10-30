#!/usr/bin/env bash
# build, fly the standard scenarios, plot each. usage: ./run.sh [--no-plot]
set -e
cd "$(dirname "$0")"
make -s

run() {
  name=$1; shift
  ./build/sil --out "out/$name" "$@"
  [ "$PLOT" = 1 ] && python3 plot.py "out/$name" >/dev/null
  echo
}

PLOT=1
[ "$1" = "--no-plot" ] && PLOT=0

run nominal                              # imu mapped the way the code assumes
run roll_kick   --kick 9,30,0,0          # 30 deg/s roll gust at high qbar
run pitch_kick  --kick 9,0,30,0          # 30 deg/s pitch gust at high qbar
run mount_body  --mount body             # bno x along nose, gimbal lock
run cutdown_late --release 2             # cutdown hangs 2 s
run imu_fail    --imu-fail               # bno.begin() fails at boot
run servo_flip  --flip-servo 1           # fin 2 wired backwards
