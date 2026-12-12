#!/bin/bash
# T5: ONE real-robot trial (run ON rpi2). Same idea as the earlier trial kit: you place the robot, run, pick it up, repeat.
#   ./t5_real_trial.sh <emra|default> [speed m/s = 0.15] [env = A|B]
#     emra    = autonomy_emra.launch.py (EMRA controller + EMRA localizer)
#     default = autonomy.launch.py      (DWB controller + AMCL + localization spin)
# Plan: DWB then EMRA at 0.15 m/s, 3 runs each, then 0.26 m/s.  The run number is picked automatically.
# SAFETY: someone stands at the e-stop for every run (the barriers are thermocol, but the robot still moves by itself).
STACK=${1:?usage: $0 <emra|default> [speed] [A|B]}; SPEED=${2:-0.15}; ENV=${3:-A}
case $STACK in emra) LAUNCH=autonomy_emra.launch.py; CTRL=emra; LOC=emra;; default) LAUNCH=autonomy.launch.py; CTRL=dwb; LOC=amcl;; *) echo "stack must be emra or default"; exit 1;; esac
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"
set -a; source /etc/default/agrobot; set +a
load_ros; [ -f /etc/default/agrobot ] && { set -a; . /etc/default/agrobot; set +a; }    # RMW / CYCLONEDDS_URI of the robot
case $ENV in
  A) MAP=map_20261128_230036; S1="x 3.10  y 2.44  facing WEST (180 deg)"; GOAL="-0.933,0.073,0.0";;
  B) MAP=map_20261128_230950; S1="x -0.54  y 1.27  facing EAST (0 deg)"; GOAL="2.749,1.111,0.0";;
  *) die "env must be A or B";;
esac
N=01; for k in $(seq -w 1 30); do [ -f "$RES/t5_real/${ENV}_${CTRL}_${LOC}_${SPEED}_$k/trials.csv" ] || { N=$k; break; }; done
D=$RES/t5_real/${ENV}_${CTRL}_${LOC}_${SPEED}_$N; rm -rf "$D"; mkdir -p "$D"
cleanup() {
  for p in $(ps -eo pid,args | grep -E '[a]utonomy\.launch\.py' | awk '{print $1}'); do kill -INT $p 2>/dev/null; done; sleep 4
  for p in $(ps -eo pid,args | grep -E '[/]opt/ros/jazzy/lib/nav2_|[g]lobal_localizer' | awk '{print $1}'); do kill -9 $p 2>/dev/null; done; sleep 1
}
trap 'cleanup; exit 130' INT TERM
ip -br a show eth0 2>/dev/null | grep -q UP || die "eth0 (link to the hardware Pi) is DOWN - nothing started"
ping -c1 -W2 192.168.50.11 >/dev/null 2>&1 || die "hardware Pi 192.168.50.11 does not answer - nothing started"
timeout 15 ros2 topic list 2>/dev/null | grep -q '^/scan$' || die "no /scan (is the lidar / agrobot-telemetry service running?)"
echo "=============================================================="
echo " REAL robot   env $ENV   controller $CTRL   localizer $LOC   speed limit $SPEED m/s   run $((10#$N))   (map $MAP)"
echo " Robot must stand at S1 of Env $ENV:  $S1"
echo " Someone at the e-stop.  Starting in 8 s - Ctrl-C to abort"
echo "=============================================================="
sleep 8; cleanup
ok=0
for attempt in 1 2 3; do
  say "[1/3] launching $LAUNCH (localizer $LOC) - attempt $attempt of 3"
  : > "$D/autonomy.log"
  (setsid nohup ros2 launch agrobot_navigation $LAUNCH mode:=localization map_name:=$MAP controller:=$CTRL >> "$D/autonomy.log" 2>&1 < /dev/null &)
  for i in $(seq 1 90); do
    grep -aqE "State: [A-Z_]+ -> LOCALIZED" "$D/autonomy.log" && { ok=1; break; }
    grep -aqE "(MONITOR|SPIN|SCATTER) -> FAILED|still ambiguous after the startup spin" "$D/autonomy.log" && break
    grep -aq "amcl-[0-9]*\]: process has died" "$D/autonomy.log" && break
    [ $((i % 10)) = 0 ] && echo "      ... still localizing"; sleep 2
  done
  [ $ok = 1 ] && break
  say "localization failed - relaunching"; cp "$D/autonomy.log" "$D/autonomy_attempt$attempt.log"; cleanup
done
[ $ok = 1 ] || { cleanup; die "localization failed 3 times - nothing recorded (see $D)"; }
say "[2/3] localized - driving to the goal ($GOAL) with controller:=$CTRL"
python3 "$PKG/run_trials.py" --real --controller "$CTRL" --out "$D" --goal-xy "$GOAL" --speed-limit "$SPEED" --ref-speed "$SPEED" --name "env${ENV}" --sim-time 0 2>&1 | tee "$D/trial.log"
say "[3/3] stopping autonomy"; cleanup
echo; echo "RESULT: $(tail -n +2 "$D/trials.csv" 2>/dev/null | cut -d, -f1,5,6,7,8,9)   (trial,status,error_code,duration_s,path_len_m,goal_err_m)"
echo "NEXT: pick the robot up, put it back at S1 and run the next one:  ./t5_real_trial.sh <emra|default> $SPEED $ENV     (results: $D)"
