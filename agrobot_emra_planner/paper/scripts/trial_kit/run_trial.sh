#!/bin/bash
# run_trial.sh ENV PLUGIN   e.g.  run_trial.sh A NAVFN   (started through ~/trial_scripts/A_NAVFN.sh); the run number is chosen automatically
ENV=$1; PL=$2
set -a; source /etc/default/agrobot; set +a; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; export CYCLONEDDS_URI=file:///home/rpi2/cyclonedds.xml
case $ENV in A) MAP=map_20261128_230036; S1="x 3.10  y 2.44  facing WEST (180 deg)";; B) MAP=map_20261128_230950; S1="x -0.54  y 1.27  facing EAST (0 deg)";; *) echo "env must be A or B"; exit 1;; esac
case $PL in NAVFN) EMRA=false;; ASEMRA) EMRA=true;; *) echo "plugin must be NAVFN or ASEMRA"; exit 1;; esac
# run number = first number without a finished result (an unfinished folder is thrown away)
N=01; for k in $(seq -w 1 30); do [ -f "$HOME/trial_data/${ENV}_${PL}_$k/result.json" ] || { N=$k; break; }; done
NAME=${ENV}_${PL}_${N}; OUT=$HOME/trial_data/$NAME; rm -rf "$OUT"
# every nav2 process by FULL PATH (process names are cut to 15 characters, pkill -x misses e.g. controller_server)
nav2_pids() { ps -eo pid,args | grep -E '[/]opt/ros/jazzy/lib/nav2_|[a]utonomy\.launch\.py|[g]lobal_localizer|[r]eal_nav\.launch|[r]os2 bag record' | awk '{print $1}'; }
cleanup() {
  for p in $(ps -eo pid,args | grep -E '[a]utonomy\.launch\.py' | awk '{print $1}'); do kill -INT $p 2>/dev/null; done; sleep 4
  for p in $(nav2_pids); do kill -9 $p 2>/dev/null; done; sleep 1
}
fail() { echo; echo "!!! $1"; mkdir -p ~/trial_data/_failed; F=~/trial_data/_failed/${NAME}_$(date +%H%M%S); mv "$OUT" "$F" 2>/dev/null; echo "    (log kept in $F)"; cleanup; exit 2; }
# preflight: the robot's controllers live on the hardware Pi, reached over the Ethernet link (DDS is pinned to eth0)
preflight() {
  ip -br a show eth0 2>/dev/null | grep -q "UP" || { echo "!!! PREFLIGHT: eth0 (the Ethernet link to the hardware Pi) is DOWN. Check the cable between the two Pis and that the hardware Pi is powered on. Nothing was started."; return 1; }
  ping -c1 -W2 192.168.50.11 >/dev/null 2>&1 || { echo "!!! PREFLIGHT: the hardware Pi (192.168.50.11) does not answer ping. Is it powered on / booted? Nothing was started."; return 1; }
  timeout 15 ros2 topic list 2>/dev/null | grep -q '^/agrobot_base_controller/odom$' || { echo "!!! PREFLIGHT: the hardware Pi answers ping but its controllers are not visible over DDS (is agrobot-hardware running?). Nothing was started."; return 1; }
  timeout 15 ros2 topic list 2>/dev/null | grep -q '^/scan$' || { echo "!!! PREFLIGHT: no /scan topic - is the lidar running (agrobot-telemetry service)? Nothing was started."; return 1; }
  echo "preflight OK: Ethernet up, hardware Pi reachable, controllers and lidar visible."
}
preflight || exit 4
echo "=============================================================="
echo " ENV $ENV   plugin $PL   RUN $((10#$N)) of 5      (map $MAP, use_emra:=$EMRA)"
[ $((10#$N)) -gt 5 ] && echo " (note: that is more than the 5 planned runs for this combination)"
echo " The robot must be standing at S1 of Env $ENV:  $S1"
echo " Starting in 5 s - Ctrl-C now to abort"
echo "=============================================================="
sleep 5
cleanup; [ -n "$(nav2_pids)" ] && { echo "!!! old Nav2 processes could not be stopped:"; ps -eo pid,args | grep -E '[/]opt/ros/jazzy/lib/nav2_' | cut -c1-100; exit 3; }
mkdir -p "$OUT" $HOME/trial_data
launch_and_localize() {
  cleanup; : > "$OUT/autonomy.log"
  (setsid nohup ros2 launch agrobot_navigation autonomy.launch.py mode:=localization map_name:=$MAP use_emra:=$EMRA >> "$OUT/autonomy.log" 2>&1 < /dev/null &)
  for i in $(seq 1 90); do
    grep -aq "MONITOR -> LOCALIZED" "$OUT/autonomy.log" && return 0
    grep -aqE "(MONITOR|SPIN|SCATTER) -> FAILED" "$OUT/autonomy.log" && return 1
    grep -aq "amcl-[0-9]*\]: process has died" "$OUT/autonomy.log" && { echo "      AMCL crashed during localization"; return 1; }
    [ $((i % 10)) = 0 ] && echo "      ... still localizing (${i}x2 s)"; sleep 2; done
  return 1
}
ok=0; for attempt in 1 2 3; do
  echo "[1/4] launching autonomy - the robot will spin in place to localize (attempt $attempt of 3) ..."
  launch_and_localize && { ok=1; break; }
  echo "      localization failed (AMCL crash / no convergence) - relaunching"; cp "$OUT/autonomy.log" "$OUT/autonomy_attempt$attempt.log"
done
[ $ok = 1 ] || fail "LOCALIZATION FAILED 3 times - nothing recorded. Check where the robot stands and run the script again."
echo "[2/4] localized. Waiting for Nav2 to come up ..."
up=0; for i in $(seq 1 60); do
  [ "$(grep -ac 'Managed nodes are active' "$OUT/autonomy.log")" -ge 2 ] && { up=1; break; }
  grep -aq "Aborting bringup" "$OUT/autonomy.log" && break
  [ $((i % 10)) = 0 ] && echo "      ... waiting for Nav2 (${i}x2 s)"; sleep 2; done
[ $up = 1 ] || fail "NAV2 DID NOT COME UP (see autonomy.log: $(grep -a 'Aborting bringup\|Failed to' "$OUT/autonomy.log" | head -2 | cut -c1-120 | tr '\n' ' '))"
echo "[3/4] Nav2 is up - starting the recording and the drive"
python3 -u ~/trial_scripts/trial_record.py --env $ENV --planner $PL --n $N --out "$OUT"
rc=$?
echo "[4/4] shutting the autonomy launch down ..."; cleanup
[ $rc = 0 ] || echo "!!! the recorder exited with code $rc - the run may be incomplete (folder $OUT)"
echo; python3 ~/trial_scripts/next_hint.py
