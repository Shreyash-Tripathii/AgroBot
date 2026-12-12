#!/bin/bash
# T4: hardware-in-the-loop.  Gazebo + sensors + odometry run on THIS PC, Nav2 + the controller run on rpi2, over the
# robot's own Ethernet network (cable moved from the hardware Pi to the PC; see t0_pc_setup.sh / t1_link_check.sh up).
#   ./t4_hil_trials.sh [controller=emra|dwb|both] [repeats=2] [goals=0,2,5,7,9]
# What it does: checks link + clock, stops rpi2's telemetry service (its real lidar must not publish next to Gazebo's),
# starts Gazebo here and Nav2 on rpi2, runs the trials with the controller_server CPU measured ON THE PI, fetches the Pi logs,
# restarts the telemetry service. Resumable with RUN=<folder>. Results: ~/ros2_ws/data/emra_results/t4_hil/<stamp>/
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"
PI=${PI_ETH:-192.168.50.10}; PIU=rpi2@$PI
CTRL=${1:-emra}; REP=${2:-2}; GOALS=${3:-0,2,5,7,9}
use_hil_domain
RUN=${RUN:-$(new_run_dir t4_hil)}; mkdir -p "$RUN"
rsh() { ssh -o BatchMode=yes -o ConnectTimeout=8 "$PIU" "$@"; }
RENV='source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 CYCLONEDDS_URI=file:///home/rpi2/cyclonedds.xml'
PIPKG=ros2_ws/src/AgroBot/agrobot_navigation/scripts/emra
ctl() { "$ROOT/src/AgroBot/agrobot_bringup/service/agrobot_ctl.sh" --role telemetry "$PIU" "$1"; }

say "results folder: $RUN"
ping -c 2 -W 2 $PI >/dev/null 2>&1 || die "rpi2 ($PI) does not answer: is the cable on the PC and './t1_link_check.sh up' done?"
OFF=$(rsh 'chronyc tracking' | awk '/System time/ {print $4}')
say "rpi2 clock offset to its time source: ${OFF:-unknown} s"
python3 -c "import sys; o=float('${OFF:-9}'); sys.exit(0 if o<0.005 else 1)" || die "clock offset is above 5 ms (or chrony is not synced): run ./t1_link_check.sh status and wait until the offset is small"
HOST_CHECK=$(rsh "ls ~/ros2_ws/install/agrobot_navigation/lib/libagrobot_emra_controller_plugin.so" 2>&1) || die "plugin not built on rpi2: $HOST_CHECK"
cleanup_all() {
  say "stopping everything"
  rsh "source ~/$PIPKG/tasks/lib.sh; if [ -f ~/ros2_ws/data/hil_run/nav.pid ]; then kill -INT -- -\$(cat ~/ros2_ws/data/hil_run/nav.pid) 2>/dev/null; sleep 4; kill -KILL -- -\$(cat ~/ros2_ws/data/hil_run/nav.pid) 2>/dev/null; fi; nav_cleanup" >/dev/null 2>&1
  sim_stop "$RUN"
  say "restarting rpi2's telemetry service (lidar, Foxglove)"; ctl start >/dev/null 2>&1
}
trap 'cleanup_all; exit 130' INT TERM
say "stopping rpi2's telemetry service for the test"; ctl stop || die "could not stop agrobot-telemetry on rpi2"
sleep 3
rsh "source ~/$PIPKG/tasks/lib.sh; nav_cleanup" >/dev/null 2>&1
sim_stop "$RUN"
FIRST=$(echo "$GOALS" | cut -d, -f1)
sim_start "$RUN" "$FIRST" || { cleanup_all; exit 1; }
for c in $( [ "$CTRL" = both ] && echo "dwb emra" || echo "$CTRL" ); do
  mkdir -p "$RUN/$c"
  read -r X Y YAW <<< "$(goal_field "$FIRST" start)"
  say "starting Nav2 ON rpi2 (controller:=$c)"
  rsh "$RENV; mkdir -p ~/ros2_ws/data/hil_run; cd ~; setsid nohup ros2 launch agrobot_navigation autonomy.launch.py mode:=localization sim:=true map_name:=agro_maze global_localize:=false initial_pose:=$X,$Y,$YAW controller:=$c > ~/ros2_ws/data/hil_run/nav_$c.log 2>&1 < /dev/null & echo \$! > ~/ros2_ws/data/hil_run/nav.pid"
  ready=0
  for k in $(seq 1 120); do
    if ros2 action list 2>/dev/null | grep -q navigate_to_pose && ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q active; then ready=1; break; fi
    sleep 1
  done
  [ $ready = 1 ] || { rsh 'tail -20 ~/ros2_ws/data/hil_run/nav_'$c'.log'; cleanup_all; die "Nav2 on rpi2 did not become active (log above)"; }
  sleep 3; say "Nav2 active on rpi2"
  rsh 'echo "temp_mC=$(cat /sys/class/thermal/thermal_zone0/temp) $(uptime) throttled=$(vcgencmd get_throttled 2>/dev/null)"' | tee "$RUN/$c/pi_status_before.txt"
  python3 "$PKG/run_trials.py" --controller "$c" --out "$RUN/$c" --repeats "$REP" --goals "$GOALS" --ref-speed 0.5 --remote "$PIU" 2>&1 | tee -a "$RUN/$c/trials.log"
  RC=${PIPESTATUS[0]}
  rsh 'echo "temp_mC=$(cat /sys/class/thermal/thermal_zone0/temp) $(uptime) throttled=$(vcgencmd get_throttled 2>/dev/null)"' | tee "$RUN/$c/pi_status_after.txt"
  scp -q "$PIU:hil_run/nav_$c.log" "$RUN/nav_$c.log"
  rsh "kill -INT -- -\$(cat ~/ros2_ws/data/hil_run/nav.pid) 2>/dev/null; sleep 4; kill -KILL -- -\$(cat ~/ros2_ws/data/hil_run/nav.pid) 2>/dev/null; source ~/$PIPKG/tasks/lib.sh; nav_cleanup" >/dev/null 2>&1
  [ "$RC" = 0 ] || { say "ERROR: the trial runner for $c failed (see above)"; cleanup_all; exit 1; }
done
sim_stop "$RUN"; ctl start >/dev/null 2>&1
python3 "$PKG/analyze_trials.py" "$RUN" | tee "$RUN/summary.md"
say "DONE. Telemetry service on rpi2 restarted. Tell Claude: 'T4 done'  (results: $RUN)"
echo "NEXT: ./t1_link_check.sh down, then put the Ethernet cable back on the hardware Pi."
