#!/bin/bash
# real_nav_ctl.sh start [A|B] | stop | status      (run ON the telemetry Pi; start it ONCE per session - the session loop never needs a relaunch)
set -a; source /etc/default/agrobot; set +a
source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; export CYCLONEDDS_URI=file:///home/rpi2/cyclonedds.xml
LOG=~/emra_results/run; mkdir -p $LOG
case $1 in
  start) (setsid nohup ros2 launch ~/emra_results/configs/real_nav.launch.py env:=${2:-A} > $LOG/real_nav.log 2>&1 < /dev/null &)
         for i in $(seq 1 90); do [ "$(grep -c 'Managed nodes are active' $LOG/real_nav.log 2>/dev/null)" -ge 2 ] && { echo "Nav2 up"; exit 0; }; sleep 3; done; echo "Nav2 did not come up - see $LOG/real_nav.log"; exit 1 ;;
  stop)  for n in planner_server controller_server smoother_server behavior_server bt_navigator velocity_smooth amcl map_server lifecycle_manag; do pkill -x $n; done; echo stopped ;;
  status) for n in map_server amcl controller_server planner_server bt_navigator; do echo -n "$n: "; timeout 8 ros2 lifecycle get /$n 2>&1 | tail -1; done ;;
esac
