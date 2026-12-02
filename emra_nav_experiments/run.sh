#!/bin/bash
# One command per experiment block:  ./run.sh <block> [options]     blocks: L1 L1b F1 C1 C2 L2 L3 S1 OFFLINE
# Sources ROS + the workspace and uses a private, localhost-only DDS domain (the robot network is never touched).
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
set +u
source /opt/ros/jazzy/setup.bash
source "${ROS_WS:-$HOME/ros2_ws}/install/setup.bash" || { echo "build the workspace first (see HOW_TO_RUN.md)"; exit 1; }
export ROS_DOMAIN_ID=${EMRA_DOMAIN:-79} RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=${GZ_PARTITION:-emra_nav}      # no other Gazebo on this network can interfere
unset CYCLONEDDS_URI
B=$1; shift
case "$B" in
  L1|L1b|F1|C1|C2|L2|L3) exec python3 -u "$HERE/scripts/run_block.py" "$B" "$@" ;;
  S1) exec python3 -u "$HERE/scripts/bench_s1.py" "$@" ;;
  OFFLINE) exec python3 -u "$HERE/scripts/run_offline.py" "$@" ;;
  ANALYZE) exec python3 -u "$HERE/scripts/analyze.py" "$@" ;;
  *) echo "usage: ./run.sh L1|L1b|F1|C1|C2|L2|L3|S1|OFFLINE|ANALYZE [--dry-run] ..."; exit 2 ;;
esac
