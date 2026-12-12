#!/bin/bash
# ExecStart of agrobot-hardware.service: environment + hardware.launch.py (args from HARDWARE_ARGS).
. "$(dirname "$(readlink -f "$0")")/agrobot_env.sh"
# The robot DDS file binds to eth0. At boot eth0 can come up after this service starts, and every node then dies with
# "eth0: does not match an available interface": wait (at most 90 s) for its 192.168.50.x address.
for _ in $(seq 90); do ip -4 -br addr show eth0 2>/dev/null | grep -q '192\.168\.50\.' && break; sleep 1; done
echo "[agrobot-hardware] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW=${RMW_IMPLEMENTATION:-default} args='${HARDWARE_ARGS}'"
# shellcheck disable=SC2086
exec ros2 launch agrobot_bringup hardware.launch.py ${HARDWARE_ARGS}
