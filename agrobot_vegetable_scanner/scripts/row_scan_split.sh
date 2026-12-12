#!/bin/bash
# Row scan split over both RPis. Run it ON THE PC:   row_scan_split.sh <row length in m> [row_scan launch args]
#
# The telemetry RPi cannot carry the whole scan next to Nav2, so the scanner, the fruit registry and the mission run on
# the hardware RPi (niced, so ros2_control keeps priority). Only moveit_servo (light, and not installed on the hardware
# RPi) runs on the telemetry RPi. Ctrl-C stops the scan on both. The fruit database ends up on the hardware RPi
# (~/ros2_ws/data/crop_registry/row_<time>/).
set -u
LEN=${1:?usage: row_scan_split.sh <row length in metres> [launch args]}
shift
[[ $LEN =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo "row length must be a number of metres, got '$LEN'"; exit 1; }
ARGS=''; for a in "$@"; do ARGS+=" $(printf '%q' "$a")"; done      # quoted: the remote shell must not re-split them
TEL=${TEL:-rpi2@brain.local}
HW=${HW:-rpi@agro.local}
MAPS=${RPI_CLONE:-ros2_ws/src/Agrobot}/agrobot_navigation/maps   # on the telemetry RPi (RPI_CLONE: its clone folder, relative to home)
ENV='set -a; . /etc/default/agrobot; set +a; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash'
SERVO_LAUNCH='ros2 launch agrobot_vegetable_scanner scanner[.]launch.py'     # [.]: pkill must not match itself

NAME=$(ssh "$TEL" "cat $MAPS/latest_map.txt") || exit 1
echo "copying the 3D map of $NAME to the hardware RPi"
ssh "$HW" "mkdir -p ros2_ws/data/scan_map" || exit 1
scp -3 -q "$TEL:$MAPS/${NAME}_3d/voxels.npz" "$HW:ros2_ws/data/scan_map/voxels.npz" || {
  echo "no 3D map for $NAME: build it first (process_survey.py)"; exit 1; }

echo "starting the arm servo on the telemetry RPi (log: /tmp/row_scan_servo.log)"
ssh -n "$TEL" "$ENV; exec ros2 launch agrobot_vegetable_scanner scanner.launch.py detector:=false servo:=true scanner:=false registry:=false" > /tmp/row_scan_servo.log 2>&1 &
trap 'ssh -n "$TEL" "pkill -INT -f \"$SERVO_LAUNCH\""' EXIT

ssh -t "$HW" "$ENV; exec nice -n 5 ros2 launch agrobot_vegetable_scanner row_scan.launch.py row_length:=$LEN servo:=false voxel_map:=\$HOME/ros2_ws/data/scan_map$ARGS"
