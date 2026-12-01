#!/bin/bash
# rr.sh <script.py> [args]   run a real-robot script ON the Pi with the robot's ROS environment (usage: ssh -t rpi2@10.208.42.65 '~/emra_results/scripts/real/rr.sh session.py --env A')
set -a; source /etc/default/agrobot; set +a
source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; export CYCLONEDDS_URI=file:///home/rpi2/cyclonedds.xml
exec python3 -u ~/emra_results/scripts/real/"$@"
