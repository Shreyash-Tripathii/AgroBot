# Source this in every PC terminal that talks to the robot through the PC link (the detector, ros2 topic echo ...):
#     source ~/ros2_ws/src/AgroBot/agrobot_bringup/config/dds/pc_link_env.sh
# It joins ROS domain 77 with the CycloneDDS file <workspace>/data/dds/cyclonedds_pc.xml (make it with agrobot_bringup/service/setup_dds.sh).
source /opt/ros/jazzy/setup.bash
source "${AGROBOT_WS:-$HOME/ros2_ws}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://${AGROBOT_WS:-$HOME/ros2_ws}/data/dds/cyclonedds_pc.xml
export ROS_DOMAIN_ID=77
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
