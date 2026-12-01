# Private, localhost-only DDS domain for the experiments (does not touch the robot network).
source /opt/ros/jazzy/setup.bash
source $HOME/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=${EMRA_DOMAIN:-78}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export EMRA_RUN=$HOME/emra_results/run
mkdir -p $EMRA_RUN
