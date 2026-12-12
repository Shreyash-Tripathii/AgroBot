# Shared helpers for the t*.sh task scripts (source this file; do not run it).
# Process cleanup always happens from these script files and matches FULL paths, never inline `pkill -f`.
export ROOT=${ROOT:-$HOME/ros2_ws}
export PKG=$ROOT/src/AgroBot/agrobot_navigation/scripts/emra
export RES=${EMRA_CTRL_RESULTS:-$ROOT/data/emra_results}
GOALS_FILE=$ROOT/src/AgroBot/agrobot_gazebo/config/agro_maze_goals.yaml
WORLD=agro_maze

say() { echo "[$(date +%H:%M:%S)] $*"; }
die() { echo "ERROR: $*" >&2; exit 1; }

load_ros() {
  set +u
  source /opt/ros/jazzy/setup.bash
  [ -f "$ROOT/install/setup.bash" ] || die "workspace not built: cd $ROOT && colcon build --packages-select agrobot_navigation agrobot_gazebo"
  source "$ROOT/install/setup.bash"
}

# private, localhost-only DDS domain for pure simulation on this PC
use_sim_domain() {
  load_ros
  export ROS_DOMAIN_ID=${EMRA_DOMAIN:-78}
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  unset CYCLONEDDS_URI
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
}

# same network settings as the robot (Cyclone pinned to the Ethernet link; see t0_pc_setup.sh)
use_hil_domain() {
  load_ros
  [ -f "$ROOT/data/hil/hil_env.sh" ] || die "$ROOT/data/hil/hil_env.sh missing: run  sudo $PKG/tasks/t0_pc_setup.sh  first"
  source "$ROOT/data/hil/hil_env.sh"
}

new_run_dir() {   # new_run_dir <task>  -> creates and prints $RES/<task>/<timestamp>
  local d=$RES/$1/$(date +%Y%m%d_%H%M%S)
  mkdir -p "$d"; echo "$d"
}

goal_field() {    # goal_field <id> <start|goal>  -> "x y yaw"
  python3 - "$1" "$2" "$GOALS_FILE" <<'PY'
import sys, yaml
g = [x for x in yaml.safe_load(open(sys.argv[3]))['goals'] if x['id'] == int(sys.argv[1])][0]
print(*g[sys.argv[2]])
PY
}

# ---- Gazebo ----
sim_start() {     # sim_start <run_dir> <goal id for the spawn pose>
  local d=$1; read -r X Y YAW <<< "$(goal_field "${2:-0}" start)"
  say "starting Gazebo (headless) in world $WORLD at ($X, $Y, $YAW)"
  setsid ros2 launch agrobot_gazebo sim.launch.py gui:=false moveit:=false world:=$WORLD x:=$X y:=$Y yaw:=$YAW > "$d/sim.log" 2>&1 &
  echo $! > "$d/sim.pid"
  local k
  for k in $(seq 1 60); do
    timeout 6 ros2 topic echo --once /scan > /dev/null 2>&1 && { say "Gazebo up (/scan publishing)"; return 0; }
    sleep 1
  done
  die "Gazebo did not publish /scan within 60 s (see $d/sim.log)"
}

nav_start() {     # nav_start <run_dir> <dwb|emra> <goal id for the initial pose> [extra autonomy args...]
  local d=$1 ctrl=$2 gid=$3; shift 3
  read -r X Y YAW <<< "$(goal_field "$gid" start)"
  say "starting Nav2 (controller:=$ctrl, fixed initial pose, no global_localizer)"
  setsid ros2 launch agrobot_navigation autonomy.launch.py mode:=localization sim:=true map_name:=agro_maze \
    global_localize:=false initial_pose:="$X,$Y,$YAW" controller:=$ctrl "$@" > "$d/nav_$ctrl.log" 2>&1 &
  echo $! > "$d/nav.pid"
  local k
  for k in $(seq 1 90); do
    if ros2 action list 2>/dev/null | grep -q navigate_to_pose && ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q active; then
      sleep 3; say "Nav2 active (navigate_to_pose available)"; return 0
    fi
    grep -aq "process has died" "$d/nav_$ctrl.log" && die "a Nav2 process died (see $d/nav_$ctrl.log)"
    sleep 1
  done
  die "Nav2 did not come up within 90 s (see $d/nav_$ctrl.log)"
}

nav_stop() {      # nav_stop <run_dir>
  local d=$1
  [ -f "$d/nav.pid" ] && kill -INT -- -"$(cat "$d/nav.pid")" 2>/dev/null
  sleep 4
  [ -f "$d/nav.pid" ] && kill -KILL -- -"$(cat "$d/nav.pid")" 2>/dev/null
  rm -f "$d/nav.pid"
  nav_cleanup
}

nav_cleanup() {   # leftovers of a crashed Nav2 stack: matched by full path
  for pat in 'lib/nav2_controller/controller_server' 'lib/nav2_planner/planner_server' 'lib/nav2_smoother/smoother_server' \
             'lib/nav2_behaviors/behavior_server' 'lib/nav2_bt_navigator/bt_navigator' 'lib/nav2_velocity_smoother/velocity_smoother' \
             'lib/nav2_amcl/amcl' 'lib/nav2_map_server/map_server' 'lib/nav2_lifecycle_manager/lifecycle_manager' \
             'lib/nav2_waypoint_follower/waypoint_follower'; do
    for p in $(pgrep -f "$pat"); do kill -KILL "$p" 2>/dev/null; done
  done
}

sim_stop() {      # sim_stop <run_dir>
  local d=$1
  [ -f "$d/sim.pid" ] && kill -INT -- -"$(cat "$d/sim.pid")" 2>/dev/null
  sleep 5
  [ -f "$d/sim.pid" ] && kill -KILL -- -"$(cat "$d/sim.pid")" 2>/dev/null
  rm -f "$d/sim.pid"
  for p in $(ps -eo pid,args | grep -E '[g]z sim' | awk '{print $1}'); do kill -KILL "$p" 2>/dev/null; done
  for n in robot_state_pub parameter_bridg scan_to_scan_fi image_bridge ekf_node ros2_control_nod; do pkill -KILL -x "$n" 2>/dev/null; done
  true
}
