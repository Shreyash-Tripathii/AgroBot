#!/bin/bash
# sim_ctl.sh sim <world.sdf> [x y yaw] | nav <autonomy.launch.py args...> | g6nav <A|B> | stop [sim|nav|all]
source $(dirname $0)/env.sh
cmd=$1; shift
case $cmd in
  sim)
    world=$1; x=${2:-0}; y=${3:-0}; yaw=${4:-0}
    setsid ros2 launch agrobot_gazebo sim.launch.py gui:=false moveit:=false world:=$world x:=$x y:=$y yaw:=$yaw > $EMRA_RUN/sim.log 2>&1 &
    echo $! > $EMRA_RUN/sim.pid ;;
  nav)
    setsid ros2 launch agrobot_navigation autonomy.launch.py sim:=true "$@" > $EMRA_RUN/nav.log 2>&1 &
    echo $! > $EMRA_RUN/nav.pid ;;
  g6nav)
    setsid ros2 launch $HOME/emra_results/configs/nav2_sim.launch.py env:=$1 > $EMRA_RUN/nav.log 2>&1 &
    echo $! > $EMRA_RUN/nav.pid ;;
  stop)
    what=${1:-all}
    for n in nav sim; do
      if [ "$what" = all ] || [ "$what" = $n ]; then [ -f $EMRA_RUN/$n.pid ] && kill -INT -- -$(cat $EMRA_RUN/$n.pid) 2>/dev/null; fi
    done
    sleep 5
    for n in nav sim; do
      if [ "$what" = all ] || [ "$what" = $n ]; then [ -f $EMRA_RUN/$n.pid ] && kill -KILL -- -$(cat $EMRA_RUN/$n.pid) 2>/dev/null; rm -f $EMRA_RUN/$n.pid; fi
    done
    if [ "$what" = all ] || [ "$what" = sim ]; then pkill -KILL -f 'gz sim' 2>/dev/null; fi
    true ;;
esac
