#!/bin/bash
# g1_ctl.sh start <env A|B> | stop   -- headless planner_server with all planners on env_X/map_sim
source $(dirname $0)/env.sh
case $1 in
  start) setsid ros2 launch ~/emra_results/configs/g1_planners.launch.py map:=$HOME/emra_results/env_$2/map_sim.yaml > $EMRA_RUN/g1.log 2>&1 &
         echo $! > $EMRA_RUN/g1.pid
         $(dirname $0)/wait_for.sh $EMRA_RUN/g1.log "Managed nodes are active" 60 && sleep 1; c=$(ros2 node list 2>/dev/null | grep -c '^/planner_server$'); [ "$c" = 1 ] && echo g1 up || { echo "ERROR: $c planner_server nodes"; exit 1; } ;;
  stop)  [ -f $EMRA_RUN/g1.pid ] && kill -INT -- -$(cat $EMRA_RUN/g1.pid) 2>/dev/null; sleep 4; [ -f $EMRA_RUN/g1.pid ] && kill -KILL -- -$(cat $EMRA_RUN/g1.pid) 2>/dev/null; rm -f $EMRA_RUN/g1.pid
         for n in planner_server map_server lifecycle_manag static_transfor; do      # only processes of THIS DDS domain (G6 may be running in another)
           for pid in $(pgrep -x $n); do d=$(tr '\0' '\n' < /proc/$pid/environ 2>/dev/null | grep '^ROS_DOMAIN_ID=' | cut -d= -f2); [ "$d" = "$ROS_DOMAIN_ID" ] && kill -9 $pid 2>/dev/null; done
         done; true ;;
esac
