#!/bin/bash
# kill_all.sh: stop EVERY experiment process of this user (G6 runners, Gazebo, Nav2, bridges). Lives in a file so patterns do not match the caller.
for p in $(ps -eo pid,args | grep -E '[r]un_g6\.sh|[r]un_nav_trials|[g]z sim|[b]ench_plan' | awk '{print $1}'); do kill -9 $p 2>/dev/null; done
for n in robot_state_pub parameter_bridg scan_to_scan_fi image_bridge ekf_node planner_server controller_server smoother_server behavior_server bt_navigator velocity_smoothe velocity_smooth controller_serv smoother_server smoother_serve behavior_server behavior_serve amcl map_server lifecycle_manag static_transfor; do pkill -9 -x $n 2>/dev/null; done
for p in $(ps -eo pid,args | grep -E '[r]os2 (run|launch|bag)' | awk '{print $1}'); do kill -9 $p 2>/dev/null; done
sleep 2; ps -eo comm | grep -cE '^ruby$|^ekf_node$|^planner_server$|^parameter_bridg$|^amcl$' 
