#!/bin/bash
# sim_run.sh ENV EMRA(true|false) : the real-robot flow in Gazebo: autonomy.launch.py mode:=localization (spin) -> goal -> report
source $(dirname $0)/env.sh
ENV=$1; EMRA=$2; MAP=real$ENV
$(dirname $0)/sim_ctl.sh stop nav >/dev/null 2>&1; sleep 2
$(dirname $0)/sim_ctl.sh nav mode:=localization map_name:=$MAP use_emra:=$EMRA
L=$EMRA_RUN/nav.log; ok=0
for i in $(seq 1 70); do
  grep -aq "MONITOR -> LOCALIZED" $L && { ok=1; break; }
  grep -aqE -e "-> FAILED|amcl-[0-9]+\]: process has died" $L && break; sleep 2; done
echo "use_emra=$EMRA localized=$ok  | AMCL crashes: $(grep -ac 'amcl.*process has died' $L)"
sed 's/\x1b\[[0-9;]*m//g; s/\[[0-9.]*\] //' $L | grep -aE "State:|Localized\.|process has died" | tail -5 | cut -c1-150
if [ $ok = 1 ]; then
  for i in $(seq 1 40); do [ "$(grep -ac 'Managed nodes are active' $L)" -ge 2 ] && break; sleep 2; done
  timeout 220 python3 $(dirname $0)/sim_goal.py $ENV 2>&1 | grep -av WARN
  echo "--- planner / goal messages:"; sed 's/\x1b\[[0-9;]*m//g; s/\[[0-9.]*\] //' $L | grep -aE "EMRA plan|failed to plan|GOAL_OCCUPIED|goal.*not safe|Aborting|Failed to" | grep -av "Inflation" | sort | uniq -c | sort -rn | head -6 | cut -c1-200
fi
$(dirname $0)/sim_ctl.sh stop nav >/dev/null 2>&1
