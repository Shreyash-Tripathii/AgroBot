#!/bin/bash
# T3: DWB vs EMRA controller on the large maze world in Gazebo (this PC only, private DDS domain).
#   ./t3_sim_trials.sh [controller=both|dwb|emra] [repeats=3] [goals=all|0,1,2]
# Resumable: run it again with the same RUN=<folder> to continue:  RUN=~/emra_ctrl_results/t3_sim/<stamp> ./t3_sim_trials.sh
# Output: $RUN/<controller>/trials.csv, tracks/, emra/, logs, and $RUN/summary.md
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"
CTRL=${1:-both}; REP=${2:-3}; GOALS=${3:-all}
use_sim_domain
RUN=${RUN:-$(new_run_dir t3_sim)}; mkdir -p "$RUN"
say "results folder: $RUN   (controller=$CTRL repeats=$REP goals=$GOALS)"
trap 'say "interrupted - stopping the stack"; nav_stop "$RUN"; sim_stop "$RUN"; exit 130' INT TERM
nav_cleanup; sim_stop "$RUN"
FIRST=$(python3 -c "import yaml;print(yaml.safe_load(open('$GOALS_FILE'))['goals'][0]['id'])")
sim_start "$RUN" "$FIRST" || { sim_stop "$RUN"; exit 1; }
for c in $( [ "$CTRL" = both ] && echo "dwb emra" || echo "$CTRL" ); do
  mkdir -p "$RUN/$c"
  ( nav_start "$RUN" "$c" "$FIRST" ) || { nav_stop "$RUN"; sim_stop "$RUN"; exit 1; }
  python3 "$PKG/scripts/run_trials.py" --controller "$c" --out "$RUN/$c" --repeats "$REP" --goals "$GOALS" 2>&1 | tee -a "$RUN/$c/trials.log"
  [ "${PIPESTATUS[0]}" = 0 ] || { say "ERROR: the trial runner for $c failed (see above and $RUN/nav_$c.log)"; nav_stop "$RUN"; sim_stop "$RUN"; exit 1; }
  nav_stop "$RUN"
done
sim_stop "$RUN"
python3 "$PKG/scripts/analyze_trials.py" "$RUN" | tee "$RUN/summary.md"
say "DONE. Tell Claude: 'T3 done'  (results: $RUN)"
