#!/bin/bash
# T7: localization in Gazebo against ground truth (PC, private DDS domain). For every start pose of the maze goal list
# and every localizer: fresh sim at that pose, start the stack, measure time-to-fix, then drive that pair's goal and
# record the pose error at 20 Hz.
#   ./t7_loc_sim.sh [localizers="emra amcl_init amcl"] [goals=all|0,3,5]
#     emra       autonomy_emra.launch.py, global search from one scan (no help)
#     amcl_init  autonomy.launch.py, AMCL given the TRUE start pose (pure tracking comparison)
#     amcl       autonomy.launch.py with global_localizer (scatter + spin), as on the robot today
# Resumable with RUN=<folder>. Results: ~/ros2_ws/data/emra_results/t7_loc_sim/<stamp>/ (<loc>_g<id>_summary.json, tracks, summary.md)
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"
LOCS=${1:-"emra amcl_init amcl"}; GOALS=${2:-all}
use_sim_domain
RUN=${RUN:-$(new_run_dir t7_loc_sim)}; mkdir -p "$RUN"
EV=$ROOT/src/AgroBot/agrobot_navigation/scripts/emra/loc_eval.py
IDS=$( [ "$GOALS" = all ] && python3 -c "import yaml;print(' '.join(str(g['id']) for g in yaml.safe_load(open('$GOALS_FILE'))['goals']))" || echo "$GOALS" | tr , ' ')
say "results: $RUN   localizers: $LOCS   goals: $IDS"
trap 'say "interrupted"; nav_stop "$RUN"; sim_stop "$RUN"; exit 130' INT TERM
for gid in $IDS; do
  read -r X Y YAW <<< "$(goal_field "$gid" start)"; read -r GX GY GYAW <<< "$(goal_field "$gid" goal)"
  for LOC in $LOCS; do
    L=${LOC}_g$(printf %02d $gid)
    [ -f "$RUN/${L}_summary.json" ] && { say "$L done already"; continue; }
    nav_cleanup; sim_stop "$RUN"
    sim_start "$RUN" "$gid" > /dev/null || continue
    case $LOC in
      emra) setsid ros2 launch agrobot_navigation autonomy_emra.launch.py mode:=localization sim:=true map_name:=agro_maze > "$RUN/nav_$L.log" 2>&1 & ;;
      amcl_init) setsid ros2 launch agrobot_navigation autonomy.launch.py mode:=localization sim:=true map_name:=agro_maze global_localize:=false initial_pose:="$X,$Y,$YAW" > "$RUN/nav_$L.log" 2>&1 & ;;
      amcl) setsid ros2 launch agrobot_navigation autonomy.launch.py mode:=localization sim:=true map_name:=agro_maze > "$RUN/nav_$L.log" 2>&1 & ;;
      *) say "unknown localizer $LOC"; continue ;;
    esac
    echo $! > "$RUN/nav.pid"
    say "$L: start ($X, $Y) -> goal ($GX, $GY)"
    timeout 900 python3 "$EV" --out "$RUN" --label "$L" --goals "$GX,$GY,$GYAW" --fix-timeout 150 2>&1 | grep -v "^\[WARN\]"
    nav_stop "$RUN"
  done
done
sim_stop "$RUN"
python3 - "$RUN" <<'PY' | tee "$RUN/summary.md"
import glob, json, os, sys, statistics as st
run = sys.argv[1]
by = {}
for f in sorted(glob.glob(run + '/*_summary.json')):
    s = json.load(open(f)); loc = s['label'].rsplit('_g', 1)[0]; by.setdefault(loc, []).append(s)
print('| localizer | runs | fixed | median time to fix s | nav ok | mean err m | worst p95 err m | worst max err m | worst max heading deg |')
print('|---|---|---|---|---|---|---|---|---|')
for loc, ss in by.items():
    fixed = [s for s in ss if s['time_to_fix_s'] is not None]
    ok = sum(1 for s in ss for g in s['goals'] if g['status'] == 4)
    m = [s['err_mean_m'] for s in ss if s['err_mean_m'] is not None]
    p95 = [s['err_p95_m'] for s in ss if s['err_p95_m'] is not None]
    mx = [s['err_max_m'] for s in ss if s['err_max_m'] is not None]
    hd = [s['head_max_deg'] for s in ss if s['head_max_deg'] is not None]
    f = lambda v, fn: f'{fn(v):.3f}' if v else 'n/a'
    print(f"| {loc} | {len(ss)} | {len(fixed)} | {f([s['time_to_fix_s'] for s in fixed], st.median)} | {ok}/{len(ss)} | "
          f"{f(m, st.mean)} | {f(p95, max)} | {f(mx, max)} | {f(hd, max)} |")
PY
say "DONE. Tell Claude: 'T7 done'  (results: $RUN)"
