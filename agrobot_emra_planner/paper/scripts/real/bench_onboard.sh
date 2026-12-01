#!/bin/bash
# bench_onboard.sh [quick]    ON THE telemetry Pi. The robot does NOT move: only a headless planner server runs.
#   per environment (A then B), q1 start->goal on map_real:
#     raw/R0_latency   NAVFN and AS-EMRA (default settings), 30 calls each
#     raw/G3_onboard   AS-EMRA with time_budget_ms in 10 25 50 100 200 500 1000, 30 seeds each
#   quick = 3 calls instead of 30 (writes to raw/_bench_quick) just to test.
set -a; source /etc/default/agrobot; set +a; source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; export CYCLONEDDS_URI=file:///home/rpi2/cyclonedds.xml
export ROS_DOMAIN_ID=87   # private DDS domain: the benchmark's own static TF must not meet the live robot's TF (odom->base_footprint from the hardware Pi)
cd ~/emra_results; RUNS=30; OUT1=raw/R0_latency; OUT2=raw/G3_onboard; [ "$1" = quick ] && { RUNS=3; OUT1=raw/_bench_quick/R0; OUT2=raw/_bench_quick/G3; }
pids() { ps -eo pid,args | grep -E '[/]opt/ros/jazzy/lib/nav2_|[s]tatic_transform_publisher|[a]utonomy\.launch|[b]ench_plan' | awk '{print $1}'; }
[ -n "$(pids)" ] && { echo "Nav2 / autonomy processes are running - stop them first (they would distort the timing). They are:"; ps -eo pid,args | grep -E '[/]opt/ros/jazzy/lib/nav2_|[a]utonomy\.launch' | cut -c1-90; exit 1; }
mkdir -p run; echo "benchmark on $(hostname), $(date), runs per setting: $RUNS"; echo "load before start: $(cut -d' ' -f1-3 /proc/loadavg)"
for ENV in A B; do
  echo; echo "=== Env $ENV ==="
  (setsid nohup ros2 launch ~/emra_results/configs/pi_planners.launch.py map:=$HOME/emra_results/env_$ENV/map_real.yaml > run/pi_bench_launch.log 2>&1 < /dev/null &)
  for i in $(seq 1 60); do grep -aq "Managed nodes are active" run/pi_bench_launch.log && break; sleep 2; done
  grep -aq "Managed nodes are active" run/pi_bench_launch.log || { echo "planner server did not come up (see run/pi_bench_launch.log)"; for p in $(pids); do kill -9 $p; done; exit 2; }
  python3 -u scripts/bench_plan.py --env $ENV --planners ASEMRA,NAVFN --queries q1 --runs $RUNS --out $OUT1 2>&1 | grep -av WARN
  for b in 10 25 50 100 200 500 1000; do
    python3 -u scripts/bench_plan.py --env $ENV --planners ASEMRA --queries q1 --runs $RUNS --variant b$b --param time_budget_ms=$b --out $OUT2 2>&1 | grep -av WARN
  done
  for p in $(pids); do kill -9 $p 2>/dev/null; done; sleep 2
done
python3 - "$OUT1" "$OUT2" <<'PY'
import glob, json, sys, numpy as np
o1, o2 = sys.argv[1:3]
def stats(pat):
    t = []; ok = 0; n = 0
    for f in glob.glob(pat):
        r = json.load(open(f)); n += 1; ok += bool(r['success'])
        if r['success'] and r.get('time_total_ms') is not None: t.append(r['time_total_ms'])
    return (n, ok, np.median(t) if t else float('nan'), np.percentile(t, 95) if t else float('nan'))
print('\n=========== SUMMARY (planning time on the Pi 4, ms) ===========')
for env in 'AB':
    for pl in ('NAVFN', 'ASEMRA'):
        n, ok, m, p = stats(f'/home/rpi2/emra_results/{o1}/{env}/{pl}/q1_run*.json'); print(f'Env {env}  {pl:6s} default      : {ok}/{n} ok, median {m:8.1f}  p95 {p:8.1f}')
    for b in (10, 25, 50, 100, 200, 500, 1000):
        n, ok, m, p = stats(f'/home/rpi2/emra_results/{o2}/{env}/b{b}/q1_run*.json'); print(f'Env {env}  ASEMRA budget {b:4d} ms: {ok}/{n} ok, median {m:8.1f}  p95 {p:8.1f}')
PY
echo; echo "DONE. Results are in ~/emra_results/$OUT1 and ~/emra_results/$OUT2 on this Pi. Tell Claude 'benchmark done' to pull and analyse them."
