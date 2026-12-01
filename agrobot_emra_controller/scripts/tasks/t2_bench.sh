#!/bin/bash
# T2: timing benchmark of the EMRA controller core, no ROS needed at run time. Run it on the PC AND on rpi2:
#   ./t2_bench.sh        (rpi2: ssh rpi2@<ip>, cd ~/ros2_ws/src/AgroBot/agrobot_emra_controller/scripts/tasks)
# Output: ~/emra_ctrl_results/t2_bench/<host>_<stamp>/  summary_b*.csv, cycles_b*.csv, machine.txt, report.md
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"; load_ros
BIN=$(ls $ROOT/install/agrobot_emra_controller/lib/agrobot_emra_controller/emra_ctrl_bench 2>/dev/null) || die "emra_ctrl_bench not built"
D=$RES/t2_bench/$(hostname)_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
{ echo "host: $(hostname)"; echo "date: $(date)"; lscpu | grep -E "Model name|^CPU\(s\)|max MHz"; echo "governor: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null)";
  echo "temp_mC: $(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null)"; echo "load: $(cat /proc/loadavg)"; echo "git: $(git -C $ROOT/src/AgroBot rev-parse --short HEAD 2>/dev/null)"; command -v vcgencmd >/dev/null && vcgencmd get_throttled; } > "$D/machine.txt"
cat "$D/machine.txt"
say "the robot must be idle (nothing else heavy running) for a clean number"
for B in 10 20 40; do
  say "budget ${B} ms"
  mkdir -p "$D/b$B"; "$BIN" --budget-ms $B --pop 24 --repeats 3 --out "$D/b$B" | tee "$D/b$B/console.txt" | tail -3
done
python3 - "$D" <<'PY' | tee "$D/report.md"
import csv, glob, os, sys
d = sys.argv[1]
print(f'# EMRA controller core benchmark - {open(d + "/machine.txt").readline().strip()}')
print('| budget ms | scenarios ok | worst p99 total ms | worst max ms | over 50 ms cycle % | mean iterations |')
print('|---|---|---|---|---|---|')
for b in sorted(glob.glob(d + '/b*'), key=lambda x: int(os.path.basename(x)[1:])):
    rows = list(csv.DictReader(open(b + '/summary.csv')))
    ok = sum(1 for r in rows if int(r['collisions']) == 0 and (r['reached'] == '1' or r['scenario'] == 'box_on_path'))
    print(f"| {os.path.basename(b)[1:]} | {ok}/{len(rows)} | {max(float(r['p99_ms']) for r in rows):.2f} | {max(float(r['max_ms']) for r in rows):.2f} | "
          f"{max(float(r['over_budget_pct']) for r in rows):.2f} | {sum(float(r['mean_iter']) for r in rows) / len(rows):.1f} |")
PY
say "DONE. Tell Claude: 'T2 done on <PC|rpi2>'  (results: $D)"
