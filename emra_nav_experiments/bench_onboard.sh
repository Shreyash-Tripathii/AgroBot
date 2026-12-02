#!/bin/bash
# T1: per-call time of every plugin on THIS computer (run on the Raspberry Pi; on the PC use --host desktop).
#   ./bench_onboard.sh --data <folder with the PC results> [--host pi|desktop] [--calls 200] [--smoke]
# <data> must hold L1b/ and L1/ (scans) and F1/runs/A_r0_DEFAULT/ (rosbag + plan). No Gazebo.
set -e
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
DATA=$HOME/emra_nav_results; HOST=pi; N=200; SMOKE=0
while [ $# -gt 0 ]; do case $1 in
  --data) DATA=$2; shift 2;; --host) HOST=$2; shift 2;; --calls) N=$2; shift 2;; --smoke) SMOKE=1; N=10; shift;;
  *) echo "unknown option $1"; exit 2;; esac; done
set +u
source /opt/ros/jazzy/setup.bash
source "${ROS_WS:-$HOME/ros2_ws}/install/setup.bash"
export ROS_DOMAIN_ID=${EMRA_DOMAIN:-79} RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI
OUT=$DATA; [ "$HOST" = desktop ] && OUT=$DATA/desktop
[ $SMOKE = 1 ] && OUT=${DATA}_smoke/t1
mkdir -p "$OUT/T1"
rm -f "$OUT/T1/calls.csv"
echo "== EMRA_L: global search and tracking update on recorded scans"
python3 - "$HERE" "$DATA" "$OUT/T1" "$N" <<'PY'
import csv, os, subprocess, sys
here, data, out, n = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
sys.path.insert(0, os.path.join(here, 'scripts'))
from lib import configs, geom
import run_offline
lines = run_offline.bank(data, 'A')[:n]
if not lines:
    sys.exit(f'no recorded scans under {data} (L1b / L1 results)')
open(os.path.join(out, 'bank.txt'), 'w').write(''.join(lines))
params = configs.write_loc_params(os.path.join(out, 'loc_params.txt'))
m = geom.Map(geom.map_yaml_of('A'))
rows = []
for mode in ('global', 'tracking'):
    f = os.path.join(out, mode + '.csv')
    seeds = max(1, -(-n // len(lines)))
    subprocess.run([run_offline.tool(), '--map', m.pgm, str(m.res), str(m.ox), str(m.oy), '--bank', os.path.join(out, 'bank.txt'),
                    '--params', params, '--mode', mode, '--seeds', str(seeds), '--out', f], check=True)
    rows += [('EMRA_L', mode, r['time_ms']) for r in list(csv.DictReader(open(f)))[:n]]
with open(os.path.join(out, 'calls.csv'), 'w') as fh:
    fh.write('plugin,mode,call_ms,cpu_pct\n')
    fh.writelines(f'{a},{b},{c},\n' for a, b, c in rows)
PY
echo "== smoothers EMRA_S and CONSTR: $N calls each"
if [ $SMOKE = 1 ]; then python3 "$HERE/scripts/bench_s1.py" --timing 5 --smoothers CONSTR,EMRA_S --out "${DATA}/t1" --smoke 1
else rm -rf "$OUT/T1_smoother"; python3 "$HERE/scripts/bench_s1.py" --timing "$N" --smoothers CONSTR,EMRA_S --out "$OUT"; fi
echo "== controllers EMRA_C / MPPI and AMCL: replay of a recorded run"
RUN=$DATA/F1/runs/A_r0_DEFAULT
[ -d "$RUN/bag" ] || RUN=${DATA}_smoke/F1/runs/A_r0_DEFAULT
python3 "$HERE/scripts/bench_replay.py" --run "$RUN" --what EMRA_C,MPPI,AMCL --calls "$N" --out "$OUT/T1/calls.csv"
echo "DONE: $OUT/T1/calls.csv and $OUT/T1_smoother/"
