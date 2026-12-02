#!/bin/bash
# T6: offline benchmark of the EMRA localizer core (no ROS at run time). Run on the PC AND on rpi2.
#   ./t6_loc_offline.sh [trials=40]
# Real Pi room scan (global fix vs AMCL), synthetic maps (correct / refused / WRONG fix rate + time), tracking accuracy.
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"; load_ros
BIN=$ROOT/install/agrobot_emra_localization/lib/agrobot_emra_localization/emra_loc_bench
[ -x "$BIN" ] || die "emra_loc_bench not built: colcon build --packages-select agrobot_emra_controller agrobot_emra_localization"
D=$RES/t6_loc_offline/$(hostname)_$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
{ echo "host: $(hostname)"; echo "date: $(date)"; lscpu | grep -E "Model name|^CPU\(s\)"; echo "load: $(cat /proc/loadavg)"; } > "$D/machine.txt"
cat "$D/machine.txt"
"$BIN" --trials "${1:-40}" --out "$D" | tee "$D/report.txt"
say "DONE. Tell Claude: 'T6 done on $(hostname)'  (results: $D)"
