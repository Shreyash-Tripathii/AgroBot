#!/bin/bash
# T8: SHADOW test on the real robot (run ON rpi2). The robot runs normally with AMCL (Foxglove: set
#   ros2 param set /autonomy_manager stack default   then press Localization), and this script runs the EMRA
# localizer next to it WITHOUT publishing TF or moving the robot; it records both poses while you drive around
# (Foxglove goals or teleop) and reports how well they agree.
#   ./t8_loc_shadow.sh [seconds=300]
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"
set -a; source /etc/default/agrobot; set +a
load_ros; [ -f /etc/default/agrobot ] && { set -a; . /etc/default/agrobot; set +a; }    # RMW / CYCLONEDDS_URI of the robot
DUR=${1:-300}
D=$RES/t8_loc_shadow/$(date +%Y%m%d_%H%M%S); mkdir -p "$D"
timeout 10 ros2 topic list 2>/dev/null | grep -q '^/amcl_pose$' || die "no /amcl_pose: start autonomy with stack default (AMCL) first and let it localize"
say "starting the EMRA localizer in SHADOW mode (no TF, no motion, own topics)"
setsid ros2 run agrobot_navigation emra_localizer --ros-args \
  --params-file "$ROOT/install/agrobot_navigation/share/agrobot_navigation/config/nav2_params_emra.yaml" \
  -p autostart:=true -p publish_tf:=false -p pose_topic:=/emra_localizer/pose \
  -p startup_spin.enabled:=false -p clear_costmaps_on_fix:=false -p cmd_vel_topic:=/emra_shadow/cmd_vel_unused \
  -r particle_cloud:=/emra_localizer/particle_cloud \
  > "$D/emra_shadow.log" 2>&1 &
echo $! > "$D/shadow.pid"
trap 'kill -INT -- -$(cat "$D/shadow.pid") 2>/dev/null; exit 130' INT TERM
say "recording for $DUR s - drive the robot around now (Ctrl-C ends early and still writes the report)"
python3 - "$D" "$DUR" <<'PY'
import csv, math, sys, time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
d, dur = sys.argv[1], float(sys.argv[2])
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
rclpy.init(); n = rclpy.create_node('shadow_rec')
last = {'amcl': None, 'emra': None}; rows = []; states = []
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
def cb(k):
    def f(m):
        p = m.pose.pose; last[k] = (time.time(), p.position.x, p.position.y, yaw(p.orientation))
    return f
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', cb('amcl'), q)
n.create_subscription(PoseWithCovarianceStamped, '/emra_localizer/pose', cb('emra'), q)
n.create_subscription(String, '/emra_localizer/state', lambda m: states.append((time.time(), m.data)), q)
t0 = time.time(); tl = 0
try:
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - tl > 0.2 and last['amcl'] and last['emra']:
            tl = time.time(); a, e = last['amcl'], last['emra']
            rows.append([round(tl - t0, 2), *a[1:], *e[1:], round(math.hypot(a[1] - e[1], a[2] - e[2]), 4),
                         round(math.degrees(abs((a[3] - e[3] + math.pi) % (2 * math.pi) - math.pi)), 2)])
except KeyboardInterrupt:
    pass
with open(d + '/poses.csv', 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['t', 'amcl_x', 'amcl_y', 'amcl_th', 'emra_x', 'emra_y', 'emra_th', 'diff_m', 'diff_deg']); w.writerows(rows)
dm = sorted(r[-2] for r in rows); da = sorted(r[-1] for r in rows)
med = lambda v: v[len(v) // 2] if v else float('nan'); p95 = lambda v: v[int(0.95 * (len(v) - 1))] if v else float('nan')
rep = (f'samples {len(rows)} | AMCL vs EMRA position difference: median {med(dm):.3f} m, p95 {p95(dm):.3f} m, max {max(dm) if dm else float("nan"):.3f} m'
       f' | heading: median {med(da):.1f} deg, p95 {p95(da):.1f} deg | EMRA states: {[s for _, s in states]}')
print(rep); open(d + '/report.txt', 'w').write(rep + '\n')
PY
kill -INT -- -"$(cat "$D/shadow.pid")" 2>/dev/null; sleep 2; kill -KILL -- -"$(cat "$D/shadow.pid")" 2>/dev/null
say "DONE. Tell Claude: 'T8 done'  (results: $D)"
