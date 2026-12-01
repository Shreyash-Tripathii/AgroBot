#!/bin/bash
# T1: HIL network.   ./t1_link_check.sh up | down | status
#   up     connect the PC's Ethernet port as 192.168.50.11 and check: ping rpi2, rpi2's clock offset, ROS 2 discovery
#   down   disconnect the profile again (do this before putting the cable back on the hardware Pi)
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/lib.sh"
PI=192.168.50.10
case ${1:-status} in
  down) nmcli con down agrobot-hil && say "agrobot-hil is down"; exit 0 ;;
  up) nmcli con up agrobot-hil >/dev/null 2>&1 || nmcli con up agrobot-hil || die "could not bring the profile up (is the cable in $HIL_IF? did you run t0_pc_setup.sh?)" ;;
esac
ok=1
ip -4 -br addr | grep -E "192.168.50.11" || { echo "FAIL: no 192.168.50.11 on any interface"; ok=0; }
if ping -c 3 -W 2 $PI >/dev/null 2>&1; then echo "PASS: ping $PI"; else echo "FAIL: ping $PI (cable? rpi2 on?)"; ok=0; fi
if [ $ok = 1 ]; then
  T=$(ssh -o ConnectTimeout=5 -o BatchMode=yes rpi2@$PI 'chronyc tracking' 2>&1)
  echo "$T" | grep -E "Reference ID|Stratum|System time" 
  echo "$T" | grep -q "192.168.50.11\|C0A8320B" && echo "PASS: rpi2 follows 192.168.50.11" || echo "WARN: rpi2 is not locked to the PC yet (wait ~20 s and run 'status'; run t0_rpi2_chrony.sh if never done)"
  echo "rpi2 date: $(ssh -o BatchMode=yes rpi2@$PI date)   PC date: $(date)"
  use_hil_domain
  echo "ROS 2 topics seen from the PC on the robot network:"; timeout 12 ros2 topic list 2>/dev/null | head -12
fi
[ $ok = 1 ] && echo "NEXT: ./t4_hil_trials.sh   (after the offline benchmarks)" || echo "NEXT: fix the FAIL lines above, then ./t1_link_check.sh status"
