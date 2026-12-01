#!/bin/bash
# T0b (once, ON rpi2, as root):  sudo ./t0_rpi2_chrony.sh
# rpi2's chrony already follows 192.168.50.11 (the hardware Pi / the PC in HIL). chrony polls in powers of two, so
# "every 5 s" is not possible; this fixes the poll interval at 4 s (minpoll = maxpoll = 2) and makes it step the clock
# immediately when it is far off (it was 6 weeks behind).
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
C=/etc/chrony/chrony.conf
cp -n $C $C.bak_agrobot
grep -q '^server 192.168.50.11' $C || { echo "no 'server 192.168.50.11' line in $C - stopping"; exit 1; }
sed -i 's|^server 192.168.50.11.*|server 192.168.50.11 iburst minpoll 2 maxpoll 2|' $C
grep -q '^makestep' $C || echo 'makestep 1 -1' >> $C
systemctl restart chrony && sleep 2 && chronyc sources && echo "(backup of the old file: $C.bak_agrobot)"
