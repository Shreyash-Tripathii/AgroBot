#!/bin/bash
# T0 (once, on the PC, as root):  sudo ./t0_pc_setup.sh
# Prepares the PC to stand in for the HARDWARE Pi during hardware-in-the-loop (HIL) tests:
#   1. chrony on the PC = time server for rpi2 (rpi2's chrony follows 192.168.50.11 every 4 s)
#   2. a NetworkManager profile "agrobot-hil": eno1 = 192.168.50.11/24 (NOT auto-connect; undo: ./t1_link_check.sh down)
#   3. ~/ros2_ws/data/hil/hil_cyclonedds.xml + hil_env.sh (same ROS 2 network settings as the robot: Cyclone pinned to the Ethernet port)
# It asks before installing anything.
[ "$(id -u)" = 0 ] || { echo "run with sudo:  sudo $0"; exit 1; }
U=${SUDO_USER:-shreyash}; H=$(getent passwd "$U" | cut -d: -f6)
IF=${HIL_IF:-eno1}; IP=192.168.50.11
echo "== 1/3 chrony (time server for rpi2)"
if ! command -v chronyd >/dev/null; then
  read -r -p "chrony is not installed. It replaces systemd-timesyncd. Install it now? [y/N] " a
  [ "$a" = y ] || { echo "aborted"; exit 1; }
  apt-get install -y chrony || exit 1
fi
mkdir -p /etc/chrony/conf.d
cat > /etc/chrony/conf.d/agrobot-hil.conf <<EOC
# rpi2 follows this PC on the HIL link
allow 192.168.50.0/24
# keep serving time if the PC has no internet (stratum 8 = low priority, only used when nothing better exists)
local stratum 8
EOC
grep -qE '^\s*confdir /etc/chrony/conf.d' /etc/chrony/chrony.conf || echo "include /etc/chrony/conf.d/agrobot-hil.conf" >> /etc/chrony/chrony.conf
systemctl enable --now chrony >/dev/null 2>&1; systemctl restart chrony && echo "chrony running: $(chronyc tracking | grep -E 'Stratum|System time' | tr '\n' ' ')"
echo "== 2/3 network profile ($IF -> $IP)"
ip link show "$IF" >/dev/null 2>&1 || { echo "interface $IF not found: set HIL_IF=<name> (see 'ip -br link')"; exit 1; }
nmcli con delete agrobot-hil >/dev/null 2>&1
nmcli con add type ethernet ifname "$IF" con-name agrobot-hil ipv4.method manual ipv4.addresses $IP/24 ipv6.method disabled \
  connection.autoconnect no ipv4.never-default yes >/dev/null && echo "profile agrobot-hil created (not connected yet)"
HD="$H/ros2_ws/data/hil"; mkdir -p "$HD"; chown -R "$U":"$U" "$H/ros2_ws/data"
echo "== 3/3 ROS 2 network files in $HD"
cat > "$HD/hil_cyclonedds.xml" <<EOC
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
    <Domain id="any">
        <General>
            <Interfaces>
                <NetworkInterface name="$IF"/>
            </Interfaces>
            <AllowMulticast>true</AllowMulticast>
        </General>
    </Domain>
</CycloneDDS>
EOC
cat > "$HD/hil_env.sh" <<EOC
# source this for ROS 2 commands on the robot's network (HIL). Same settings as /etc/default/agrobot on the Pis.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file://$HD/hil_cyclonedds.xml
unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS
EOC
chown "$U":"$U" "$HD/hil_cyclonedds.xml" "$HD/hil_env.sh"
echo
echo "DONE. NEXT: configure rpi2's chrony poll (once):  ssh rpi2@10.208.42.65 -t 'sudo ~/ros2_ws/src/AgroBot/agrobot_navigation/scripts/emra/tasks/t0_rpi2_chrony.sh'"
echo "      then move the Ethernet cable from the hardware Pi to the PC and run:  ./t1_link_check.sh up"
