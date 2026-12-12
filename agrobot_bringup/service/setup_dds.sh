#!/bin/bash
# Writes the CycloneDDS file of this machine from the templates in config/dds/ (run it as your normal user, no sudo):
#   hardware RPi : ./setup_dds.sh --role hardware  --pc-ip <PC wifi address>        [--eth eth0] [--wifi wlan0] [--domain 0]
#   telemetry RPi: ./setup_dds.sh --role telemetry                                  [--eth eth0] [--domain 0]
#   PC           : ./setup_dds.sh --role pc        --hardware-ip <hardware RPi wifi address>  [--wifi wlp0s20f3]
# RPis -> <workspace>/data/dds/cyclonedds.xml (robot domain on Ethernet; the hardware RPi also gets the PC-link domain 77 over Wi-Fi)
# PC   -> <workspace>/data/dds/cyclonedds_pc.xml (domain 77 only; use it with config/dds/pc_link_env.sh)
# Interface names are detected when not given (first ethernet / first wireless). An existing file is kept as <file>.bak.<time>.
set -eu
DIR="$(cd "$(dirname "$0")" && pwd)"; T="$DIR/../config/dds"
WS="${AGROBOT_WS:-$(cd "$DIR/../../../.." && pwd)}"; DD="$WS/data/dds"; mkdir -p "$DD"      # <ws>/src/<clone>/agrobot_bringup/service -> <ws>
ROLE=""; ETH=""; WIFI=""; PC_IP=""; HW_IP=""; DOMAIN=0
while [ $# -gt 0 ]; do case "$1" in
  --role) ROLE=$2; shift 2;; --eth) ETH=$2; shift 2;; --wifi) WIFI=$2; shift 2;;
  --pc-ip) PC_IP=$2; shift 2;; --hardware-ip) HW_IP=$2; shift 2;; --domain) DOMAIN=$2; shift 2;;
  *) echo "unknown argument $1"; sed -n 2,9p "$0"; exit 2;; esac; done
[ -n "$ETH" ]  || ETH=$(ip -o link show | awk -F': ' '$2 ~ /^(eth|en)/ {print $2; exit}')
[ -n "$WIFI" ] || WIFI=$(ip -o link show | awk -F': ' '$2 ~ /^wl/ {print $2; exit}')
sub() { sed -e "s|@ETH_IF@|$ETH|g" -e "s|@WIFI_IF@|$WIFI|g" -e "s|@PC_IP@|$PC_IP|g" -e "s|@HARDWARE_IP@|$HW_IP|g" -e "s|@DOMAIN@|$DOMAIN|g"; }
case "$ROLE" in
  hardware|telemetry)
    OUT="$DD/cyclonedds.xml"
    [ -n "$ETH" ] || { echo "no ethernet interface found: pass --eth <name> (ip -br link)"; exit 1; }
    BLOCK=""
    if [ "$ROLE" = hardware ]; then
      [ -n "$PC_IP" ] && [ -n "$WIFI" ] || { echo "the hardware RPi needs --pc-ip <PC wifi address> and a wifi interface (--wifi <name>)"; exit 1; }
      BLOCK=$(sub < "$T/pc_link_domain.xml.in")$'\n'
    fi
    # the @PC_LINK@ line is replaced by the (possibly empty) PC-link block
    awk -v blk="$BLOCK" '{ if ($0 == "@PC_LINK@</CycloneDDS>") { printf "%s", blk; print "</CycloneDDS>" } else print }' "$T/cyclonedds_robot.xml.in" | sub > /tmp/cyclonedds.$$;;
  pc)
    OUT="$DD/cyclonedds_pc.xml"
    [ -n "$HW_IP" ] && [ -n "$WIFI" ] || { echo "the PC needs --hardware-ip <hardware RPi wifi address> and a wifi interface (--wifi <name>)"; exit 1; }
    sub < "$T/cyclonedds_pc.xml.in" > /tmp/cyclonedds.$$;;
  *) echo "--role hardware|telemetry|pc"; sed -n 2,9p "$0"; exit 2;; esac
python3 -c "import xml.dom.minidom as m; m.parse('/tmp/cyclonedds.$$')" || { echo "generated XML is invalid"; rm -f /tmp/cyclonedds.$$; exit 1; }
[ -f "$OUT" ] && cp "$OUT" "$OUT.bak.$(date +%Y%m%d_%H%M%S)" && echo "kept the old file as $OUT.bak.*"
mv /tmp/cyclonedds.$$ "$OUT"; echo "wrote $OUT  (ethernet: ${ETH:-none}, wifi: ${WIFI:-none})"
if [ "$ROLE" = pc ]; then
  echo "use it in a terminal with:   source $DIR/../config/dds/pc_link_env.sh"
else
  echo "next: /etc/default/agrobot must say  CYCLONEDDS_URI=file://$OUT  (a fresh sudo ./install_service.sh writes it; an old install: sudo sed -i \"s|^CYCLONEDDS_URI=.*|CYCLONEDDS_URI=file://$OUT|\" /etc/default/agrobot, then restart the service)"
fi
