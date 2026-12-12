#!/bin/bash
# Robot -> PC: copy a finished mapping run (<name>.yaml/.pgm + <name>_3d/ with the bag) to the PC, where
# `ros2 run agrobot_vegetable_scanner process_survey.py` builds the voxel map and sends it back.
#
#   survey_push.sh <maps_dir> <name>
#
# Started (detached) by autonomy*.launch.py when a mapping run with record:=true shuts down. Waits until the map is
# saved and the bag is closed (max 120 s), then rsyncs, and deletes the robot's recording once that succeeded.
# Settings (env, or /etc/default/agrobot):
#   AGROBOT_PC=user@pc-address    (local = copy on this machine: simulation tests; unset = do nothing)
#   AGROBOT_PC_SURVEYS=ros2_ws/data/surveys   (on the PC, relative to its home: <workspace>/data/surveys)
# Log: <maps_dir>/<name>_3d/push.log. Needs this RPi's ssh key on the PC (ssh-copy-id) and sshd running there.
set -u
MAPS=$1
NAME=$2
[ -z "${AGROBOT_PC:-}" ] && [ -f /etc/default/agrobot ] && . /etc/default/agrobot
PC=${AGROBOT_PC:-}
DEST=${AGROBOT_PC_SURVEYS:-ros2_ws/data/surveys}
SV="$MAPS/${NAME}_3d"
mkdir -p "$SV"
exec >>"$SV/push.log" 2>&1
echo "[$(date '+%F %T')] push $NAME -> ${PC:-<AGROBOT_PC unset>}:$DEST"
[ -n "$PC" ] || { echo "AGROBOT_PC is not set (/etc/default/agrobot): not pushed"; exit 0; }
for _ in $(seq 120); do
  [ -f "$MAPS/$NAME.yaml" ] && [ -f "$SV/bag/metadata.yaml" ] && break
  sleep 1
done
if ! [ -f "$MAPS/$NAME.yaml" ] || ! [ -f "$SV/bag/metadata.yaml" ]; then
  echo "map or bag not finished after 120 s: not pushed"; exit 1
fi
sleep 2                                   # the map yaml is written right after the pgm
# where the PC sends the voxel map back: this machine, at the address it uses to reach the PC
if [ "$PC" = local ]; then
  ROBOT=local
else
  HOST=${PC#*@}
  IP=$(getent hosts "$HOST" | awk '{print $1; exit}')
  SRC=$(ip route get "${IP:-$HOST}" 2>/dev/null | sed -n 's/.* src \([0-9a-f.:]*\).*/\1/p')
  ROBOT="$(whoami)@${SRC:-$(hostname -I | awk '{print $1}')}"
fi
grep -q '^robot:' "$SV/survey_info.yaml" 2>/dev/null || printf 'robot: %s\nrobot_maps_dir: %s\n' "$ROBOT" "$MAPS" >> "$SV/survey_info.yaml"
if [ "$PC" = local ]; then
  case $DEST in /*) ;; *) DEST="$HOME/$DEST";; esac
  mkdir -p "$DEST" && rsync -a "$MAPS/$NAME.yaml" "$MAPS/$NAME.pgm" "$SV" "$DEST/"
else
  ssh -o BatchMode=yes -o ConnectTimeout=10 "$PC" "mkdir -p $(printf %q "$DEST")" &&
    rsync -a --partial -e "ssh -o BatchMode=yes -o ConnectTimeout=10" "$MAPS/$NAME.yaml" "$MAPS/$NAME.pgm" "$SV" "$PC:$DEST/"
fi
RC=$?
echo "[$(date '+%F %T')] rsync exit $RC"
# The PC has everything now: delete the recording here to save disk. The maps stay. A failed copy keeps it.
# ("local" copies stay on this disk, so nothing is deleted.)
if [ "$RC" = 0 ] && [ "$PC" != local ]; then
  rm -rf "$SV/bag" && echo "[$(date '+%F %T')] recording deleted here (it is on the PC)"
fi
exit $RC
