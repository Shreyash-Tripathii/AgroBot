#!/bin/bash
# loc_fresh.sh ENV N EMRA : N FRESH launches of autonomy.launch.py mode:=localization (as on the real robot); AMCL pose vs the true S1 after each
source $(dirname $0)/env.sh; ENV=$1; N=$2; EMRA=${3:-true}; OUTF=$EMRA_RUN/loc_fresh_$ENV.txt; : > $OUTF
read X Y YAW < <(python3 -c "import yaml;s=yaml.safe_load(open('/home/shreyash/emra_results/env_$ENV/queries.yaml'))['q1']['start'];print(s[0],s[1],s[2])")
SZ=$(python3 -c "import math;print(math.sin($YAW/2))"); CW=$(python3 -c "import math;print(math.cos($YAW/2))")
for i in $(seq 1 $N); do
  $(dirname $0)/sim_ctl.sh stop nav >/dev/null 2>&1; sleep 3
  gz service -s /world/env_$ENV/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 --req "name: \"agrobot\", position: {x: $X, y: $Y, z: 0.05}, orientation: {z: $SZ, w: $CW}" >/dev/null 2>&1; sleep 3
  $(dirname $0)/sim_ctl.sh nav mode:=localization map_name:=real$ENV use_emra:=$EMRA
  L=$EMRA_RUN/nav.log; st=timeout
  for k in $(seq 1 70); do
    grep -aq "MONITOR -> LOCALIZED" $L && { st=localized; break; }
    grep -aqE -e "-> FAILED" $L && { st=FAILED; break; }
    grep -aqE -e "amcl-[0-9]+\]: process has died" $L && { st=AMCL_CRASH; break; }; sleep 2; done
  echo "run $i: script says $st | $(python3 $(dirname $0)/amcl_err.py $ENV 2>&1 | grep -a AMCL | cut -c1-170)" >> $OUTF
done
$(dirname $0)/sim_ctl.sh stop nav >/dev/null 2>&1; echo DONE >> $OUTF
