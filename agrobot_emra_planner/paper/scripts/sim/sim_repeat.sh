#!/bin/bash
# sim_repeat.sh ENV "true true false ..."  : full real-flow runs (fresh autonomy launch, robot reset to S1 each time)
source $(dirname $0)/env.sh; ENV=$1; shift; OUTF=$EMRA_RUN/sim_repeat_$ENV.txt; : > $OUTF
read X Y YAW < <(python3 -c "import yaml;s=yaml.safe_load(open('/home/shreyash/emra_results/env_$ENV/queries.yaml'))['q1']['start'];print(s[0],s[1],s[2])")
SZ=$(python3 -c "import math;print(math.sin($YAW/2))"); CW=$(python3 -c "import math;print(math.cos($YAW/2))")
i=0; for EMRA in $@; do i=$((i+1))
  $(dirname $0)/sim_ctl.sh stop nav >/dev/null 2>&1; sleep 3
  gz service -s /world/env_$ENV/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 --req "name: \"agrobot\", position: {x: $X, y: $Y, z: 0.05}, orientation: {z: $SZ, w: $CW}" >/dev/null 2>&1; sleep 3
  echo "### run $i  use_emra=$EMRA" >> $OUTF
  $(dirname $0)/sim_run.sh $ENV $EMRA 2>&1 | grep -aE "localized=|AMCL pose|RESULT|TIMEOUT|EMRA plan:|failed to plan|GOAL|Aborting" | cut -c1-190 | head -8 >> $OUTF
done
echo DONE >> $OUTF
