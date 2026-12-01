#!/bin/bash
# loc_test.sh ENV N : N repeated global localizations on the running sim stack (robot reset to S1 each time)
source $(dirname $0)/env.sh; ENV=$1; N=$2
read X Y YAW < <(python3 -c "import yaml,math;s=yaml.safe_load(open('/home/shreyash/emra_results/env_$ENV/queries.yaml'))['q1']['start'];print(s[0],s[1],s[2])")
for i in $(seq 1 $N); do
  gz service -s /world/env_$ENV/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 --req "name: \"agrobot\", position: {x: $X, y: $Y, z: 0.05}, orientation: {z: $(python3 -c "import math;print(math.sin($YAW/2))"), w: $(python3 -c "import math;print(math.cos($YAW/2))")}" >/dev/null 2>&1
  sleep 2
  echo -n "run $i: "; timeout 100 ros2 run agrobot_navigation global_localizer.py > /tmp/gl_$i.log 2>&1; echo -n "localizer exit $? | "
  python3 $(dirname $0)/amcl_err.py $ENV 2>&1 | grep -a "AMCL"
done
