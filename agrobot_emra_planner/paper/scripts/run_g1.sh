#!/bin/bash
# run_g1.sh  -> raw/G1/<env>/<planner>/<q>_run<k>.json for both environments (all 11 planners, 3 queries, 30 seeds)
cd ~/emra_results; source scripts/sim/env.sh
for env in A B; do
  scripts/sim/g1_ctl.sh start $env
  python3 scripts/bench_plan.py --env $env --planners NAVFN,SMAC2D,SMACH,THETA,ASEMRA,MRA,PSO,GWO,WOA,EMRA_RAND,SEED_ONLY --queries q1,q2,q3 --runs 30 --out raw/G1 2>&1 | grep -v WARN
  scripts/sim/g1_ctl.sh stop
done
echo G1_DONE
