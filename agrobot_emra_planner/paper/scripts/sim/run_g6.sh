#!/bin/bash
# run_g6.sh [A|B ...]  -- G6 end-to-end trials (resumable: finished trials are skipped; the stack is restarted if it dies)
exec 9>/tmp/emra_g6.lock; flock -n 9 || { echo 'another run_g6.sh is already running'; exit 1; }
cd ~/emra_results; source scripts/sim/env.sh
PLANNERS=${G6_PLANNERS:-NAVFN,SMAC2D,THETA,ASEMRA,PSO}
TRIALS=${G6_TRIALS:-6}
for env in ${@:-A B}; do
  for attempt in 1 2 3 4 5 6; do
    scripts/sim/sim_ctl.sh stop all; sleep 3
    scripts/sim/sim_ctl.sh sim ~/emra_results/env_$env/world.sdf 0 0 0
    scripts/sim/wait_for.sh $EMRA_RUN/sim.log "Configured and activated arm_controller" 120 || { echo "sim start failed ($env, attempt $attempt)"; continue; }
    scripts/sim/sim_ctl.sh g6nav $env
    timeout 180 bash -c 'until [ $(grep -c "Managed nodes are active" '$EMRA_RUN'/nav.log) -ge 2 ]; do sleep 3; done' || { echo "nav start failed ($env, attempt $attempt)"; continue; }
    python3 scripts/run_nav_trials_sim.py --env $env --planners $PLANNERS --queries ${G6_QUERIES:-q1} --trials $TRIALS --out raw/G6 2>&1 | grep --line-buffered -v WARN
    rc=${PIPESTATUS[0]}
    [ $rc -eq 0 ] && { echo "G6 env $env finished"; break; }
    echo "runner exited with $rc, restarting the stack (attempt $attempt)"
  done
  scripts/sim/sim_ctl.sh stop all
done
echo G6_DONE
