#!/bin/bash
# deploy_real.sh  (run on the PC): copy configs, maps, queries and the real scripts to the telemetry Pi; record the plugin commit
set -e
PI=rpi2@10.208.42.65
cd ~/ros2_ws/src/AgroBot && C=$(git rev-parse --short paper-results-v1^{commit}) && cd ~
echo $C > /tmp/PLUGIN_COMMIT
ssh -o BatchMode=yes $PI 'mkdir -p ~/emra_results/{configs,scripts,env_A,env_B,raw,run}'
rsync -a --delete ~/emra_results/configs/ $PI:emra_results/configs/
rsync -a --exclude world.sdf --exclude blocks.csv ~/emra_results/env_A/ $PI:emra_results/env_A/
rsync -a --exclude world.sdf --exclude blocks.csv ~/emra_results/env_B/ $PI:emra_results/env_B/
rsync -a --exclude __pycache__ ~/emra_results/scripts/real ~/emra_results/scripts/common $PI:emra_results/scripts/
rsync -a /tmp/PLUGIN_COMMIT $PI:emra_results/PLUGIN_COMMIT
ssh -o BatchMode=yes $PI 'cd ~/emra_results && touch NOTES.md && echo "plugin commit on the robot: $(cat PLUGIN_COMMIT); tag commit in the repo there: $(cd ~/ros2_ws/src/AgroBot && git rev-parse --short paper-results-v1^{commit}); plugin dir vs tag: $(cd ~/ros2_ws/src/AgroBot && git diff --stat paper-results-v1 -- agrobot_emra_planner | wc -l) differing files"'
