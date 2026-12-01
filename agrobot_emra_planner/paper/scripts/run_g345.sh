#!/bin/bash
cd ~/emra_results; source scripts/sim/env.sh
python3 scripts/run_g345.py "$@"
