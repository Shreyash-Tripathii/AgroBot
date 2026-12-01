# AS-EMRA paper experiments (Task 1, Gazebo) - index
Plugin: tag `paper-baseline` (b4f2069) -> `paper-results-v1` (6ff0d72), branch `paper-experiments` of AgroBot (local, not pushed).

| Folder | Content |
|---|---|
| facts.yaml, NOTES.md | implementation facts, every plugin change, findings, deviations |
| env_A, env_B | map_real, map_sim, queries.yaml, regions.yaml, blocks.csv, world.sdf, map_compare.png, map_metrics.yaml, rho_v.bin |
| configs | nav2_params.yaml (11 planners), bt/*.xml, launch files (g1_planners, nav2_sim) |
| scripts | bench_plan.py (G1/G3-G5), run_nav_trials_sim.py (G6), analyze_*.py, sim/ (sim control), common/ (maps, queries, worlds, trial_common.py) |
| raw | G1 (+ G1_v1_superseded), G3, G4, G5, G6 |
| tables, figs | outputs named after the paper placeholders |

Re-run: `scripts/run_g1.sh`; `scripts/run_g345.sh`; `scripts/sim/run_g6.sh` (resumable; `G6_QUERIES=q1,q2,q3 G6_TRIALS=20` for the full spec);
analysis: `analyze_g1.py`, `analyze_g345.py`, `analyze_figs.py`, `analyze_g6.py`, `analyze_real.py` (real trials), `analyze_onboard.py` (Pi 4 benchmark); stop everything: `scripts/sim/kill_all.sh`; hand-back zip: `scripts/make_zip.sh`.
