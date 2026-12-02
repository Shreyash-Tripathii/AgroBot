# Running the EMRA-Nav simulation experiments

All commands from `~/ros2_ws/src/AgroBot/emra_nav_experiments`. Results go to `~/emra_nav_results/` (outside the repo).

## 0. Once
Use branch `emra-nav-experiments` at tag `emra-nav-results-v2`.
```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select agrobot_emra_controller agrobot_emra_smoother agrobot_emra_localization agrobot_navigation agrobot_gazebo agrobot_description agrobot_bringup emra_nav_experiments
```

## 1. Preflight with Gazebo (about 4 min) - the Gazebo side has never been run
```bash
./run.sh L1b --smoke 2
```
```bash
./run.sh L1 --smoke 2 --world A
```
```bash
./run.sh C2 --smoke 1 --world A --only EMRA_C
```
Check: no `HARNESS ERROR`; in `~/emra_nav_results_smoke/C2/runs/A_r0_EMRA_C/` the file `obstacle.csv` has rows with
numbers (the cylinder appeared and moved: x, y change), `result.json` has `obstacle_seen: true`. L1 should report a
time to first correct pose for EMRA_L. Smoke results never mix with real ones.

## 2. The Gazebo blocks, in this order
| step | command | runs | expected time* | cap-based upper bound |
|---|---|---|---|---|
| L1 | `./run.sh L1` | 100 | ~45 min | 58 min |
| L1b | `./run.sh L1b` | 200 scans | ~6 min | 18 min |
| F1 | `./run.sh F1` | 40 | ~40 min | 80 min |
| C1 | `./run.sh C1` | 40 | ~28 min | 68 min |
| C2 | `./run.sh C2` | 40 | ~28 min | 68 min |
| L2 | `./run.sh L2` | 80 | ~20 min | 30 min |
| L3 | `./run.sh L3` | 20 | ~25 min | 35 min |

\* from the stand-in tests plus about 1 min per Gazebo launch: about **3 h 15 min** in total. Not measured in Gazebo yet;
each block prints a projected finish time after every 10 runs.

All seven in one go:
```bash
for b in L1 L1b F1 C1 C2 L2 L3; do ./run.sh $b 2>&1 | tee -a ~/emra_nav_results_$b.log; done
```
- Ctrl-C or a crash: run the same command again. Finished runs are never repeated or overwritten.
- A run that reaches its cap is recorded as a failure. A *harness* error (something broke) is not a result: the run is
  retried the next time; after three in a row the block stops.
- `--dry-run` prints the schedule, configs and output paths without starting anything.

## 3. Offline (no Gazebo)
```bash
./run.sh S1
```
(about 10 min, real planner and smoother servers on the static maps)
```bash
./run.sh OFFLINE
```
(after L1 and L1b; the exhaustive search of L4 uses all cores; about 5-10 min)

## 4. T1 on the Raspberry Pi (no driving)
On the Pi: check out the tag, build the packages of step 0 (without the Gazebo ones: add `agrobot_navigation` and
`emra_nav_experiments`), copy `~/emra_nav_results/{L1,L1b,F1/runs/A_r0_DEFAULT}` from the PC to the same paths, then
```bash
./bench_onboard.sh --data ~/emra_nav_results --host pi
```
Copy `~/emra_nav_results/T1` and `T1_smoother` back into the PC's `~/emra_nav_results/`. For the desktop column run on
the PC:
```bash
./bench_onboard.sh --data ~/emra_nav_results --host desktop
```

## 5. Package
```bash
./run.sh ANALYZE
```
writes `~/emra_nav_results/package/` and `emra_nav_sim_results_<date>.zip`. Then tell Claude "runs are done": the
results get read, SUMMARY.md gets its commentary and the zip is rebuilt.

## Before walking away
- Preflight passed; nothing else using the GPU / CPU heavily; laptop on mains, sleep disabled.
- No other ROS stack running in domain 79 (the experiments use a private localhost domain; the robot network is not
  touched). Only one experiment command can run at a time on a computer (a second one refuses to start).
- Disk: below 500 MB for everything (a rosbag only for F1 `*_r0_DEFAULT`).
- First 10 runs of L1: no HARNESS ERROR, projected finish plausible.
- To stop everything: Ctrl-C once and wait for the cleanup (about 15 s).
