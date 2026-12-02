# Running the EMRA-Nav simulation experiments

All commands from `~/ros2_ws/src/AgroBot/emra_nav_experiments`. Results go to `~/emra_nav_results/` (outside the repo).

## 0. Once
Use branch `emra-nav-experiments` at tag `emra-nav-results-v6`.
```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select agrobot_emra_controller agrobot_emra_smoother agrobot_emra_localization agrobot_navigation agrobot_gazebo agrobot_description agrobot_bringup emra_nav_experiments
```

## 1. Preflight with Gazebo (optional, about 4 min; use after changing code or moving to another computer)
```bash
./run.sh L1b --smoke 2
```
```bash
./run.sh L1 --smoke 2 --world A
```
```bash
./run.sh C2 --smoke 1 --world A2 --only EMRA_C
```
Check: no `HARNESS ERROR`; L1 reports a time to first correct pose for EMRA_L; in
`~/emra_nav_results_smoke/C2/runs/A2_r0_EMRA_C/` the file `obstacle.csv` has rows whose x, y change (the cylinder was
spawned and moved). Smoke results never mix with real ones. A smoke command only runs trials its folder does not have
yet.

## 2. The Gazebo blocks, in this order
| step | command | what | arenas | runs | expected time* |
|---|---|---|---|---|---|
| L1 | `./run.sh L1` | global localization, EMRA-L vs AMCL | A, B | 100 | ~40 min |
| L1b | `./run.sh L1b` | scan bank for the offline blocks | A, B | 200 scans | ~8 min |
| F1 | `./run.sh F1` | four full stacks | A, B | 40 | ~40 min |
| C1 | `./run.sh C1` | four controllers, static | A, B scaled x2 | 40 | ~38 min |
| C2 | `./run.sh C2` | four controllers, moving cylinder | A, B scaled x2 | 40 | ~38 min |
| L2 | `./run.sh L2` | EMRA-L hard cases | A variants, Sym | 80 | ~19 min |
| L3 | `./run.sh L3` | kidnapping | A, B | 20 | ~17 min |

\* from short Gazebo runs on the PC: about **3 h 20 min** in total; each block prints a projected finish time after every
10 runs.

All seven in one go (finished runs are skipped, so this also resumes a partly done set):
```bash
for b in L1 L1b F1 C1 C2 L2 L3; do ./run.sh $b 2>&1 | tee -a ~/emra_nav_results_$b.log; done
```
- Ctrl-C or a crash: run the same command again. Finished runs are never repeated or overwritten. In the loop above,
  Ctrl-C ends the current block; press it again for each block that then starts.
- A run that reaches its cap is recorded as a failure. A *harness* error (something broke) is not a result: it is
  retried when the block is run again; after three in a row the block stops. So after the loop, run any block that
  reported a `HARNESS ERROR` once more.
- Lines such as `gz set_pose ... attempt 1/4 failed` or `Nav2 start 1/3 failed, starting it again` are retries, not
  errors.
- C1 was not smoke-run in the x2 arenas. Look at its first few results; if controllers time out there, stop and ask.
- `--dry-run` prints the schedule, configs and output paths without starting anything.
- Results from an earlier tag: L1 and L1b runs made with v2 or later stay valid (see NOTES.md).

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
Needs the finished L1, L1b and F1 blocks. The tags are only local (not pushed), so copy the sources from the PC (replace
the address if it changed). This puts this branch's code on that Pi, including EMRA's moving-obstacle prediction; copy
`main` back afterwards if the robot should not run it (these Pi steps have not been tried):
```bash
rsync -a --exclude .git --exclude build --exclude install --exclude maps ~/ros2_ws/src/AgroBot/ rpi2@10.208.42.65:ros2_ws/src/AgroBot/
```
```bash
rsync -aR ~/emra_nav_results/./L1 ~/emra_nav_results/./L1b ~/emra_nav_results/./F1/runs/A_r0_DEFAULT rpi2@10.208.42.65:emra_nav_results/
```
On the Pi:
```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select agrobot_emra_controller agrobot_emra_smoother agrobot_emra_localization agrobot_navigation emra_nav_experiments
```
```bash
cd ~/ros2_ws/src/AgroBot/emra_nav_experiments && ./bench_onboard.sh --data ~/emra_nav_results --host pi
```
Back on the PC:
```bash
rsync -a rpi2@10.208.42.65:emra_nav_results/T1 rpi2@10.208.42.65:emra_nav_results/T1_smoother ~/emra_nav_results/
```
For the desktop column, on the PC:
```bash
./bench_onboard.sh --data ~/emra_nav_results --host desktop
```

## 5. Package
```bash
./run.sh ANALYZE
```
writes `~/emra_nav_results/package/` and `emra_nav_sim_results_<date>.zip`. Then tell Claude "runs are done": the
results get read, SUMMARY.md gets its commentary and the zip is rebuilt. No parameter is tuned per condition after
seeing results; a rerun is only done after asking.

When writing the paper, take these from NOTES.md ("Fairness" and the method changes): EMRA-C alone predicts moving
obstacles; C1 / C2 use x2 arenas and are not comparable with F1 / L; experiment trees stop replanning near the goal;
report the goal error next to success.

## Before walking away
- Nothing else using the GPU / CPU heavily; laptop on mains, sleep disabled.
- No other ROS stack running in domain 79 (the experiments use a private localhost domain; the robot network is not
  touched). Only one experiment command can run at a time on a computer (a second one refuses to start).
- Disk: below 500 MB for everything (a rosbag only for F1 `*_r0_DEFAULT`).
- First 10 runs of L1: no HARNESS ERROR, projected finish plausible.
- To stop everything: Ctrl-C once and wait for the cleanup (about 15 s).
