# EMRA local controller (agrobot_navigation: `src/emra_controller`, `include/agrobot_emra_controller`)

Nav2 **local controller** plugin (`agrobot_emra_controller::EmraController`) that optimises a short velocity
trajectory with the **Enhanced Mud Ring Algorithm** (EMRA, Ali & Ameen, KJAR 2025) every control cycle.
It replaces DWB when `autonomy.launch.py` is started with `controller:=emra`; the global planner (NavFn) and
the default behaviour trees are unchanged. Everything runs on one thread with a hard time budget (default
20 ms of the 50 ms cycle at 20 Hz).

## How it works
Every cycle (`src/emra_controller.cpp` -> `src/controller_core.cpp`):
1. The global plan is transformed into the costmap frame (map -> odom) and cropped to the part near the robot.
   The local costmap window (3 x 3 m) is copied and the distance to the nearest lethal cell is computed on it
   (`local_grid.cpp`). The plan is resampled to 5 cm with its heading at every sample.
2. Decision vector = 6 knots of (v, w) over a 2 s horizon (12 numbers), stored as **offsets from a base profile**.
   The base is the previous solution shifted by the elapsed time (**warm start**); on the first cycle after a new
   goal it is a **follow profile**: a rollout that steers back onto the global plan and follows its bends.
   Bounds come from the speed / acceleration limits, so every candidate is dynamically feasible.
3. A unicycle rollout (dt 0.1 s) is scored: distance to the plan (linear beyond 3 cm) and heading error against it
   at every step, progress **along** the plan towards a point `lookahead_m` ahead (a straight chord across a bend
   earns nothing), final heading, obstacle cost, smoothness and change from the last command. The speed is capped
   before bends (`curvature_slowdown`).
   The footprint (3 circles covering the 0.345 x 0.305 m footprint polygon, the same boundary as the Nav2 footprint, no padding) must not penetrate lethal cells: that is a hard
   constraint handled with Deb's feasibility rules (a penetration that already exists at the start is tolerated so
   the robot can drive away from a wall).
   **Moving obstacles** (`dynamic_obstacles.enabled`, default false; true in `nav2_params_emra.yaml`): a tracker
   (`dynamic_tracker.hpp`) clusters each `/scan` in the costmap frame, skips long clusters (walls, > 0.8 m), associates
   clusters over time and estimates their velocity by least squares over 0.8 s; objects faster than 0.12 m/s are
   predicted at constant velocity. A second hard constraint: no footprint circle may come closer to a predicted
   obstacle than it is now, during the rollout and for `tail_s` (2 s) while standing at the end pose, so the robot never
   stops in a moving obstacle's way; a soft cost applies within `margin_m`. Waiting for one to pass is not a stall.
4. `emra.hpp` runs EMRA (Eqs. 1-10 of the paper) on that cost. Seeds in the initial population: the base (warm
   start), the follow profile, pure pursuit, hold current velocity, stop, rotate towards the plan. T_max adapts after the first
   iterations so the K schedule always completes inside the time budget; it also stops after 15 iterations
   without improvement.
5. The command is the profile value at `apply_at_s` (0.15 s). Inside the goal tolerance only the final heading is
   corrected (entered at 80 % of the tolerance, kept up to 1.5 x while the robot drifts in the turn). If no collision-free trajectory exists the controller commands zero and throws
   `NoValidControl` after `fail_limit` (20) consecutive cycles so the default BT recovers.

**Escape mode.** If the robot already stands inside the collision envelope (a thin obstacle closer than the
padded footprint, e.g. after localization jitter or when it drives up to an object the lidar only sees late), the
normal "no penetration" rule would leave only "stand still" as feasible. Then EMRA runs in escape mode: speed
<= `escape_speed` (0.12 m/s), turn rate <= `escape_max_w`, the cost still pulls towards the plan / goal, every
circle may swing `escape_slack_m` deeper for a moment, but the trajectory must END outside the envelope (its final
penetration is part of the violation) and leaving early is rewarded. Seeds: a goal-directed arc tilted away from the
nearest obstacle, and a short reverse (penalised) as the last resort. If no trajectory can get out the output is zero
and `NoValidControl` follows after `fail_limit` cycles; a stall (no motion for `stall_time_s` with the goal far away)
also ends in `NoValidControl` so the BT recovery runs early.
`test/data/pi_room_blobs_local_costmap.bin` is a real costmap from the Pi that deadlocked the first version.

Note: the paper's mud-ring move `D*·sin(2πl) − K·A` contracts towards the origin, which is why the variables are
offsets: zero = the warm start.

Debug topics: `/emra_trajectory` (nav_msgs/Path, chosen rollout) and `/emra_stats`
(Float64MultiArray: total_ms, optimiser_ms, iterations, evaluations, t_max, cost, violation, warm, seed_best, v, w, remaining, escape_mode, start_penetration).

## Use
```bash
ros2 launch agrobot_navigation autonomy.launch.py mode:=localization controller:=emra     # default is dwb
ros2 launch agrobot_navigation autonomy.launch.py ... sim:=true controller:=emra          # Gazebo: 0.5 m/s limits
```
Parameters: `controller_server.FollowPath` in `agrobot_navigation/config/nav2_params_emra.yaml` (time budget, population, horizon, weights, limits).
`FollowPath.max_vel_x` etc. use the DWB names, so `/speed_limit` and `sim_speed_overrides.yaml` apply to both.

Also changed on main for this work: chassis polygon footprint in both costmaps, `controller_frequency: 20`,
and `controller_server.odom_topic: /odometry/filtered` (it used to default to `odom`, a topic that does not exist, so
every controller received velocity 0).

## How well it follows the plan (Gazebo, world agro_maze)
`scripts/emra/tracking_eval.py --out DIR` drives bend goals around the yard obstacles plus maze goals against a running
sim + Nav2 stack and reports cross-track error, clearance, recoveries, stops and path side flips.
EMRA stack, 7 goals, 0.5 m/s (PC, 2026-12-02):

| | mean p95 cross-track | worst cross-track | min clearance | side flips | total time |
|---|---|---|---|---|---|
| chord-based progress (before) | 0.122 m | 0.216 m | 0.050 m | 1 | 122 s |
| along-plan cost + EMRA inflation 0.45 m | 0.061 m | 0.115 m | 0.141 m | 0 | 125 s |

## Tests and benchmark (no ROS needed to run)
```bash
colcon test --packages-select agrobot_navigation          # 16 tests (optimiser, grid, closed-loop scenarios, tight bend)
ros2 run agrobot_navigation emra_ctrl_bench --budget-ms 20 --repeats 3 --out /tmp/bench
```
Measured so far (budget 20 ms, per cycle incl. window copy + distance fields): PC p99 ~3-5 ms, Raspberry Pi 4 p99 ~14.5 ms.

## Large Gazebo test world
`agrobot_gazebo/scripts/generate_maze_world.py` generates `worlds/agro_maze.sdf` (38.4 x 26.4 m, 2.2 m corridors,
loops, dead ends, 1.5 m doors, an open yard with obstacles), the exact map `maps/sim/agro_maze.{pgm,yaml}` and 12
start/goal pairs `config/agro_maze_goals.yaml`.

## Task scripts (`scripts/emra/tasks/`)
| script | where | what |
|---|---|---|
| `t0_pc_setup.sh` (+ `t0_rpi2_chrony.sh`) | PC (sudo) / rpi2 (sudo) | chrony time server, HIL network profile, Cyclone files |
| `t1_link_check.sh up\|down\|status` | PC | HIL Ethernet link: ping, clock offset, ROS discovery |
| `t2_bench.sh` | PC and rpi2 | offline timing benchmark of the core |
| `t3_sim_trials.sh [dwb\|emra\|both] [repeats] [goals]` | PC | Gazebo trials, DWB vs EMRA on the maze |
| `t4_hil_trials.sh [controller] [repeats] [goals]` | PC (cable on PC) | Gazebo on the PC, Nav2 + controller on rpi2 |
| `t5_real_trial.sh <dwb\|emra> [speed] [A\|B]` | rpi2 | one real-robot trial |

Results go to `~/ros2_ws/data/emra_results/<task>/<timestamp>/` (`trials.csv`, `tracks/`, `emra/`, `summary.md`).
`scripts/emra/run_trials.py` is the trial runner, `scripts/emra/analyze_trials.py` the report generator.
