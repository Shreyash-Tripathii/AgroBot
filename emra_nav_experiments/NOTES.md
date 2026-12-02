# EMRA-Nav experiments: changes, choices, known issues

Branch `emra-nav-experiments` (base: main 33fad6b). Run the experiments with tag `emra-nav-results-v6`
(v3 = v2 plus the harness fixes found in Gazebo; v4 = new arenas for C2; v5 = v4 plus EMRA-C moving-obstacle
prediction, a method change; v6 = C1 moved to the x2 arenas too).
(`emra-nav-results-v1` is the same harness with the old kidnap rule; nothing was run with it in Gazebo).

## Plugin changes (defaults keep the behaviour)
| change | why | default |
|---|---|---|
| EMRA-L: `random_seed` parameter (offset of the search seeds) | independent repeats | 0 = previous behaviour |
| EMRA-L: publishes `/emra_localizer/status` (score, ratio, accepted, search time) | confidence must be logged | publish only |
| EMRA-L core: global search + final refinement moved into `localizeGlobal()`; core library exported | the offline evaluation runs exactly the node's code | same code path |
| new `emra_nav_experiments/TimedController` (wraps any controller, publishes cycle time) | per-cycle time for every controller alike | only used by the experiment configs |

None of the four above changes the method. The three changes described below do:

| method change | since | switch |
|---|---|---|
| EMRA-L kidnap detection | v2 | `track.loss.adaptive` (node default off, on in `nav2_params_emra.yaml`) |
| EMRA-C moving-obstacle prediction | v5 | `dynamic_obstacles.enabled` (default off, on in `nav2_params_emra.yaml`) |
| EMRA-C final alignment at the goal | v5 | none: always on |

## Fairness: what is shared and what is EMRA only
| | applies to |
|---|---|
| inflation 0.45 m / 4.0, 0.26 m/s, 1.0 rad/s, goal tolerance 0.25 m / 0.25 rad | every condition |
| no replanning within 0.4 m of the goal (experiment behaviour trees) | every condition of F1, C1, C2, L3 |
| x2 arenas, 150 s cap | every controller of C1 and C2 |
| moving-obstacle prediction | EMRA-C only (C1, C2, and the EMRA_FULL stack of F1) |
| final alignment with hysteresis | EMRA-C only (DWB, MPPI, RPP keep their own goal logic) |
| adaptive kidnap detection | EMRA-L only (AMCL has no lost state) |

Earlier the same day (already in main 33fad6b, describe in the paper as the method): EMRA-C cost now measures progress
along the plan, tracks plan heading, adds a plan-following seed and slows before bends.

## METHOD CHANGE: EMRA-C moving-obstacle prediction (v5, 2026-12-02) - the paper must describe it
**Problem.** In C2 (x2 arenas) all four controllers, EMRA-C included, drove into the crossing cylinder in all 8 smoke
runs: each treats the costmap as static, and a cylinder still 0.6-0.8 m beside the path gives no reason to stop.
**Change (asked for by Shreyash).** EMRA-C tracks lidar clusters, estimates their velocity and keeps its rollouts clear
of their constant-velocity prediction, including 2 s of standing at the end pose (details: controller README).
Parameter `dynamic_obstacles.enabled`: default false (previous behaviour), true in `nav2_params_emra.yaml`, so EMRA_C
in C1 / C2 / F1 uses it. DWB, MPPI and RPP are unchanged Nav2 plugins without prediction: C2 therefore compares
"with vs without motion prediction", which the paper must say. Tests: 4 new unit tests (tracker; crossing at 60 / 90 /
120 deg from both sides avoided with perfect perception; no change without moving obstacles).

**Gazebo smoke with it (v5, x2 arenas, 3 runs per controller and arena; not the paper's runs):** EMRA_C 6/6 reached the
goal without contact (closest 0.21-0.22 m to the cylinder, no timeouts, 42-62 s against 36-50 s for the others, which
drove through); DWB, MPPI and RPP were hit in all 18. Controller cycle p95 12-16 ms, max about 21 ms (50 ms period). A
C1 smoke in the real-size arenas (C1 has since moved to x2), EMRA_C 3 per arena: 6/6 reached the goal, no contact; in
Env A 2 of 3 needed recoveries after reaching the goal area (fixed afterwards, see "Goal-approach fix"). Not
benchmarked on the Raspberry Pi.

## Goal-approach fix (v5, 2026-12-02) - found in the F1 smoke runs
**Problem.** The Env A query needs a half turn on the spot at the goal. The tree replans at 1 Hz; each new plan resets
the goal checker's "position reached" memory and the controllers' goal state, and the skid-steer drifts across the
0.25 m tolerance while turning. Controllers alternated between turning and re-approaching (F1 smoke: DWB with AMCL, DWB
with EMRA-L and the full EMRA stack needed 3-7 recoveries or timed out in Env A; MPPI did not).

**Changes.**
1. Experiment trees, every navigation run (F1, C1, C2, L3) alike: no replanning once within 0.4 m of the goal
   (`configs.bench_bt`, Nav2 `GoalReached`, `goal_reached_tol: 0.4`). The robot's own trees are unchanged: say so in
   the paper.
2. EMRA-C only, also on the robot: final alignment is entered at 0.8 x tolerance of path left, then judged by the
   straight distance to the goal and kept up to 1.5 x tolerance until the heading is within 0.05 rad
   (`finalAlignment` in `controller_core.hpp`). General: it uses only the goal checker's tolerance.

**Verified (Gazebo smoke, real-size arenas):** Env A: DWB (AMCL), DWB (EMRA-L) and MPPI stacks 2/2 each with change 1;
full EMRA stack 4/4 after change 2; all 27-32 s, no recoveries. Env B: all four stacks once. C2 EMRA_C once per x2
arena.
**Not verified:** change 2 with 1 Hz replanning still on (the robot's trees), or on the real robot.

**Reporting:** with a latched goal checker a "success" can end 0.25-0.36 m from the goal in ground truth after the turn.
Report the goal error next to the success rate.

## METHOD CHANGE: EMRA-L kidnap detection (v2, 2026-12-02) - the paper must describe it
**Problem.** Old rule: LOST after 15 consecutive tracking updates with score < 0.20 (or outside the gate). In the first
stand-in kidnap test EMRA-L never declared itself lost: a wrong pose usually scores well above 0.20, and one better
score reset the count.

**Offline study** (`scripts/study_kidnap.py`, ray-cast scans, 200 poses per arena variant, single update):

| | tracking score |
|---|---|
| correct pose, median / lowest 5 % | 0.88-0.94 / 0.76 (moved block) |
| kidnapped pose, median / highest 5 % | 0.28-0.31 / 0.45-0.58 |
| threshold 0.20: kidnaps flagged | 11-21 % |
| threshold 0.60: kidnaps flagged, false alarms | 96-99.5 %, 0 % |
| comparison with a fresh global search (not adopted) | 63-88 % |

A fixed 0.60 is not safe on the real robot: the one real room scan available scores 0.69 at the CORRECT pose.

**New rule** (`LossDetector` in the localization core; parameters `track.loss.*`, switched on in `nav2_params_emra.yaml`;
with `adaptive: false`, the default of the node, the old rule applies):
- weak = score < max(0.35, 0.65 x reference) or outside the gate; reference = score of the fix, then an exponential
  average (alpha 0.05) of the non-weak scores. About 0.61 in the arenas, 0.45 for the real room scan.
- LOST when 5 of the last 8 updates are weak.
- `clear_costmaps_on_relocalize`: both costmaps are cleared again when a fix ends LOST.

**Disclose:** the constants were chosen on the test arenas (offline, before any Gazebo run). The adaptive rule was not
tuned per condition. On the real robot only correct-pose scores of one scan are known.

**Tests** (`agrobot_emra_localization/test`): old rule unchanged; threshold follows the score level and floor; weak
scores never move the reference; 5 of 8 with an intermittent good score; four teleports during tracking with the real
tracker, all noticed within 10 updates with no earlier false alarm.

**Stand-in check of the new rule** (fake world, 2026-12-02; not results): 10 EMRA-L kidnap runs (5 per arena): all 10
detected, 0.52-0.62 s after the teleport; 8 recovered a correct pose 0.66-0.76 s after it. The other 2 (Env B) stayed
LOST for 60 s: each global search put the best pose at or near the truth but with a uniqueness ratio of 1.12-1.16, below
`global.min_ratio` 1.20, so it was refused as ambiguous. That threshold was NOT changed. False alarms: one full drive
with EMRA-L (Env A) had none; the Env B drive was not completed.

## Nav2 during a kidnap (unchanged on purpose)
Neither localizer tells Nav2 that the pose is wrong. AMCL (recovery_alpha 0, as on the robot) has no lost state and keeps
publishing map->odom; EMRA-L, until it declares LOST and also while LOST, keeps publishing a map->odom transform. In both
cases Nav2 goes on planning and driving on the wrong pose. In the first stand-in kidnap test (old EMRA rule) both methods
behaved alike. Shreyash decided (2026-12-02) to leave this as it is, since AMCL does the same.

## Experiment choices (not fixed by the task, or deviations)
- Inflation 0.45 m / scaling 4.0 in BOTH costmaps of EVERY condition; limits 0.26 m/s, 1.0 rad/s (Shreyash, 2026-12-02).
  DEFAULT therefore differs from today's robot stack (0.2 m) in inflation.
- Gazebo is launched once per world; the Nav2 nodes are RELAUNCHED for every run (not lifecycle-restarted): a clean cold
  start for every localizer and controller.
- Localization uses `map_real` of each arena.
- t = 0 of a stationary run: EMRA-L = its activation; AMCL = the global-initialisation call after activation.
- AMCL_G: `request_nomotion_update` at 5 Hz while standing, so AMCL keeps filtering. AMCL_GS: then spins at 0.5 rad/s, at
  most 2 turns, 35 s total.
- AMCL "declared converged": the robot's own global_localizer thresholds (cov x < 0.86, y < 0.36, yaw < 0.09, 3 messages).
  They are lenient, which affects AMCL's false-confident rate: say so in the paper.
- "False confident": declared converged but the final error exceeds 0.25 m / 10 deg.
- L2 noise x3: the runner adds Gaussian noise (sqrt(8) cm) to /scan and the localizer reads that topic.
- L2 moved block: the central L block of Env A shifted 0.20 m in -y. Unmapped: three 0.20 m boxes at fixed places
  (lib/geom.py). Env_Sym: Env A's arena as a rectangle with the L block and its 180-degree copy.
- C1, C2: AMCL started at the true pose. F1 DEFAULT / NAV2_STRONG likewise: their standstill error starts near zero by
  construction, so compare stationary error with that in mind.
- C1 and C2 arenas (Shreyash, 2026-12-02: the real arenas are too small for a moving obstacle; C1 moved too in v6): Env A
  and Env B with every block scaled x2 (`envs/env_A2`, `envs/env_B2`, built by `scripts/make_dyn_arenas.py`), query q1
  scaled likewise, time cap 150 s. Same arenas, query, cap and per-repetition seeds in both (the order of the runs
  differs), so C1 and C2 differ only in the cylinder.
  They are NOT the real-size arenas of F1 / L (say so in the paper). Tables keep env = A / B. C1 in the x2 arenas was
  not smoke-run in Gazebo (Shreyash's call: static map).
- C2 cylinder: diameter 0.35 m, 0.4 m/s, visible to the lidar, no physics collision (contact is computed from ground
  truth). Its path is fixed per arena (stored in `queries.yaml`, rule in `scripts/lib/crossing.py`, chosen from geometry
  before any controller ran there): 60-120 deg to the NavFn reference path, never inside a wall, in line of sight for its
  whole 6 s approach, meeting a robot that keeps 0.26 m/s, continuing >= 0.8 m beyond the path, then removed. It starts
  when the robot reaches the point 6 s (1.56 m) before the meeting point, so every run sees the same encounter.
- L3 kidnap: teleport after 35 % of the straight-line distance, to a pose >= 1.5 m away (same pose for both methods).
  Nav2 normally aborts, so the goal is re-sent every 3 s; the run ends 60 s after the kidnap, or earlier once the estimate
  has been right for 4 s.
- L4: all optimisers use the optimiser library of the smoother (it holds the EMRA / MRA / PSO implementations); the budget
  is the number of fitness evaluations the live pipeline spends on that scan. Two variants: `seeded` (same stratified
  screen, the optimiser refines the seeds) and `raw` (optimiser alone over the whole map). The live plugin itself is the
  EMRA_L_bank row of tab_loc_global.
- Smoother runtime is `smoothing_duration` of the SmoothPath action; static costmap = static + inflation layer.
- Path metrics are computed on the path resampled at 0.05 m, heading over +-0.1 m, for all smoothers alike.
- The clearance of a driven track is footprint rectangle to world boxes (ground truth).

## Tested without Gazebo, then in Gazebo
Every runner was first run against `scripts/lib/fake_world.py` (kinematic stand-in). On 2026-12-02 Shreyash allowed
Claude to run Gazebo: every block, condition and arena was smoke-run (a few trials each, results in a temporary folder,
not in `~/emra_nav_results`). NOT run: T1 on the Raspberry Pi.

### Harness faults found in Gazebo, and fixed (no method, config or trial definition changed)
- TF_OLD_DATA floods: after a simulator restart (arena change, or after any harness error) the measuring node kept the
  old simulator's transforms, which were "newer" than everything from the new one. Now forgotten at every simulator start.
- `gz set_pose ... Service call timed out`: each teleport started a new `gz service` process (0.3 s, and 1 in 30-300
  calls timed out). Teleports now go through `scripts/lib/gz_pose_helper.py` (one process per simulator, milliseconds,
  0 failures in 1500 calls), with retries.
- A Nav2 lifecycle manager can lose a service reply and give up on the bring-up; the harness waited 90 s and failed.
  It now notices at once and relaunches (up to 3 times), before anything is measured.
- T1 replays: transforms of the previous replay could survive into the next one (TF_OLD_DATA; call times not affected).
- Ctrl-C / kill was recorded as a harness error and ended in a traceback; it now stops the block cleanly.
- Runs finished before these fixes (Shreyash: L1 100/100, L1b Env A 100/100, made with v2) stay valid at v6: the
  transforms are cleared before every measured trial of L1, L1b stores only the scan and the ground-truth pose, and
  neither EMRA-L nor the Env A / B files have changed since v2. (Seven L1 runs around the restarts were inspected.)

### Trial-design problems found in the smoke runs (all resolved before the real F1 / C1 / C2 / L3 runs)
- (C2, resolved by the EMRA-C method change v5) with the v4 controllers all 8 smoke runs in the x2 arenas ended in
  contact: avoiding it needs a stop 0.41 m (A2) / 0.51 m (B2) short of the meeting point while the cylinder is still
  0.63 / 0.78 m beside the path. The timing was NOT changed.
- (C2, resolved) in the real-size arenas the cylinder came out of walls too late to avoid (Arena B: 3 of 4 controllers
  hit, first sight about 0.2 s before contact; Arena A: 4 of 4). Replaced by the x2 arenas and the fixed crossing above;
  C2 had no real runs yet.
- The half turn at the Env A goal stalled three of the four F1 stacks: see "Goal-approach fix".
- Tests at v6: EMRA-C 21, EMRA-S 3, EMRA-L 10, harness 36, all passing.

## Seen while testing on the stand-in (not results; watch for them)
- EMRA-L refused to fix in the symmetric arena (ambiguous), as designed.
- A moving cylinder timed this way can hit a robot that does not slow down early; one EMRA-C test run collided.

## Known issues
- 2026-12-02: during Shreyash's first Gazebo preflight a background stand-in test (Claude's) was running in the same ROS
  domain, and the two clocks mixed (TF_OLD_DATA floods). Since then: one harness at a time (lock file), the stand-in uses
  domain 81 and writes to `<out>_fake`, only processes of the own domain are cleaned up, and a block refuses to start a
  simulator while another /clock or /scan publisher is present. That first preflight was invalid.
- A stale `~/ros2_ws/install/agrobot_emra_planner` (old branch) makes pluginlib print "XML Document ... has no Root
  Element" errors in every Nav2 log. Harmless. To silence: `rm -rf ~/ros2_ws/{build,install}/agrobot_emra_planner`.
