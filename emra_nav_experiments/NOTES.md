# EMRA-Nav experiments: changes, choices, known issues

Branch `emra-nav-experiments` (base: main 33fad6b). Run the experiments with tag `emra-nav-results-v2`
(`emra-nav-results-v1` is the same harness with the old kidnap rule; nothing was run with it in Gazebo).

## Plugin changes (defaults keep the behaviour)
| change | why | default |
|---|---|---|
| EMRA-L: `random_seed` parameter (offset of the search seeds) | independent repeats | 0 = previous behaviour |
| EMRA-L: publishes `/emra_localizer/status` (score, ratio, accepted, search time) | confidence must be logged | publish only |
| EMRA-L core: global search + final refinement moved into `localizeGlobal()`; core library exported | the offline evaluation runs exactly the node's code | same code path |
| new `emra_nav_experiments/TimedController` (wraps any controller, publishes cycle time) | per-cycle time for every controller alike | only used by the experiment configs |
None of these changes the method.

Earlier the same day (already in main 33fad6b, describe in the paper as the method): EMRA-C cost now measures progress
along the plan, tracks plan heading, adds a plan-following seed and slows before bends.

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
- C2 cylinder: diameter 0.35 m, 0.4 m/s, visible to the lidar, no physics collision (contact is computed from ground
  truth). It appears when the robot is 1.0 m (along its first plan) before the crossing point, from the side with more
  free space, timed to reach the point together with a robot at 0.26 m/s. It can pass through walls.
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

## Tested without Gazebo; what has NOT been exercised
Every runner was run for a few trials against `scripts/lib/fake_world.py` (kinematic stand-in with ray-cast scans) with
the real Nav2 nodes and plugins; S1, the offline blocks and T1 were smoke-tested on the PC. The generated SDF worlds pass
`gz sdf -k`. NOT run: anything with Gazebo itself (sim launch with these worlds, gz transport poses, `set_pose`, the
cylinder's velocity plugin). Do the preflight in HOW_TO_RUN.md first.

## Seen while testing on the stand-in (not results; watch for them)
- EMRA-L refused to fix in the symmetric arena (ambiguous), as designed.
- A moving cylinder timed this way can hit a robot that does not slow down early; one EMRA-C test run collided.

## Known issues
- 2026-12-02: during Shreyash's first Gazebo preflight a background stand-in test (Claude's) was running in the same ROS
  domain, and the two clocks mixed (TF_OLD_DATA floods). Since then: one harness at a time (lock file), the stand-in uses
  domain 81 and writes to `<out>_fake`, only processes of the own domain are cleaned up, and a block refuses to start a
  simulator while another /clock or /scan publisher is present. That first preflight is invalid: repeat it.
- A stale `~/ros2_ws/install/agrobot_emra_planner` (old branch) makes pluginlib print "XML Document ... has no Root
  Element" errors in every Nav2 log. Harmless. To silence: `rm -rf ~/ros2_ws/{build,install}/agrobot_emra_planner`.
