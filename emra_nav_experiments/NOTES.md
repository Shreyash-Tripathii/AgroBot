# EMRA-Nav experiments: changes, choices, known issues

Branch `emra-nav-experiments` (base: main 33fad6b), tag `emra-nav-results-v1`.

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
- EMRA-L did NOT declare itself lost after a kidnap in the test run: the wrong pose kept scoring above
  track.min_score (0.20) in this small arena. Nothing was changed; Shreyash decides.
- EMRA-L refused to fix in the symmetric arena (ambiguous), as designed.
- A moving cylinder timed this way can hit a robot that does not slow down early; one EMRA-C test run collided.

## Known issues
- A stale `~/ros2_ws/install/agrobot_emra_planner` (old branch) makes pluginlib print "XML Document ... has no Root
  Element" errors in every Nav2 log. Harmless. To silence: `rm -rf ~/ros2_ws/{build,install}/agrobot_emra_planner`.
