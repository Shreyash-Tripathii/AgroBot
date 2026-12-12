# EMRA localizer (agrobot_navigation: `src/emra_localization`, `include/agrobot_emra_localization`)

Map-based localizer that **replaces AMCL** (and the `global_localizer` spin). Started by
`agrobot_navigation/launch/autonomy_emra.launch.py mode:=localization` (or the Foxglove buttons with
`/autonomy_manager` parameter `stack` = `emra`: EMRA controller + EMRA localizer; `stack` = `default` keeps DWB + AMCL).

## What it does
1. **Global pose from one standing scan.** The lidar sees 360°, so the robot normally localizes without moving:
   likelihood field of the map (only obstacle *surfaces* attract beam end points), a stratified screen of
   free-space poses as EMRA's initial population, EMRA refinement of the best 16 distinct seeds, one EMRA run over
   the whole map, and an equal polish of the leading modes. A fix is accepted only if the score is high enough
   (`global.min_score`) **and** clearly better than the best *different* pose (`global.min_ratio`).
2. **It never moves the robot.** If the first scan is ambiguous (symmetric room, repetitive corridor) the state is
   AMBIGUOUS: the candidates are on `/emra_localizer/candidates` and `/particle_cloud`, the global search repeats
   every 2 s, and you can set the pose with `/initialpose` (Foxglove / RViz "2D Pose Estimate"). Nav2 has no
   map->odom until then. (An optional startup spin exists, `startup_spin.enabled`, default **off**; note that with a
   360° lidar a spin in place adds little information - only moving to another spot separates look-alike places.)
   Seen in the Gazebo maze (a repeating 2.4 m grid): the correct pose was found in ~150 ms but a neighbouring junction
   scored 96 % as well, so it correctly refused to guess. The real room from the Pi was unique (ratio 1.57).
3. **Tracking.** Per scan (when the robot moved >= 2 cm / 0.02 rad or every 1 s): prediction from odometry, EMRA
   search in a ±25 cm / ±10° window with an odometry prior in the cost (keeps long walls from sliding), covariance
   from the score curvature, jump gate. **Kidnap detection** (`track.loss.*`): a scan is weak below
   max(0.35, 0.65 x the usual score) or outside the gate; 5 weak of the last 8 -> LOST: it keeps the odometry pose and
   re-runs the global search every 2 s without moving, and clears both costmaps when it finds the pose again. With
   `track.loss.adaptive: false`: the old fixed rule (score < 0.20, 15 in a row). Nav2 is not told; as with AMCL it
   keeps driving on the pose it is given.
4. Publishes **map->odom** (20 Hz, stamped now + 0.5 s like AMCL), **`/amcl_pose`** (same type and QoS as AMCL, so
   RViz / Foxglove / scripts keep working), `/particle_cloud` (candidates / pose), `/emra_localizer/state`; clears
   both costmaps at the first fix (and after re-localizing). Lifecycle node managed by `lifecycle_manager_localization`.

Parameters: the `emra_localizer:` section of `agrobot_navigation/config/nav2_params_emra.yaml`.

## Measured (offline, `emra_loc_bench`, PC)
- Real Pi room map + real scan: unique fix in ~22 ms, ratio 1.57, 0.15 m / 6.7° from AMCL's own estimate.
- Synthetic maps, 40 random poses each: asymmetric rooms 78-80 % fixed correctly, the rest refused (ambiguous) ->
  startup spin; symmetric empty room: 40/40 refused; **0 wrong fixes**.
- Tracking with 5 % odometry scale error + heading drift: mean 2 mm, max 9 mm, 0.2°; 0.2 ms per update.

## Tests / tools
```bash
colcon test --packages-select agrobot_navigation       # real room scan, symmetry, tracking
ros2 run agrobot_navigation emra_loc_bench --trials 40   # offline benchmark (also t6_loc_offline.sh)
```
`scripts/emra/loc_eval.py`: ground-truth evaluation in Gazebo (`/ground_truth/poses` from `sim.launch.py`), used by
`agrobot_navigation/scripts/emra/tasks/t7_loc_sim.sh`; `t8_loc_shadow.sh` runs it next to AMCL on the robot.
