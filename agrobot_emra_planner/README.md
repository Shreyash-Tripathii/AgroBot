# agrobot_emra_planner

Nav2 (Jazzy) global planner plugin based on the **Enhanced Mud Ring Algorithm** (Ali & Ameen, KJAR 10(2), 2025),
with a Voronoi-field cost that keeps paths on the centre line between obstacles, and a hard collision-free guarantee.

## Enabling it
Off by default. `ros2 launch agrobot_navigation autonomy.launch.py use_emra:=true ...` layers
`agrobot_navigation/config/emra_overrides.yaml` (EMRA as the `GridBased` planner) on top of the untouched stock
`nav2_params.yaml`. `bt_navigator` keeps Nav2's **default** behavior trees either way (replan at 1 Hz + recoveries);
without the flag the original NavFn planner runs.

## How it works
1. Copy the needed costmap region (under the costmap lock; start/goal box + `corridor_margin`, whole map on retry)
   and compute an exact distance transform.
2. Compute the **Voronoi field** (Dolgov, Thrun, Montemerlo & Diebel 2010, IJRR 29(5)):
   `rho = alpha/(alpha+dO) * dV/(dO+dV) * (dO-dmax)^2/dmax^2` for `dO < dmax`, else 0, where `dO` is the robot body's
   distance to the nearest obstacle and `dV` the distance to the generalised Voronoi diagram (centre lines between
   obstacle clusters, or between distant parts of one cluster). It is 1 at the safety limit, 0 on the centre line and
   0 in open space, so paths are centred in corridors / crop rows without detours in the open.
3. Build a **guaranteed-valid seed**: A* whose cell cost includes the Voronoi field (`seed_voronoi_weight`), plus a
   string-pulled version, re-verified by `PathValidator`.
4. Encode the path as displacements of ~N cubic B-spline control points placed along the (centred) A* chain
   (`base_from_chain`); the string-pulled seed is injected as a second initial individual.
5. Run **EMRA** (Eqs. 1-10 of the paper) with Deb's feasibility rules, minimising
   `w_length*L + w_smoothness*Int|r''(s)|^2 + w_curvature*Int max(0,k-max_curvature)^2 + w_voronoi*Int rho
   + w_clearance*Int deficit^2 + w_cost*Int cost`. The smoothness term is the spline's bending energy, which (unlike
   a capped `Int k^2 ds`) cannot be gamed by cusps or small loops where the spline speed goes to zero.
6. Candidates - EMRA leader, shrunken leaders, seed spline, a finer seed spline, and the seed polyline with its corners
   rounded by validated Chaikin cuts - are all checked with the exact square-vs-circle checker at 2.5 cm sampling and
   scored with the same objective on the dense path; the best *validated* one is returned. The raw polyline is only a
   last resort. Scoring the smooth alternatives every time matters when the robot starts in a tight spot: EMRA's
   individuals are then all "infeasible" for the optimiser, Deb's rules ignore the cost, and its result can be poor.

`safe_radius` (0.24 m in `emra_overrides.yaml`) = footprint half-diagonal (0.23 m incl. 5 cm margin) + 1 cm. Unknown cells are treated as walls unless
`allow_unknown: true`. Near the start the requirement is relaxed to the start's own clearance (`start_escape_dist`),
so the robot can drive away from a wall it is already touching.

### Deviations from / interpretations of the paper
* **V (Eq. 3) is not defined in the paper.** We use v <- clamp(K*v + r*(D_rand - D), +-vmax).
* The flowchart's `T_max < 0.3` is read as `t/T_max < 0.3`.
* Eq. 4 collapses toward the *origin* (this is why the paper's F1-F4 reach exactly 0). We therefore optimise
  *displacements from the seed path*, which puts the origin on a feasible path.
* Per-individual greedy selection and Deb's rules are added; `T_max` shrinks adaptively so the whole exploration ->
  exploitation schedule fits `max_planning_time` (important on a Raspberry Pi).

## Behavior trees (`behavior_trees/`)
Not used by `autonomy.launch.py` any more: `use_emra:=true` runs Nav2's default trees, which replan at 1 Hz.
`random_seed` is fixed so identical inputs give identical paths between replans. The event-driven trees
(replan only on goal update / `IsPathValid` failure / `IsPathDeviated`) and the `IsPathDeviated` BT node are kept in
this package for reference; to use them, set `default_nav_to_pose_bt_xml` / `default_nav_through_poses_bt_xml` and add
`agrobot_is_path_deviated_condition_bt_node` to `plugin_lib_names` in `bt_navigator`.

## Objective tuning (offline, sim map `maps/sim/map_20261126_100345`)
80 random start/goal pairs, chassis-free clearance measured on the raw map:

| Objective | Length m | Mean clearance m | Path within 0.4 m of obstacles | Mean max curvature 1/m |
|---|---|---|---|---|
| previous objective (no Voronoi, `w_smoothness` 0.1, same candidate selection) | 8.58 | 0.93 | 9.4 % | 0.75 |
| current defaults | 8.92 | 1.09 | 3.7 % | 0.69 |

## Benchmarks (60 random pairs per map, `ros2 run agrobot_emra_planner benchmark_planners.py`)
These numbers were measured before the Voronoi-field objective (with `safe_radius` 0.17 m).
Run `ros2 launch agrobot_emra_planner planner_benchmark.launch.py map:=<yaml>` first.

Results (all 60 pairs solved by every planner; clearance measured on the raw map, chassis radius 0.16 m):

| Map | Planner | Length m | Bending (lower = smoother) | Min clearance m | Violations <0.16 m | Time s |
|---|---|---|---|---|---|---|
| bench_rows | **EMRA** | 21.84 | 1.50 | 0.181 | **0** | 0.24 |
| bench_rows | NavFn | 21.95 | 11.80 | 0.155 | 5 | 0.05 |
| bench_rows | Smac2D | 21.94 | 5.46 | 0.087 | 43 | 0.05 |
| bench_rows | ThetaStar | 21.78 | 8.64 | 0.133 | 32 | 0.05 |
| bench_yard | **EMRA** | 11.54 | 0.79 | 0.181 | **0** | 0.09 |
| bench_yard | NavFn | 11.52 | 13.42 | 0.155 | 3 | 0.02 |
| bench_yard | Smac2D | 11.52 | 5.51 | 0.087 | 43 | 0.02 |
| bench_yard | ThetaStar | 11.34 | 6.40 | 0.125 | 27 | 0.02 |

## Timing / memory (Raspberry Pi guidance)
Pinned to ONE core of a desktop CPU, 1 thread: mean 0.13 s, worst 0.22 s per plan on a 30x20 m static map and on
50x50 m rolling windows (0.10 and 0.05 m resolution). A Pi 4 is roughly 3-5x slower per core, so expect ~0.4-1.0 s;
`max_planning_time` (default 1.0 s) shrinks the iteration count so the schedule always fits. A 1000x1000 window needs
~15 MB. Not measured on real Pi hardware.

## Known limits
* The guarantee is for the *planned* path. The controller (DWB) and localisation add tracking error: in simulation
  executed paths came within 0.116 m of walls at worst, vs 0.17 m planned. The local costmap uses the chassis polygon
  for this reason.
* In simulation the global costmap's obstacle layer smears the thin plant stems while the robot turns, and those marks
  are not cleared; EMRA then (correctly) routes around them, which can look like odd bends. The default BT's costmap
  clearing recovers when it blocks a plan completely.
* Goals inside / within `safe_radius` of a wall are moved up to `goal_tolerance` away; if none is safe, the plan fails.
