#!/usr/bin/env python3
"""Generates configs/nav2_params.yaml (all planners in ONE planner_server) and configs/bt/navigate_to_pose_<ID>.xml.
Everything but the global planner is identical for all planners (controller, costmaps, AMCL, smoother, BT)."""
import copy, os, yaml
REPO = os.path.expanduser('~/ros2_ws/src/AgroBot/agrobot_navigation/config')
OUT = os.path.expanduser('~/emra_results/configs')
stock = yaml.safe_load(open(f'{REPO}/nav2_params.yaml'))
emra = yaml.safe_load(open(f'{REPO}/emra_overrides.yaml'))
P = copy.deepcopy(stock)

def set_all(d):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == 'use_sim_time': d[k] = True
            else: set_all(v)
set_all(P)

# local costmap: the EMRA deployment setting for ALL planners (same controller side for everyone)
P['local_costmap']['local_costmap']['ros__parameters']['inflation_layer'].update(emra['local_costmap']['local_costmap']['ros__parameters']['inflation_layer'])
P['amcl']['ros__parameters'].update({'set_initial_pose': True, 'always_reset_initial_pose': False,
                                     'initial_pose': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}})   # sim spawn = world origin; trials re-set it via /initialpose

base = copy.deepcopy(emra['planner_server']['ros__parameters']['GridBased'])      # = the paper-baseline plugin settings
base.update({'publish_debug': False, 'random_seed': 1})
def inst(**kw):
    d = copy.deepcopy(base); d.update(kw); return d

planners = {
    'NAVFN':  {'plugin': 'nav2_navfn_planner::NavfnPlanner', 'tolerance': 0.5, 'use_astar': True, 'allow_unknown': False},
    'SMAC2D': {'plugin': 'nav2_smac_planner::SmacPlanner2D', 'tolerance': 0.125, 'downsample_costmap': False, 'allow_unknown': False,
               'max_iterations': 1000000, 'max_on_approach_iterations': 1000, 'max_planning_time': 2.0, 'cost_travel_multiplier': 2.0,
               'use_final_approach_orientation': False,
               'smoother': {'max_iterations': 1000, 'w_smooth': 0.3, 'w_data': 0.2, 'tolerance': 1.0e-10}},
    'SMACH':  {'plugin': 'nav2_smac_planner::SmacPlannerHybrid', 'downsample_costmap': False, 'tolerance': 0.25, 'allow_unknown': False,
               'max_iterations': 1000000, 'max_on_approach_iterations': 1000, 'max_planning_time': 2.0,
               'motion_model_for_search': 'DUBIN', 'angle_quantization_bins': 72, 'analytic_expansion_ratio': 3.5,
               'analytic_expansion_max_length': 3.0, 'minimum_turning_radius': 0.10, 'reverse_penalty': 2.0, 'change_penalty': 0.0,
               'non_straight_penalty': 1.2, 'cost_penalty': 2.0, 'retrospective_penalty': 0.025, 'lookup_table_size': 20.0,
               'cache_obstacle_heuristic': False, 'debug_visualizations': False, 'use_quadratic_cost_penalty': False,
               'downsample_obstacle_heuristic': True, 'allow_primitive_interpolation': False,
               'smoother': {'max_iterations': 1000, 'w_smooth': 0.3, 'w_data': 0.2, 'tolerance': 1.0e-10,
                            'do_refinement': True, 'refinement_num': 2}},
    'THETA':  {'plugin': 'nav2_theta_star_planner::ThetaStarPlanner', 'how_many_corners': 8, 'w_euc_cost': 1.0,
               'w_traversal_cost': 2.0, 'w_heuristic_cost': 1.0, 'allow_unknown': False},
    'ASEMRA': inst(optimizer='emra'),
    'MRA':    inst(optimizer='mra'),
    'PSO':    inst(optimizer='pso'),
    'GWO':    inst(optimizer='gwo'),
    'WOA':    inst(optimizer='woa'),
    'EMRA_RAND': inst(optimizer='emra', use_astar_seed=False, use_fallback=False),
    'SEED_ONLY': inst(optimize=False),
}
import json
planners['SMACH'].update(json.loads(os.environ.get('SMACH_UPDATE', '{}')))   # tuning experiments only
ps = P['planner_server']['ros__parameters']
for k in [k for k in ps if k not in ('use_sim_time', 'expected_planner_frequency', 'planner_plugins')]: del ps[k]
ps['expected_planner_frequency'] = 1.0
ps['planner_plugins'] = list(planners)
ps.update(planners)
os.makedirs(OUT + '/bt', exist_ok=True)
yaml.safe_dump(P, open(f'{OUT}/nav2_params.yaml', 'w'), sort_keys=False, default_flow_style=None, width=200)

src = open('/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml').read()
assert 'default_planner="GridBased"' in src
for pid in planners:
    open(f'{OUT}/bt/navigate_to_pose_{pid}.xml', 'w').write(src.replace('default_planner="GridBased"', f'default_planner="{pid}"'))
print('planners:', ', '.join(planners)); print('written', OUT + '/nav2_params.yaml', 'and', len(planners), 'BT files')
