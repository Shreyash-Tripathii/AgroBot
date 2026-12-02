"""The Nav2 parameter file of every condition, generated from the robot's DEFAULT file (agrobot_navigation).

Rules (Section 3 of the task): only the component under test changes. Shared by ALL conditions:
  - both costmaps: inflation_radius 0.45 m, cost_scaling_factor 4.0   (decided by Shreyash, 2026-12-02)
  - limits: v 0.26 m/s, omega 1.0 rad/s, acc 2.5 / 3.2 (the real robot)
  - controller_frequency 20 Hz, NavFn unless the condition says otherwise
  - no replanning within 0.4 m of the goal (bench_bt)
"""
import copy
import json
import os
import xml.etree.ElementTree as ET

import yaml

from lib import geom

REPO = os.path.dirname(geom.PKG)
NAV_CFG = os.path.join(REPO, 'agrobot_navigation', 'config')
BT_EMRA = os.path.join(REPO, 'agrobot_navigation', 'behavior_trees', 'navigate_to_pose_emra.xml')

V_MAX, W_MAX, ACC_V, ACC_W = 0.26, 1.0, 2.5, 3.2
INFLATION, COST_SCALING = 0.45, 4.0
CONTROLLER_HZ = 20.0

LOCALIZERS = ('EMRA_L', 'AMCL')
CONTROLLERS = ('DWB', 'MPPI', 'RPP', 'EMRA_C')
PLANNERS = ('NAVFN', 'SMAC2D', 'THETA')
SMOOTHERS = ('NONE', 'SIMPLE', 'SG', 'CONSTR', 'EMRA_S')
STACKS = {   # name: (localizer, planner, smoother, controller)
    'DEFAULT': ('AMCL', 'NAVFN', 'NONE', 'DWB'),
    'NAV2_STRONG': ('AMCL', 'SMAC2D', 'CONSTR', 'MPPI'),
    'ONLY_L': ('EMRA_L', 'NAVFN', 'NONE', 'DWB'),
    'EMRA_FULL': ('EMRA_L', 'NAVFN', 'EMRA_S', 'EMRA_C'),
}


def _load(name):
    return yaml.safe_load(open(os.path.join(NAV_CFG, name)))


def base():
    return _load('nav2_params.yaml'), _load('nav2_params_emra.yaml')


MPPI = {
    'plugin': 'nav2_mppi_controller::MPPIController', 'time_steps': 56, 'model_dt': 0.05, 'batch_size': 2000,
    'ax_max': ACC_V, 'ax_min': -ACC_V, 'az_max': ACC_W, 'vx_std': 0.2, 'vy_std': 0.2, 'wz_std': 0.4,
    'vx_max': V_MAX, 'vx_min': 0.0, 'vy_max': 0.0, 'wz_max': W_MAX, 'iteration_count': 1, 'prune_distance': 1.7,
    'transform_tolerance': 0.2, 'temperature': 0.3, 'gamma': 0.015, 'motion_model': 'DiffDrive', 'visualize': False,
    'regenerate_noises': True,
    'critics': ['ConstraintCritic', 'CostCritic', 'GoalCritic', 'GoalAngleCritic', 'PathAlignCritic', 'PathFollowCritic',
                'PathAngleCritic', 'PreferForwardCritic'],
    'ConstraintCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 4.0},
    'GoalCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 5.0, 'threshold_to_consider': 1.4},
    'GoalAngleCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 3.0, 'threshold_to_consider': 0.5},
    'PreferForwardCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 5.0, 'threshold_to_consider': 0.5},
    'CostCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 3.81, 'near_collision_cost': 253, 'critical_cost': 300.0,
                   'consider_footprint': True, 'collision_cost': 1000000.0, 'near_goal_distance': 1.0, 'trajectory_point_step': 2},
    'PathAlignCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 14.0, 'max_path_occupancy_ratio': 0.05,
                        'trajectory_point_step': 4, 'threshold_to_consider': 0.5, 'offset_from_furthest': 20,
                        'use_path_orientations': False},
    'PathFollowCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 5.0, 'offset_from_furthest': 5, 'threshold_to_consider': 1.4},
    'PathAngleCritic': {'enabled': True, 'cost_power': 1, 'cost_weight': 2.0, 'offset_from_furthest': 4, 'threshold_to_consider': 0.5,
                        'max_angle_to_furthest': 1.0, 'mode': 0},
}

RPP = {
    'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
    'desired_linear_vel': V_MAX, 'lookahead_dist': 0.6, 'min_lookahead_dist': 0.3, 'max_lookahead_dist': 0.9,
    'lookahead_time': 1.5, 'rotate_to_heading_angular_vel': W_MAX, 'max_angular_accel': ACC_W, 'transform_tolerance': 0.2,
    'use_velocity_scaled_lookahead_dist': False, 'min_approach_linear_velocity': 0.05, 'approach_velocity_scaling_dist': 0.6,
    'use_collision_detection': True, 'max_allowed_time_to_collision_up_to_carrot': 1.0,
    'use_regulated_linear_velocity_scaling': True, 'use_cost_regulated_linear_velocity_scaling': True,
    'regulated_linear_scaling_min_radius': 0.9, 'regulated_linear_scaling_min_speed': 0.1,
    'use_rotate_to_heading': True, 'rotate_to_heading_min_angle': 0.785, 'allow_reversing': False,
}

PLANNER = {
    'NAVFN': None,           # the DEFAULT file's GridBased block
    'SMAC2D': {'plugin': 'nav2_smac_planner::SmacPlanner2D', 'tolerance': 0.5, 'allow_unknown': True},
    'THETA': {'plugin': 'nav2_theta_star_planner::ThetaStarPlanner', 'allow_unknown': True},
}

SMOOTHER = {
    'SIMPLE': {'plugin': 'nav2_smoother::SimpleSmoother', 'tolerance': 1.0e-10, 'max_its': 1000, 'do_refinement': True},
    'SG': {'plugin': 'nav2_smoother::SavitzkyGolaySmoother'},
    'CONSTR': {'plugin': 'nav2_constrained_smoother/ConstrainedSmoother', 'minimum_turning_radius': V_MAX / W_MAX},
}


def controller_block(name, dwb_block, emra_block, seed=1):
    if name == 'DWB':
        b = copy.deepcopy(dwb_block)
    elif name == 'MPPI':
        b = copy.deepcopy(MPPI)
    elif name == 'RPP':
        b = copy.deepcopy(RPP)
    elif name == 'EMRA_C':
        b = copy.deepcopy(emra_block)
        b['random_seed'] = int(seed)
    else:
        raise ValueError(name)
    b['inner_plugin'] = b.pop('plugin')
    b['plugin'] = 'emra_nav_experiments::TimedController'      # measurement wrapper, identical for all controllers
    return b


def smoother_block(name, emra_params, seed=1):
    if name == 'EMRA_S':
        b = copy.deepcopy(emra_params['smoother_server']['ros__parameters']['EmraSmoother'])
        b['random_seed'] = int(seed)
        return b
    return copy.deepcopy(SMOOTHER[name])


SMOOTHER_ID = 'bench_smoother'
BT_DEFAULT = '/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml'
REPLAN_STOP_M = 0.4


def bench_bt(smoothed=True):
    """Behaviour tree of a run: Nav2's default replanning tree, or the EMRA stack's (default + SmoothPath, with a neutral
    smoother id used for every smoother). ONE change in both, for every condition alike: no replanning once the robot is
    within REPLAN_STOP_M of the goal. Each new plan resets the goal checker and the controllers' goal state, and during a
    turn on the spot at the goal the robot then alternates between turning and re-approaching until it times out."""
    text = open(BT_EMRA if smoothed else BT_DEFAULT).read()
    if smoothed:
        text = text.replace('smoother_id="EmraSmoother"', f'smoother_id="{SMOOTHER_ID}"')
        assert SMOOTHER_ID in text, 'behaviour tree has no SmoothPath node'
    root = ET.fromstring(text)
    rate = next(root.iter('RateController'))
    plan = rate[0]
    assert plan.get('name') == 'ComputePathToPose', 'unexpected behaviour tree'
    keep = ET.Element('Fallback', name='NoReplanNearGoal')
    ET.SubElement(keep, 'GoalReached', goal='{goal}', global_frame='map', robot_base_frame='base_footprint')
    rate.remove(plan)
    keep.append(plan)
    rate.append(keep)
    out = ET.tostring(root, encoding='unicode') + '\n'
    path = os.path.join(geom.PKG, 'config', f'navigate_to_pose_{"smoothed" if smoothed else "plain"}.xml')
    if not os.path.isfile(path) or open(path).read() != out:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        open(path, 'w').write(out)
    return path


def build(localizer='AMCL', planner='NAVFN', smoother='NONE', controller='DWB', seed=1, initial_pose=None,
          scan_topic=None):
    """-> (params dict, behaviour tree path or None)."""
    d, e = base()
    p = copy.deepcopy(d)
    for cm in ('local_costmap', 'global_costmap'):
        inf = p[cm][cm]['ros__parameters']['inflation_layer']
        inf['inflation_radius'], inf['cost_scaling_factor'] = INFLATION, COST_SCALING
    cs = p['controller_server']['ros__parameters']
    cs['controller_frequency'] = CONTROLLER_HZ
    cs['FollowPath'] = controller_block(controller, d['controller_server']['ros__parameters']['FollowPath'],
                                        e['controller_server']['ros__parameters']['FollowPath'], seed)
    if PLANNER[planner] is not None:
        p['planner_server']['ros__parameters']['GridBased'] = copy.deepcopy(PLANNER[planner])
    p['bt_navigator']['ros__parameters']['goal_reached_tol'] = REPLAN_STOP_M
    ss = p['smoother_server']['ros__parameters']
    if smoother != 'NONE':
        ss.clear()
        ss.update({'use_sim_time': False, 'smoother_plugins': [SMOOTHER_ID], SMOOTHER_ID: smoother_block(smoother, e, seed)})
    bt = bench_bt(smoother != 'NONE')
    if localizer == 'EMRA_L':
        p.pop('amcl', None)
        loc = copy.deepcopy(e['emra_localizer']['ros__parameters'])
        loc['random_seed'] = int(seed - 1) * 1000
        loc['set_initial_pose'] = initial_pose is not None
        if initial_pose is not None:
            loc['initial_pose'] = dict(zip(('x', 'y', 'yaw'), map(float, initial_pose)))
        if scan_topic:
            loc['scan_topic'] = scan_topic
        p['emra_localizer'] = {'ros__parameters': loc}
    else:
        a = p['amcl']['ros__parameters']
        a['set_initial_pose'] = initial_pose is not None
        if initial_pose is not None:
            a['initial_pose'] = {'x': float(initial_pose[0]), 'y': float(initial_pose[1]), 'z': 0.0, 'yaw': float(initial_pose[2])}
        if scan_topic:
            a['scan_topic'] = scan_topic
    return p, bt


def build_stack(stack, **kw):
    loc, pl, sm, ct = STACKS[stack]
    return build(localizer=loc, planner=pl, smoother=sm, controller=ct, **kw)


def build_s1(seeds=5):
    """One planner_server with the three planners and one smoother_server with every smoother (EMRA_S once per seed)."""
    d, e = base()
    p = copy.deepcopy(d)
    inf = p['global_costmap']['global_costmap']['ros__parameters']
    inf['inflation_layer'].update(inflation_radius=INFLATION, cost_scaling_factor=COST_SCALING)
    inf['plugins'] = ['static_layer', 'inflation_layer']            # static costmap only
    pl = p['planner_server']['ros__parameters']
    navfn = pl.pop('GridBased')
    pl['planner_plugins'] = list(PLANNERS)
    pl['NAVFN'] = navfn
    pl['SMAC2D'] = copy.deepcopy(PLANNER['SMAC2D'])
    pl['THETA'] = copy.deepcopy(PLANNER['THETA'])
    names = ['SIMPLE', 'SG', 'CONSTR'] + [f'EMRA_S_{s}' for s in range(1, seeds + 1)]
    ss = {'use_sim_time': False, 'smoother_plugins': names, 'costmap_topic': 'global_costmap/costmap_raw',
          'footprint_topic': 'global_costmap/published_footprint', 'robot_base_frame': 'base_footprint'}
    for n in names:
        ss[n] = smoother_block('EMRA_S', e, int(n.rsplit('_', 1)[1])) if n.startswith('EMRA_S') else smoother_block(n, e)
    p['smoother_server'] = {'ros__parameters': ss}
    return p


def write(params, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False, default_flow_style=None, width=140)
    return path


def flat(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flat(v, f'{prefix}{k}.'))
        else:
            out[f'{prefix}{k}'] = v
    return out


def write_loc_params(path):
    """The emra_localizer parameters of the live node as 'key value' lines for the offline evaluation tool."""
    p, _ = build(localizer='EMRA_L')
    with open(path, 'w') as f:
        for k, v in flat(p['emra_localizer']['ros__parameters']).items():
            if isinstance(v, bool):
                v = int(v)
            if isinstance(v, (int, float)):
                f.write(f'{k} {v}\n')
    return path
