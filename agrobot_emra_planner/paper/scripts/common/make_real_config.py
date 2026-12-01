#!/usr/bin/env python3
"""configs/nav2_params.yaml (Gazebo, unchanged) -> configs/nav2_params_real.yaml + BT files for the real robot.
Differences (logged in NOTES.md): use_sim_time false; only NAVFN and ASEMRA loaded; AMCL gets no initial pose (the repo's global_localizer.py localizes it); precise_goal_checker added
(used only by the REPOSITION BT, together with creep_progress_checker); measured BTs name general_goal_checker explicitly (required once two goal checkers are loaded; same behaviour)."""
import copy, os, yaml
ROOT = os.path.expanduser('~/emra_results'); CFG = f'{ROOT}/configs'
P = yaml.safe_load(open(f'{CFG}/nav2_params.yaml'))
def sim_off(d):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == 'use_sim_time': d[k] = False
            else: sim_off(v)
sim_off(P)
ps = P['planner_server']['ros__parameters']
keep = {'NAVFN', 'ASEMRA'}
for k in [k for k in ps if isinstance(ps[k], dict) and 'plugin' in ps[k] and k not in keep]: del ps[k]
ps['planner_plugins'] = ['NAVFN', 'ASEMRA']
cs = P['controller_server']['ros__parameters']
cs['goal_checker_plugins'] = ['general_goal_checker', 'precise_goal_checker']
cs.pop('progress_checker_plugin', None)
cs['progress_checker_plugins'] = ['progress_checker', 'creep_progress_checker']
cs['creep_progress_checker'] = {'plugin': 'nav2_controller::SimpleProgressChecker', 'required_movement_radius': 0.02, 'movement_time_allowance': 30.0}   # reposition BT only: allows the last cm
cs['precise_goal_checker'] = {'plugin': 'nav2_controller::SimpleGoalChecker', 'xy_goal_tolerance': 0.05, 'yaw_goal_tolerance': 0.10, 'stateful': True}
s1 = yaml.safe_load(open(f'{ROOT}/env_A/queries.yaml'))['q1']['start']
P['amcl']['ros__parameters'].update({'set_initial_pose': False, 'always_reset_initial_pose': False})   # pose comes ONLY from global_localizer.py (repo script), never from a guess
yaml.safe_dump(P, open(f'{CFG}/nav2_params_real.yaml', 'w'), sort_keys=False, default_flow_style=None, width=200)
stock = open('/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml').read()
tag = '<FollowPath path="{path}" controller_id="{selected_controller}"'
assert tag in stock and 'default_planner="GridBased"' in stock
for name, planner, gc, pc in (('NAVFN', 'NAVFN', 'general_goal_checker', 'progress_checker'), ('ASEMRA', 'ASEMRA', 'general_goal_checker', 'progress_checker'), ('REPOSITION', 'ASEMRA', 'precise_goal_checker', 'creep_progress_checker')):
    open(f'{CFG}/bt_real/navigate_to_pose_{name}.xml', 'w').write(stock.replace('default_planner="GridBased"', f'default_planner="{planner}"').replace(tag, tag + f' goal_checker_id="{gc}" progress_checker_id="{pc}"'))
print('written nav2_params_real.yaml and BTs NAVFN / ASEMRA / REPOSITION')
