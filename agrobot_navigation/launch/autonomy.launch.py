#!/usr/bin/env python3
"""
autonomy.launch.py

Unified master launch file for agrobot_navigation:
  - mode:=mapping       (SLAM Toolbox + auto-save on Ctrl+C)
  - explore:=true       (SLAM Toolbox + Nav2 + Frontier Explorer + auto-save & exit)
  - mode:=localization  (Map Server + localizer + Nav2; the localizer depends on the stack)
  - stack:=default|emra
        default: AMCL + global_localizer spin, DWB (controller:=emra swaps in the EMRA controller),
                 parameters config/nav2_params.yaml
        emra:    EMRA localizer (no AMCL, no mandatory spin) + EMRA controller + EMRA smoother (every global plan is
                 smoothed: behavior_trees/navigate_to_pose_emra.xml), ALL parameters in config/nav2_params_emra.yaml.
                 `autonomy_emra.launch.py` is this file with stack:=emra as the default.
  - global_localize:=false (default stack, localization mode without the global_localizer; pose via /initialpose)
  - controller:=dwb|emra  (local controller; empty = the stack's own: dwb / emra)
  - voxel_map:=<dir>    (localization: 3D voxel map -> costmap obstacles + MoveIt planning scene, agrobot_vegetable_scanner)
  - sim:=true           (Gazebo: use_sim_time, maps in maps/sim/, faster limits from sim_speed_overrides.yaml).
                         Combine with any mode:
                         ros2 launch agrobot_gazebo sim.launch.py  +  autonomy.launch.py sim:=true
"""

import os
import shutil
import subprocess
from datetime import datetime

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from agrobot_navigation.maps import resolve_latest_map_yaml, resolve_maps_directory


def build_nav2_core_nodes(param_files: list, use_sim_time: bool, include_waypoint_follower: bool = True,
                          bt_xml: str = ''):
    """Helper to avoid repeating Nav2 server declarations across modes."""
    bt_params = {'use_sim_time': use_sim_time}
    if bt_xml:
        bt_params['default_nav_to_pose_bt_xml'] = bt_xml
    nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            output='screen',
            parameters=param_files + [{'use_sim_time': use_sim_time}],
            remappings=[('/cmd_vel', '/cmd_vel_nav')],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=param_files + [{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=param_files + [{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=param_files + [{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=param_files + [bt_params],
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=param_files + [{'use_sim_time': use_sim_time}],
            remappings=[
                ('/cmd_vel', '/cmd_vel_nav'),
                ('/cmd_vel_smoothed', '/cmd_vel'),
            ],
        ),
    ]

    managed_names = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    if include_waypoint_follower:
        nodes.append(
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                parameters=param_files + [{'use_sim_time': use_sim_time}],
            )
        )
        managed_names.insert(5, 'waypoint_follower')

    nodes.append(
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': managed_names,
            }],
        )
    )
    return nodes


def launch_setup(context, *args, **kwargs):
    pkg_name = 'agrobot_navigation'
    share_dir = get_package_share_directory(pkg_name)
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    map_name_arg = LaunchConfiguration('map_name').perform(context).strip()
    explore_arg = LaunchConfiguration('explore').perform(context).strip().lower()
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).strip().lower()

    sim = LaunchConfiguration('sim').perform(context).strip().lower() in ('true', '1', 'yes')

    explore = explore_arg in ('true', '1', 'yes')
    use_sim_time = use_sim_time_str in ('true', '1', 'yes') or sim

    maps_dir = resolve_maps_directory(pkg_name)
    if sim:
        # Simulated maps never touch the real robot's maps / latest_map.txt
        maps_dir = os.path.join(maps_dir, 'sim')
        os.makedirs(maps_dir, exist_ok=True)

    if explore:
        mode = 'mapping'

    stack = LaunchConfiguration('stack').perform(context).strip().lower()
    if stack not in ('default', 'emra'):
        raise RuntimeError(f"stack:='{stack}' invalid; use default or emra")
    emra_stack = stack == 'emra'
    controller = LaunchConfiguration('controller').perform(context).strip().lower() or ('emra' if emra_stack else 'dwb')
    if controller not in ('dwb', 'emra'):
        raise RuntimeError(f"controller:='{controller}' invalid; use dwb or emra")
    if emra_stack and controller != 'emra':
        raise RuntimeError(f"controller:='{controller}': the EMRA stack always uses the EMRA controller "
                           "(use stack:=default for DWB)")
    if emra_stack:
        # ONE parameter file for the whole EMRA stack: Nav2 + EMRA controller + EMRA smoother + EMRA localizer
        nav2_params_path = os.path.join(share_dir, 'config', 'nav2_params_emra.yaml')
        # EMRA stack BT: Nav2's default navigate-to-pose tree + SmoothPath (EMRA smoother) after every replan
        bt_xml = os.path.join(share_dir, 'behavior_trees', 'navigate_to_pose_emra.xml')
    else:
        nav2_params_path = os.path.join(share_dir, 'config', 'nav2_params.yaml')
        bt_xml = ''
    # Nav2 parameter files (later wins): the stack's file, [default stack + controller:=emra: the EMRA controller's
    # parameters], then the faster simulation limits
    nav2_files = [nav2_params_path]
    if controller == 'emra' and not emra_stack:
        # the EMRA controller's parameters live in the EMRA stack's file: take only controller_server.FollowPath
        import yaml
        with open(os.path.join(share_dir, 'config', 'nav2_params_emra.yaml')) as fh:
            fp = yaml.safe_load(fh)['controller_server']['ros__parameters']['FollowPath']
        if sim:
            # this dict would win over sim_speed_overrides.yaml: leave the keys that file sets to it
            with open(os.path.join(share_dir, 'config', 'sim_speed_overrides.yaml')) as fh:
                for k in yaml.safe_load(fh)['controller_server']['ros__parameters']['FollowPath']:
                    fp.pop(k, None)
        nav2_files.append({f'FollowPath.{k}': v for k, v in fp.items()})
    if sim:
        nav2_files.append(os.path.join(share_dir, 'config', 'sim_speed_overrides.yaml'))
    slam_params_path = os.path.join(share_dir, 'config', 'slam_toolbox_params.yaml')
    # loop_closure:=false: slam_toolbox without loop closing (no map->odom jumps, the drift stays in the map)
    loop_closure = LaunchConfiguration('loop_closure').perform(context).strip().lower() not in ('false', '0', 'no')
    if not loop_closure:
        import tempfile
        import yaml
        with open(slam_params_path, encoding='utf-8') as fh:
            slam_cfg = yaml.safe_load(fh)
        slam_cfg['slam_toolbox']['ros__parameters']['do_loop_closing'] = False
        slam_params_path = os.path.join(tempfile.gettempdir(), f'slam_no_loop_{os.getuid()}.yaml')   # one file, not one per launch
        with open(slam_params_path, 'w', encoding='utf-8') as fh:
            yaml.safe_dump(slam_cfg, fh)

    actions = []

    # =========================================================================
    # MODE A: MAPPING (Manual or Autonomous Exploration)
    # =========================================================================
    if mode == 'mapping':
        if map_name_arg:
            clean_name = (
                map_name_arg[:-5] if map_name_arg.endswith('.yaml') else map_name_arg
            )
        else:
            clean_name = f"map_{datetime.now().strftime('%Y%m%d_%H%M%S')}"

        map_save_prefix = os.path.join(maps_dir, clean_name)
        slam_launch_dir = os.path.join(get_package_share_directory('slam_toolbox'), 'launch')

        actions.append(
            LogInfo(
                msg=f"[Autonomy] Starting MAPPING mode (explore={explore}). "
                    f"Map will be saved to: {map_save_prefix}.yaml/.pgm"
            )
        )

        record = LaunchConfiguration('record').perform(context).strip().lower() in ('true', '1', 'yes')
        # arm sweep while mapping (sweep:=auto follows record): the camera must face the crop rows for the 3D survey.
        # Sweep-only scanner (servo + canopy_scanner, no detector / registry); it waits for arm_controller itself.
        # Not with explore: without a detector the scanner would cap Nav2's speed for coverage.
        sweep_arg = LaunchConfiguration('sweep').perform(context).strip().lower()
        sweep = record if sweep_arg in ('', 'auto') else sweep_arg in ('true', '1', 'yes')
        if sweep and not explore:
            actions.append(LogInfo(msg='[Autonomy] arm holds the camera still, facing the row'))
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('agrobot_vegetable_scanner'), 'launch', 'scanner.launch.py')),
                launch_arguments={'sim': str(sim).lower(), 'detector': 'false', 'registry': 'false',
                                  'scanner': 'true', 'servo': 'true',
                                  # still camera (the servos lag their reported angle), ~9 deg down: lidar plane in view from 0.4 m
                                  'hold_wrist': '0.03'}.items()))
        if record:
            # 3D survey beside the map: <name>_3d/{bag, params, survey_info.yaml}; build it with build_voxel_map.py
            sdir = os.path.join(maps_dir, clean_name + '_3d')
            if os.path.exists(os.path.join(sdir, 'bag')):     # ros2 bag record refuses an existing folder: keep the old one
                os.rename(os.path.join(sdir, 'bag'), os.path.join(sdir, 'bag_' + datetime.now().strftime('%Y%m%d_%H%M%S')))
            os.makedirs(os.path.join(sdir, 'params'), exist_ok=True)
            shutil.copy(slam_params_path, os.path.join(sdir, 'params', 'slam_toolbox_params.yaml'))
            for p in [x for x in nav2_files if isinstance(x, str)]:
                shutil.copy(p, os.path.join(sdir, 'params'))
            with open(os.path.join(sdir, 'survey_info.yaml'), 'w', encoding='utf-8') as fh:
                fh.write(f"map: {clean_name}\nstarted: {datetime.now().isoformat(timespec='seconds')}\n"
                         f"sim: {sim}\nloop_closure: {loop_closure}\nlaunch: {os.path.basename(__file__)} stack:={stack}\n")
            actions.append(LogInfo(msg=f"[Autonomy] RECORDING survey bag to {sdir}/bag"))
            # when mapping stops: push map + survey to the PC (survey_push.sh waits for the saved map and the closed
            # bag; it runs in its own session, so Ctrl-C / the shutdown does not stop it)
            push = os.path.join(get_package_prefix('agrobot_vegetable_scanner'), 'lib', 'agrobot_vegetable_scanner',
                                'survey_push.sh')
            actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
                function=lambda _ctx: [subprocess.Popen(
                    [push, maps_dir, clean_name], start_new_session=True, stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)] and [])])))
            actions.append(ExecuteProcess(
                cmd=['ros2', 'bag', 'record', '-o', os.path.join(sdir, 'bag'), '--qos-profile-overrides-path',
                     os.path.join(share_dir, 'config', 'survey_record_qos.yaml')]
                    + (['--use-sim-time'] if use_sim_time else [])
                    + ['/camera/image_raw/compressed', '/camera/camera_info', '/tf', '/tf_static', '/joint_states',
                       '/scan', '/odometry/filtered']
                    + (['/ground_truth/poses'] if sim else []),
                output='log'))

        slam_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_launch_dir, 'online_async_launch.py')
            ),
            launch_arguments={
                'slam_params_file': slam_params_path,
                'use_sim_time': str(use_sim_time),
            }.items(),
        )
        actions.append(slam_launch)

        autosaver_node = Node(
            package=pkg_name,
            executable='map_autosaver.py',
            name='map_autosaver',
            output='screen',
            parameters=[{
                'map_save_prefix': map_save_prefix,
                'maps_dir': maps_dir,
                'map_name': clean_name,
            }],
        )
        actions.append(autosaver_node)

        actions.append(
            RegisterEventHandler(
                OnShutdown(
                    on_shutdown=[
                        LogInfo(msg=f"[Autonomy] Saving map '{clean_name}' before exit..."),
                    ]
                )
            )
        )

        if explore:
            actions.extend(
                build_nav2_core_nodes(nav2_files, use_sim_time, include_waypoint_follower=False, bt_xml=bt_xml)
            )

            explorer_node = Node(
                package=pkg_name,
                executable='frontier_explorer.py',
                name='frontier_explorer',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'min_frontier_size': 8,
                    'goal_timeout_s': 45.0,
                }],
            )
            actions.append(TimerAction(period=6.0, actions=[explorer_node]))

            actions.append(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=explorer_node,
                        on_exit=[
                            LogInfo(msg='[Autonomy] Exploration complete & map saved. Exiting.'),
                            EmitEvent(event=Shutdown(reason='Exploration finished')),
                        ],
                    )
                )
            )

    # =========================================================================
    # MODE B: INDOOR LOCALIZATION + NAV2 (AMCL + Global Localizer)
    # =========================================================================
    elif mode == 'localization':
        map_yaml_path = resolve_latest_map_yaml(maps_dir, map_name_arg)
        if not os.path.isfile(map_yaml_path):
            raise RuntimeError(f"Map file not found: {map_yaml_path}")

        actions.append(
            LogInfo(msg="[Autonomy] Starting LOCALIZATION mode" + (" (EMRA localizer, no AMCL)" if emra_stack else "")
                        + f" using map: {map_yaml_path}")
        )

        # optional fixed initial pose "x,y,yaw" (simulation trials); empty = default stack: the pose comes from
        # global_localizer, EMRA stack: global search from the first scan
        initial = []
        init_str = LaunchConfiguration('initial_pose').perform(context).strip()
        if init_str:
            ix, iy, iyaw = [float(v) for v in init_str.split(',')]
            initial = [{'set_initial_pose': True, 'initial_pose.x': ix, 'initial_pose.y': iy, 'initial_pose.yaw': iyaw}]
            if not emra_stack:
                initial[0]['initial_pose.z'] = 0.0
        if emra_stack:
            localizer = Node(package=pkg_name, executable='emra_localizer', name='emra_localizer', output='screen',
                             parameters=[nav2_params_path, {'use_sim_time': use_sim_time}] + initial)
        else:
            localizer = Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                             parameters=[nav2_params_path, {'use_sim_time': use_sim_time}] + initial)

        localization_nodes = [
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[
                    nav2_params_path,
                    {'use_sim_time': use_sim_time, 'yaml_filename': map_yaml_path},
                ],
            ),
            localizer,
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'node_names': ['map_server', 'emra_localizer' if emra_stack else 'amcl'],
                }],
            ),
        ]

        global_localizer_node = Node(
            package=pkg_name,
            executable='global_localizer.py',
            name='global_localizer',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        )

        # 3D voxel layer: voxel_map:=<dir> explicitly, or voxel:=true -> the survey beside the chosen map
        voxel_map = os.path.expanduser(LaunchConfiguration('voxel_map').perform(context).strip())
        if not voxel_map and LaunchConfiguration('voxel').perform(context).strip().lower() in ('true', '1', 'yes'):
            from agrobot_vegetable_scanner.voxel.survey import red_banner, survey_dir
            sd = survey_dir(map_yaml_path)
            if os.path.isfile(os.path.join(sd, 'voxels.npz')):
                voxel_map = sd
            else:
                red_banner(['NO VOXEL LAYER FOUND', f'for map {os.path.basename(map_yaml_path)}',
                            'run build_voxel_map.py after a mapping run with record:=true',
                            'continuing with the default localization setup (no voxel layer)'])
        if voxel_map:
            actions.append(LogInfo(msg=f"[Autonomy] 3D voxel layer: {voxel_map}"))
            # built from the recorded poses although slam_toolbox's map -> odom jumped (loop closure): misaligned
            report = os.path.join(voxel_map if os.path.isdir(voxel_map) else os.path.dirname(voxel_map),
                                  'build_report.json')
            if os.path.isfile(report):
                import json
                with open(report, encoding='utf-8') as fh:
                    rep = json.load(fh)
                if rep.get('poses') == 'tf' and rep.get('map_odom_jumps', 0) > 0:
                    from agrobot_vegetable_scanner.voxel.survey import red_banner
                    red_banner(['WARNING: VOXEL LAYER MAY BE MISALIGNED',
                                f"built from the recorded poses, but map->odom jumped {rep['map_odom_jumps']} time(s) "
                                f"(up to {rep.get('map_odom_jump_max_cm', '?')} cm, slam loop closure)",
                                'rebuild: build_voxel_map.py <survey> --poses relocalize'])
            nav2_files.append(os.path.join(get_package_share_directory('agrobot_vegetable_scanner'), 'config',
                                           'nav2_voxel_layer.yaml'))
            actions.append(Node(package='agrobot_vegetable_scanner', executable='voxel_map_server.py',
                                name='voxel_map_server', output='screen',
                                parameters=[{'map': voxel_map, 'use_sim_time': use_sim_time}]))

        actions.extend(localization_nodes)
        actions.extend(build_nav2_core_nodes(nav2_files, use_sim_time, bt_xml=bt_xml))
        if not emra_stack and LaunchConfiguration('global_localize').perform(context).strip().lower() in (
                'true', '1', 'yes'):
            actions.append(TimerAction(period=3.0, actions=[global_localizer_node]))

    else:
        raise RuntimeError(
            f"Unknown mode '{mode}'. Valid options: 'mapping' or 'localization'."
        )

    return actions


def generate_launch_description(default_stack='default'):
    return LaunchDescription([
        DeclareLaunchArgument(
            'stack',
            default_value=default_stack,
            description="'default' = AMCL + global_localizer + DWB (nav2_params.yaml); 'emra' = EMRA localizer + "
                        "EMRA controller + EMRA smoother (nav2_params_emra.yaml)",
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='localization',
            description="Operation mode: 'mapping' or 'localization'",
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description='Map name (without .yaml). Auto-generated in mapping if empty; '
                        'uses last saved map in localization if empty.',
        ),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='If true, automatically runs SLAM + Frontier Exploration, '
                        'saves map on completion, and exits.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'global_localize',
            default_value='true',
            description='localization mode, default stack: run global_localizer (spin + scatter). false = AMCL waits '
                        'for /initialpose (used by the simulation trial scripts). Ignored by the EMRA stack',
        ),
        DeclareLaunchArgument(
            'initial_pose',
            default_value='',
            description="localization mode: fixed start pose 'x,y,yaw' (default stack: AMCL initial pose, use with "
                        "global_localize:=false; EMRA stack: skips the global search)",
        ),
        DeclareLaunchArgument(
            'controller',
            default_value='',
            description="Nav2 local controller: 'dwb' or 'emra' (EMRA plugin of this package; its parameters are read "
                        "from config/nav2_params_emra.yaml); empty = the stack's own (default: dwb, emra: emra)",
        ),
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Gazebo simulation: implies use_sim_time and keeps maps in maps/sim/',
        ),
        DeclareLaunchArgument(
            'voxel_map',
            default_value='',
            description="localization mode: directory (or voxels.npz) of a 3D voxel map from agrobot_vegetable_scanner: "
                        "adds its obstacle footprint to the costmaps and serves it to MoveIt; empty = off",
        ),
        DeclareLaunchArgument('loop_closure', default_value='true',
                              description="mapping mode: false = slam_toolbox without loop closing (no map->odom jumps)"),
        DeclareLaunchArgument('sweep', default_value='auto',
                              description="mapping mode: arm holds the camera facing the row (3D survey); auto = with record:=true"),
        DeclareLaunchArgument('record', default_value='false',
                              description="mapping mode: also record the 3D survey (camera, TF, joints) + the params "
                                          "into <map name>_3d/ beside the map"),
        DeclareLaunchArgument('voxel', default_value='false',
                              description="localization mode: use the 3D voxel layer of the chosen map "
                                          "(<map name>_3d/voxels.npz); a red warning and no layer if it is missing"),
        OpaqueFunction(function=launch_setup),
    ])
