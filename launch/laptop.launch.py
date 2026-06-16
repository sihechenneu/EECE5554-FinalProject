#!/usr/bin/env python3
"""
Laptop-side launch: compute-bound nodes.

Waits for Pi-side topics (/odom, /scan) over the network, then starts
fixed demo map or SLAM → Nav2 → OAK-D spatial detections → mission + explore.

Pair with pi.launch.py on the Raspberry Pi.
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
    RegisterEventHandler,
    ExecuteProcess,
    EmitEvent,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution

from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Package directories
    pkg_tb4_nav = get_package_share_directory('turtlebot4_navigation')
    pkg_explore = get_package_share_directory('explore_lite')

    _this_dir = os.path.dirname(os.path.realpath(__file__))
    _cfg = os.path.join(_this_dir, '..', 'config')
    _maps = os.path.join(_this_dir, '..', 'maps')

    _custom_nav2_yaml = os.path.join(_cfg, 'nav2.yaml')
    _custom_slam_yaml = os.path.join(_cfg, 'slam.yaml')
    _blank_map_yaml = os.path.join(_maps, 'blank_map.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    demo_patrol = LaunchConfiguration('demo_patrol', default='true')
    patrol_area_size = LaunchConfiguration('patrol_area_size', default='3.0')
    patrol_area_center_x = LaunchConfiguration('patrol_area_center_x', default='1.5')
    patrol_area_center_y = LaunchConfiguration('patrol_area_center_y', default='1.5')

    # ── Crash handler ─────────────────────────────────────────────────────
    CRASH_IGNORE_SUBSTRINGS = ['wait_for', 'tf2_echo']

    def shutdown_on_crash(event, context):
        if event.returncode != 0 and event.returncode is not None:
            proc_name = getattr(event, 'action', None)
            cmd_str = str(getattr(proc_name, 'cmd', '')) if proc_name else ''
            for ignore in CRASH_IGNORE_SUBSTRINGS:
                if ignore in cmd_str:
                    return [
                        LogInfo(msg=f'[laptop] Process (PID {event.pid}) exited with code {event.returncode} — ignored.')
                    ]
            return [
                LogInfo(msg=f'[laptop] FATAL: Process (PID {event.pid}) died with code {event.returncode}. Shutting down.'),
                EmitEvent(event=Shutdown(reason=f'Process crashed with code {event.returncode}'))
            ]
        return []

    crash_handler = RegisterEventHandler(
        OnProcessExit(on_exit=shutdown_on_crash)
    )

    # ── STAGE 1: Wait for Pi-side topics ──────────────────────────────────
    wait_for_odom = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "[laptop] Waiting for Pi-side /odom and /scan..."; '
             'while ! ros2 topic type /odom > /dev/null 2>&1; do sleep 1; done; '
             'echo "[laptop] /odom detected, waiting for /scan..."; '
             'while ! ros2 topic type /scan > /dev/null 2>&1; do sleep 1; done; '
             'echo "[laptop] /odom and /scan detected!"'],
        output='screen'
    )

    # ── STAGE 2: Map source ──────────────────────────────────────────────
    fixed_map_actions = [
        LogInfo(
            msg='[laptop] Demo patrol enabled: starting fixed 3x3 map...',
            condition=IfCondition(demo_patrol),
        ),
        Node(
            package='core',
            executable='static_map_publisher',
            name='static_map_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'yaml_filename': _blank_map_yaml,
                'frame_id': 'map',
                'publish_period': 1.0,
            }],
            condition=IfCondition(demo_patrol),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_static_tf',
            output='screen',
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', '0.0',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'map',
                '--child-frame-id', 'odom',
            ],
            condition=IfCondition(demo_patrol),
        ),
    ]

    wait_for_fixed_map = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "[laptop] Waiting 3s for fixed map publisher..."; '
             'sleep 3; '
             'echo "[laptop] Fixed map publisher startup window complete."'],
        output='screen',
        condition=IfCondition(demo_patrol),
    )

    slam_actions = [
        LogInfo(
            msg='[laptop] Demo patrol disabled: starting SLAM...',
            condition=UnlessCondition(demo_patrol),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_tb4_nav, 'launch', 'slam.launch.py'])
            ),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('sync', 'true'),
                ('params', _custom_slam_yaml),
            ],
            condition=UnlessCondition(demo_patrol),
        ),
    ]

    wait_for_slam_map = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "[laptop] Ensuring slam_toolbox is active..."; '
             'sleep 3; '
             'ros2 lifecycle set /slam_toolbox configure 2>/dev/null; '
             'sleep 1; '
             'ros2 lifecycle set /slam_toolbox activate 2>/dev/null; '
             'echo "[laptop] Waiting for /map data..."; '
             'while ! ros2 topic echo /map --once 2>/dev/null '
             '| grep -q "frame_id"; do sleep 2; done; '
             'echo "[laptop] /map is publishing!"'],
        output='screen',
        condition=UnlessCondition(demo_patrol),
    )

    # ── STAGE 3: Nav2 ────────────────────────────────────────────────────
    # Nav2's navigation_launch.py hardcodes a lifecycle_nodes list with 10
    # nodes and passes it directly to the lifecycle manager, ignoring nav2.yaml.
    # We use our own nav2_custom.launch.py wrapper to override the list.
    nav2_actions = [
        LogInfo(msg='[laptop] Starting Nav2...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(_this_dir, 'nav2_custom.launch.py')
            ),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('params_file', _custom_nav2_yaml),
            ],
        ),
    ]

    # Manually configure + activate Nav2 nodes via CLI.
    # The lifecycle manager is unreliable over discovery server setups
    # (service response timeouts cause it to stall), so we do it ourselves.
    _nav2_nodes = ' '.join([
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
    ])
    wait_for_nav2 = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "[laptop] Waiting for Nav2 nodes to appear..."; '
             'sleep 5; '
             f'for node in {_nav2_nodes}; do '
             '  echo "[laptop] Configuring $node..."; '
             '  until ros2 lifecycle set /$node configure 2>&1 | grep -q "Transitioning"; do '
             '    sleep 1; '
             '  done; '
             '  echo "[laptop] $node configured."; '
             'done; '
             f'for node in {_nav2_nodes}; do '
             '  echo "[laptop] Activating $node..."; '
             '  until ros2 lifecycle set /$node activate 2>&1 | grep -q "Transitioning"; do '
             '    sleep 1; '
             '  done; '
             '  echo "[laptop] $node active."; '
             'done; '
             'echo "[laptop] All Nav2 nodes activated!"'],
        output='screen'
    )

    # ── STAGE 4: Wait for OAK-D detections from Pi ──────────────────────
    wait_for_camera = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "[laptop] Waiting for Pi-side /oakd/nn/spatial_detections..."; '
             'while ! ros2 topic type /oakd/nn/spatial_detections > /dev/null 2>&1; do sleep 1; done; '
             'echo "[laptop] /oakd/nn/spatial_detections detected!"'],
        output='screen'
    )

    # ── STAGE 5: Mission nodes ───────────────────────────────────────────
    mission_actions = [
        LogInfo(msg='[laptop] Starting mission orchestration...'),
        Node(
            package='core',
            executable='mission_state_machine',
            name='mission_state_machine',
            output='screen',
            parameters=[{
                'demo_patrol_enabled': ParameterValue(demo_patrol, value_type=bool),
                'patrol_area_center_x': ParameterValue(patrol_area_center_x, value_type=float),
                'patrol_area_center_y': ParameterValue(patrol_area_center_y, value_type=float),
                'patrol_area_size_x': ParameterValue(patrol_area_size, value_type=float),
                'patrol_area_size_y': ParameterValue(patrol_area_size, value_type=float),
            }],
        ),
        Node(
            package='core',
            executable='px100_arm_controller',
            name='px100_arm_controller',
            namespace='px100',
            output='screen',
            remappings=[('pickup_trash', '/pickup_trash')],
        ),
        TimerAction(
            period=15.0,
            condition=UnlessCondition(demo_patrol),
            actions=[
                LogInfo(msg='[laptop] Starting frontier explorer...'),
                Node(
                    package='explore_lite',
                    executable='explore',
                    name='explore_node',
                    output='screen',
                    parameters=[
                        os.path.join(pkg_explore, 'config', 'params.yaml'),
                        {'use_sim_time': use_sim_time},
                    ],
                    remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                ),
            ]
        )
    ]

    # ── Assemble ──────────────────────────────────────────────────────────
    ld = LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use simulation (bag) clock'),
        DeclareLaunchArgument(
            'demo_patrol',
            default_value='true',
            description='Use bounded random patrol instead of frontier exploration',
        ),
        DeclareLaunchArgument(
            'patrol_area_size',
            default_value='3.0',
            description='Side length in meters for the square bounded random patrol area',
        ),
        DeclareLaunchArgument(
            'patrol_area_center_x',
            default_value='1.5',
            description='Map-frame x coordinate for the center of the demo patrol area',
        ),
        DeclareLaunchArgument(
            'patrol_area_center_y',
            default_value='1.5',
            description='Map-frame y coordinate for the center of the demo patrol area',
        ),
    ])
    ld.add_action(crash_handler)
    ld.add_action(LogInfo(msg='[laptop] ===== Laptop Launch: Compute Nodes ====='))

    # Stage 1 → 2
    ld.add_action(wait_for_odom)

    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_odom,
            on_exit=fixed_map_actions + [wait_for_fixed_map] + slam_actions + [wait_for_slam_map]
        )
    ))

    # Stage 2 → 3 (either fixed-map path or SLAM path — whichever ran fires Nav2)
    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_fixed_map,
            on_exit=nav2_actions + [wait_for_nav2]
        )
    ))
    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_slam_map,
            on_exit=nav2_actions + [wait_for_nav2]
        )
    ))

    # Stage 3 → 4 (wait for camera in parallel with nav2 ready)
    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2,
            on_exit=[wait_for_camera]
        )
    ))

    # Stage 4 → 5
    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_camera,
            on_exit=mission_actions
        )
    ))

    return ld
