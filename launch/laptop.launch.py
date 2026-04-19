#!/usr/bin/env python3
"""
Laptop-side launch: compute-bound nodes.

Waits for Pi-side topics (/odom, /scan) over the network, then starts
SLAM → Nav2 → OAK-D spatial detections → mission + explore.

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
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


def generate_launch_description():
    # Package directories
    pkg_tb4_nav = get_package_share_directory('turtlebot4_navigation')
    pkg_explore = get_package_share_directory('explore_lite')

    _this_dir = os.path.dirname(os.path.realpath(__file__))
    _cfg = os.path.join(_this_dir, '..', 'config')

    _custom_nav2_yaml = os.path.join(_cfg, 'nav2.yaml')
    _custom_slam_yaml = os.path.join(_cfg, 'slam.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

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
             'echo "[laptop] Waiting 10s for Pi-side nodes to initialize..."; '
             'sleep 10; '
             'echo "[laptop] Pi-side ready — proceeding."'],
        output='screen'
    )

    # ── STAGE 2: SLAM ────────────────────────────────────────────────────
    demo_mode = LaunchConfiguration('demo_mode')

    slam_actions = [
        LogInfo(msg='[laptop] Starting SLAM...', condition=UnlessCondition(demo_mode)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_tb4_nav, 'launch', 'slam.launch.py'])
            ),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('sync', 'true'),
                ('params', _custom_slam_yaml),
            ],
            condition=UnlessCondition(demo_mode),
        ),
        LogInfo(msg='[laptop] Starting Map Server (Demo Mode)...', condition=IfCondition(demo_mode)),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': os.path.join(_this_dir, '..', 'maps', 'blank_map.yaml'), 'use_sim_time': use_sim_time}],
            condition=IfCondition(demo_mode)
        ),
        # Dedicated lifecycle manager for map_server — C++ bonds, no CLI timeouts.
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['map_server'],
                'bond_timeout': 60.0,
            }],
            condition=IfCondition(demo_mode)
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
            condition=IfCondition(demo_mode)
        ),
    ]

    wait_for_slam_map = ExecuteProcess(
        condition=UnlessCondition(demo_mode),
        cmd=['/bin/bash', '-c',
             'echo "[laptop] Waiting for slam_toolbox to become active..."; '
             'sleep 5; '
             'until timeout 10 ros2 lifecycle get /slam_toolbox 2>&1 '
             '| grep -q "active \\[3\\]"; do '
             '  echo "[laptop]   slam_toolbox not yet active, waiting..."; '
             '  sleep 3; '
             'done; '
             'echo "[laptop] slam_toolbox is active."; '
             'echo "[laptop] Waiting for /map data..."; '
             'while ! timeout 10 ros2 topic echo /map --once '
             '--qos-durability transient_local 2>/dev/null '
             '| grep -q "frame_id"; do sleep 2; done; '
             'echo "[laptop] /map is publishing!"'],
        output='screen'
    )

    # Wait for map_server to activate. We cannot poll /map via ros2 topic echo
    # because TRANSIENT_LOCAL topics are invisible to fresh CLI subprocesses
    # over the Discovery Server. The lifecycle_manager activates map_server
    # reliably in ~1.5s; a flat 8s sleep is safe and simple.
    wait_for_demo_map = ExecuteProcess(
        condition=IfCondition(demo_mode),
        cmd=['/bin/bash', '-c',
             'echo "[laptop] Waiting 8s for map_server to activate..."; '
             'sleep 8; '
             'echo "[laptop] map_server assumed active — proceeding."'],
        output='screen'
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


    # ── STAGE 4: Wait for OAK-D detections from Pi ──────────────────────
    # In demo mode the robot only patrols — no OAK-D pickup pipeline needed.
    # In normal mode, give the Pi camera pipeline 30s to come up.
    # ros2 topic type hangs indefinitely over the Discovery Server, so we
    # use a flat sleep instead of polling.
    wait_for_camera = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'if [ "$DEMO_MODE" = "true" ]; then '
             '  echo "[laptop] Demo mode: skipping camera wait (patrol only)."; '
             '  sleep 3; '
             'else '
             '  echo "[laptop] Waiting 30s for Pi-side /oakd/nn/spatial_detections..."; '
             '  sleep 30; '
             '  echo "[laptop] Camera wait done."; '
             'fi'],
        output='screen',
        additional_env={'DEMO_MODE': LaunchConfiguration('demo_mode')},
    )

    # ── STAGE 5: Mission nodes ───────────────────────────────────────────
    mission_actions = [
        LogInfo(msg='[laptop] Starting mission orchestration...'),
        Node(
            package='core',
            executable='nav_path_guard',
            name='nav_path_guard',
            output='screen',
            parameters=[{
                'enabled': True,
                'plan_topic': '/plan',
                'navigate_action_name': 'navigate_to_pose',
                'spin_action_name': 'spin',
                'lookahead_m': 0.35,
                'backward_dot_threshold': 0.0,
                'trigger_cooldown_sec': 3.0,
                'grace_after_spin_sec': 8.0,
                'max_spins_per_goal': 2,
                'failed_spin_backoff_sec': 20.0,
                'max_consecutive_failed_spins': 1,
                'disable_after_failures_sec': 120.0,
                'diag_period_sec': 2.0,
            }],
        ),
        Node(
            package='core',
            executable='mission_state_machine',
            name='mission_state_machine',
            output='screen',
            parameters=[{'demo_mode': LaunchConfiguration('demo_mode')}],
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
            condition=UnlessCondition(demo_mode),
            period=15.0,
            actions=[
                LogInfo(msg='[laptop] Starting frontier explorer...'),
                Node(
                    package='explore_lite',
                    executable='explore',
                    name='explore_node',
                    output='screen',
                    parameters=[
                        os.path.join(pkg_explore, 'config', 'params.yaml'),
                        os.path.join(_cfg, 'explore_laptop.yaml'),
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
        DeclareLaunchArgument('demo_mode', default_value='false',
                              description='Enable demo mode (no SLAM, bounded patrol)'),
    ])
    ld.add_action(crash_handler)
    ld.add_action(LogInfo(msg='[laptop] ===== Laptop Launch: Compute Nodes ====='))

    # Stage 1 → 2
    ld.add_action(wait_for_odom)

    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_odom,
            on_exit=slam_actions + [wait_for_slam_map, wait_for_demo_map]
        )
    ))

    # Stage 2 → 3: map ready → launch nav2 + wait for camera
    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_slam_map,
            on_exit=nav2_actions + [wait_for_camera]
        )
    ))
    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_demo_map,
            on_exit=nav2_actions + [wait_for_camera]
        )
    ))

    # Stage 3 → 4: camera ready → start mission
    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_camera,
            on_exit=mission_actions
        )
    ))

    return ld
