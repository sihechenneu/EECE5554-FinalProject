#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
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
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node, PushRosNamespace, SetParameter

from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    lc = LaunchContext()

    diagnostics_enable = EnvironmentVariable('TURTLEBOT4_DIAGNOSTICS', default_value='1')
    namespace = EnvironmentVariable('ROBOT_NAMESPACE', default_value='')

    # Package directories
    pkg_tb4_bringup = get_package_share_directory('turtlebot4_bringup')
    pkg_tb4_description = get_package_share_directory('turtlebot4_description')
    pkg_tb4_diagnostics = get_package_share_directory('turtlebot4_diagnostics')
    pkg_tb4_nav = get_package_share_directory('turtlebot4_navigation')
    pkg_oakd_bringup = get_package_share_directory('oakd_bringup')
    pkg_explore = get_package_share_directory('explore_lite')
    pkg_ground_projection = get_package_share_directory('ground_projection')

    _this_dir = os.path.dirname(os.path.realpath(__file__))
    _cfg = os.path.join(_this_dir, '..', 'config')

    _custom_robot_yaml = os.path.join(_cfg, 'robot.yaml')
    _custom_nav2_yaml = os.path.join(_cfg, 'nav2.yaml')
    _custom_slam_yaml = os.path.join(_cfg, 'slam.yaml')

    param_file_cmd = DeclareLaunchArgument(
        'param_file',
        default_value=_custom_robot_yaml,
        description='TurtleBot4 parameter file (defaults to config/robot.yaml)',
    )
    param_file = LaunchConfiguration('param_file')

    namespaced_param_file = RewrittenYaml(
        source_file=param_file,
        root_key=namespace,
        param_rewrites={},
        convert_types=True,
    )

    # Processes that are known to crash and auto-restart, or exit intentionally
    CRASH_IGNORE_SUBSTRINGS = ['create3_republisher', 'wait_for', 'tf2_echo']

    def shutdown_on_crash(event, context):
        if event.returncode != 0 and event.returncode is not None:
            # Check if this is a process we should ignore
            proc_name = getattr(event, 'action', None)
            cmd_str = str(getattr(proc_name, 'cmd', '')) if proc_name else ''
            for ignore in CRASH_IGNORE_SUBSTRINGS:
                if ignore in cmd_str:
                    return [
                        LogInfo(msg=f'[system] Process (PID {event.pid}) exited with code {event.returncode} — ignored (recoverable).')
                    ]
            return [
                LogInfo(msg=f'[system] FATAL ERROR: Process (PID {event.pid}) died with exit code {event.returncode}. Shutting down entire system.'),
                EmitEvent(event=Shutdown(reason=f'Process crashed with code {event.returncode}'))
            ]
        return []

    crash_handler = RegisterEventHandler(
        OnProcessExit(on_exit=shutdown_on_crash)
    )

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_tb4_bringup, 'launch', 'robot.launch.py'])
        ),
        launch_arguments=[
            ('model', 'standard'),
            ('param_file', namespaced_param_file),
        ],
    )

    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_tb4_bringup, 'launch', 'rplidar.launch.py'])
        ),
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [pkg_tb4_description, 'launch', 'robot_description.launch.py']
            )
        ),
        launch_arguments=[('model', 'standard')],
    )

    tb4_actions = [
        PushRosNamespace(namespace),
        robot_launch,
        rplidar_launch,
        description_launch,
    ]

    if diagnostics_enable.perform(lc) == '1':
        tb4_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [pkg_tb4_diagnostics, 'launch', 'diagnostics.launch.py']
                    )
                ),
                launch_arguments=[('namespace', namespace)],
            )
        )

    # -------------------------------------------------------------------------
    # STAGE 1: Wait for /odom
    # -------------------------------------------------------------------------
    wait_for_odom = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "Waiting for /odom and /scan to physically appear..."; '
             'while ! ros2 topic type /odom > /dev/null 2>&1; do sleep 1; done; '
             'echo "/odom detected, waiting for /scan..."; '
             'while ! ros2 topic type /scan > /dev/null 2>&1; do sleep 1; done; '
             'echo "/odom and /scan detected!"'],
        output='screen'
    )

    # -------------------------------------------------------------------------
    # STAGE 2: Start SLAM, wait for /map
    # -------------------------------------------------------------------------
    slam_actions = [
        LogInfo(msg='[system] /odom detected! Starting SLAM...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_tb4_nav, 'launch', 'slam.launch.py'])
            ),
            launch_arguments=[
                ('use_sim_time', 'false'),
                ('sync', 'true'),
                ('params', _custom_slam_yaml),
            ],
        ),
    ]

    wait_for_map = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "Waiting for /map topic AND map TF frame..."; '
             'while ! ros2 topic type /map > /dev/null 2>&1; do sleep 1; done; '
             'echo "/map topic detected, waiting for TF frame..."; '
             'while ! timeout 3 ros2 run tf2_ros tf2_echo map odom 2>&1 '
             '| grep -q "Translation"; do sleep 1; done; '
             'echo "map TF frame is live!"'],
        output='screen'
    )

    # -------------------------------------------------------------------------
    # STAGE 3: Start Nav2, wait for /navigate_to_pose
    # -------------------------------------------------------------------------
    nav2_actions = [
        LogInfo(msg='[system] /map detected! Starting Nav2...'),
        GroupAction(
            actions=[
                SetParameter(name='bond_timeout', value=60.0),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        PathJoinSubstitution([pkg_tb4_nav, 'launch', 'nav2.launch.py'])
                    ),
                    launch_arguments=[
                        ('use_sim_time', 'false'),
                        ('params_file', _custom_nav2_yaml),
                    ],
                ),
            ]
        )
    ]

    wait_for_nav2 = ExecuteProcess(
        cmd=['/bin/bash', '-c', 'echo "Waiting for /navigate_to_pose action server..."; while ! ros2 action list 2>/dev/null | grep "/navigate_to_pose" > /dev/null; do sleep 1; done; echo "/navigate_to_pose detected!"'],
        output='screen'
    )

    # -------------------------------------------------------------------------
    # STAGE 5: Start Mission Nodes (Explore + Machine)
    # -------------------------------------------------------------------------
    mission_actions = [
        LogInfo(msg='[system] Camera is online! Starting frontier explorer...'),
        Node(
            package='explore_lite',
            executable='explore',
            name='explore_node',
            output='screen',
            parameters=[
                os.path.join(pkg_explore, 'config', 'params.yaml'),
                {'use_sim_time': False},
            ],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        TimerAction(
            period=10.0,
            actions=[
                LogInfo(msg='[system] System settled. Starting core orchestrators...'),
                Node(
                    package='core',
                    executable='mission_state_machine',
                    name='mission_state_machine',
                    output='screen',
                ),
                Node(
                    package='core',
                    executable='px100_arm_controller',
                    name='px100_arm_controller',
                    output='screen',
                ),
            ]
        )
    ]

    # -------------------------------------------------------------------------
    # STAGE 4: Start Camera, wait for OAK-D Neural Network
    # -------------------------------------------------------------------------
    camera_actions = [
        LogInfo(msg='[system] Starting OAK-D with YOLO configuration...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_oakd_bringup, 'launch', 'camera.launch.py'])
            ),
        ),
        LogInfo(msg='[system] Starting ground_projection (depth to LaserScan)...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_ground_projection, 'launch', 'ground_projection.launch.py'])
            ),
        ),
        LogInfo(msg='[system] Starting camera_tf_override...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(_this_dir, 'camera_tf_override.launch.py')
            ),
        )
    ]

    wait_for_camera = ExecuteProcess(
        cmd=['/bin/bash', '-c', 'echo "Waiting for OAK-D Neural Network AND Depth Projection..."; while ! (ros2 topic type /oakd/nn/spatial_detections > /dev/null 2>&1 && ros2 topic type /projected_depth_scan > /dev/null 2>&1); do sleep 1; done; echo "/oakd/nn/spatial_detections and /projected_depth_scan detected!"'],
        output='screen'
    )

    # -------------------------------------------------------------------------
    # Assemble
    # -------------------------------------------------------------------------
    ld = LaunchDescription()
    ld.add_action(crash_handler)
    ld.add_action(param_file_cmd)

    ld.add_action(LogInfo(msg='[system] ===== Deterministic Action Launch System ====='))
    
    ld.add_action(GroupAction(tb4_actions))
    ld.add_action(wait_for_odom)

    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_odom,
            on_exit=slam_actions + [wait_for_map]
        )
    ))

    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_map,
            on_exit=camera_actions + [wait_for_camera]
        )
    ))

    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_camera,
            on_exit=nav2_actions + [wait_for_nav2]
        )
    ))

    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2,
            on_exit=mission_actions
        )
    ))

    return ld
