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

    # Custom robot params: power_saver: false so turtlebot4_node does NOT call
    # oakd/stop_camera and interfere with our custom OAK-D launch.
    _custom_robot_yaml = os.path.join(_cfg, 'robot.yaml')

    # Custom Nav2 params: reduced costmap frequencies, obstacle_layer instead of
    # voxel_layer, fake_depth_scan observation source for door threshold detection.
    _custom_nav2_yaml = os.path.join(_cfg, 'nav2.yaml')

    # Custom SLAM params: coarser resolution and lower update rates to reduce RAM/CPU.
    _custom_slam_yaml = os.path.join(_cfg, 'slam.yaml')

    # -------------------------------------------------------------------------
    # TurtleBot4 base parameter file
    # -------------------------------------------------------------------------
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

    # -------------------------------------------------------------------------
    # Global System Crash Monitor
    # -------------------------------------------------------------------------
    def shutdown_on_crash(event, context):
        if event.returncode != 0 and event.returncode is not None:
            return [
                LogInfo(msg=f'[system] FATAL ERROR: Process (PID {event.pid}) died with exit code {event.returncode}. Shutting down entire system.'),
                EmitEvent(event=Shutdown(reason=f'Process crashed with code {event.returncode}'))
            ]
        return []

    crash_handler = RegisterEventHandler(
        OnProcessExit(on_exit=shutdown_on_crash)
    )

    # -------------------------------------------------------------------------
    # TurtleBot4 modules (all standard modules EXCEPT the stock OAK-D camera)
    # -------------------------------------------------------------------------
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_tb4_bringup, 'launch', 'robot.launch.py'])
        ),
        launch_arguments=[
            ('model', 'standard'),
            ('param_file', namespaced_param_file),
        ],
    )

    # joy_teleop omitted — no joystick connected; autonomous operation only.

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

    # -------------------------------------------------------------------------
    # SLAM — builds the map the moment the LiDAR scan comes in
    # Delayed 18.0s to let base + Lidar + Create3 USB0 bridge discover DDS
    # -------------------------------------------------------------------------
    slam_launch = TimerAction(
        period=18.0,
        actions=[
            LogInfo(msg='[system] Starting SLAM (slam_toolbox async)...'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([pkg_tb4_nav, 'launch', 'slam.launch.py'])
                ),
                launch_arguments=[
                    ('use_sim_time', 'false'),
                    ('sync', 'false'),
                    ('params', _custom_slam_yaml),   # coarser res + lower update rates
                ],
            ),
        ],
    )

    # -------------------------------------------------------------------------
    # Nav2 — needs SLAM's /map, so give SLAM 2 s to publish the first map tile
    # -------------------------------------------------------------------------
    nav2_launch = TimerAction(
        period=20.0,
        actions=[
            LogInfo(msg='[system] Starting Nav2 navigation stack...'),
            GroupAction(
                actions=[
                    SetParameter(name='bond_timeout', value=60.0),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            PathJoinSubstitution([pkg_tb4_nav, 'launch', 'nav2.launch.py'])
                        ),
                        launch_arguments=[
                            ('use_sim_time', 'false'),
                            ('params_file', _custom_nav2_yaml),  # reduced frequencies + fake_depth_scan
                        ],
                    ),
                ]
            )
        ],
    )

    # -------------------------------------------------------------------------
    # m-explore — frontier exploration; needs Nav2 online, so delayed 15 s
    # Responds to /explore/resume (Bool) published by the mission state machine
    # -------------------------------------------------------------------------
    explore_node = TimerAction(
        period=40.0,
        actions=[
            LogInfo(msg='[system] Starting frontier explorer (m-explore)...'),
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
        ],
    )

    # -------------------------------------------------------------------------
    # Custom OAK-D + on-device YOLO camera (replaces stock oakd.launch.py)
    # Delayed 25 s: Nav2 + SLAM all settle first, leaving maximum
    # USB bandwidth and CPU headroom for the DepthAI pipeline init.
    # -------------------------------------------------------------------------
    oakd_yolo_launch = TimerAction(
        period=25.0,
        actions=[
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
        ],
    )

    # -------------------------------------------------------------------------
    # Camera TF override — corrects the OAK-D position after physical relocation.
    # Uses a static_transform_publisher to override shell_link → oakd_camera_bracket.
    # Edit default values in camera_tf_override.launch.py to match measurements.
    # -------------------------------------------------------------------------
    camera_tf_override = TimerAction(
        period=25.0,
        actions=[
            LogInfo(msg='[system] Starting camera_tf_override...'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(_this_dir, 'camera_tf_override.launch.py')
                ),
            )
        ]
    )

    # -------------------------------------------------------------------------
    # pointcloud_to_laserscan — slices OAK-D stereo point cloud at floor level
    # to detect door thresholds/frames that the 2-D LiDAR cannot see.
    # min_height / max_height target the door-frame band relative to the camera.
    # Published to /camera_scan.  Started 5 s after the camera.
    # -------------------------------------------------------------------------
    # camera_scan_node = TimerAction(
    #     period=30.0,
    #     actions=[
    #         LogInfo(msg='[system] Starting pointcloud_to_laserscan (door threshold detector)...'),
    #         Node(
    #             package='pointcloud_to_laserscan',
    #             executable='pointcloud_to_laserscan_node',
    #             name='pointcloud_to_laserscan',
    #             output='screen',
    #             remappings=[
    #                 ('cloud_in', '/oakd/stereo/points'),
    #                 ('scan', '/camera_scan'),
    #             ],
    #             parameters=[{
    #                 # Height band (m) relative to the camera optical frame.
    #                 # Adjust these to slice exactly through the door-frame band.
    #                 # Example: camera at 0.25 m above floor → frame at floor
    #                 #   min_height ≈ -0.27  (just below floor relative to cam)
    #                 #   max_height ≈ -0.22  (2-3 cm above floor relative to cam)
    #                 'min_height': -0.27,
    #                 'max_height': -0.22,
    #                 'angle_min': -1.0472,   # -60 deg — OAK-D H-FOV is ~73°
    #                 'angle_max':  1.0472,   #  60 deg
    #                 'angle_increment': 0.0087,  # ~0.5° resolution
    #                 'scan_time': 0.1,
    #                 'range_min': 0.3,
    #                 'range_max': 3.0,
    #                 'target_frame': 'base_link',
    #                 'use_inf': True,
    #             }],
    #         ),
    #     ],
    # )

    # -------------------------------------------------------------------------
    # Scan merger — merges RPLidar /scan + camera /camera_scan into a single
    # /merged_scan topic for SLAM and Nav2.  Custom node in the core package
    # (replaces ira_laser_tools which is not available for Jazzy).
    # Delayed so both scan sources are live.
    # -------------------------------------------------------------------------
    # scan_merger_node = TimerAction(
    #     period=32.0,
    #     actions=[
    #         LogInfo(msg='[system] Starting scan merger (LiDAR + camera → /merged_scan)...'),
    #         Node(
    #             package='core',
    #             executable='scan_merger',
    #             name='scan_merger',
    #             output='screen',
    #             parameters=[{
    #                 'destination_frame': 'base_link',
    #                 'scan_topics': ['/scan', '/camera_scan'],
    #                 'output_topic': '/merged_scan',
    #                 'angle_min': -3.14159,
    #                 'angle_max':  3.14159,
    #                 'angle_increment': 0.0058,
    #                 'scan_time': 0.1,
    #                 'range_min': 0.1,
    #                 'range_max': 12.0,
    #             }],
    #         ),
    #     ],
    # )

    # -------------------------------------------------------------------------
    # Spatial calculator — lifts OAK-D 3D detections to /yolo/spatial_detections
    # Mission nodes — started after camera is confirmed live
    # -------------------------------------------------------------------------
    camera_dependent_nodes = TimerAction(
        period=35.0,
        actions=[
            LogInfo(msg='[system] Starting mission nodes...'),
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
        ],
    )

    # -------------------------------------------------------------------------
    # Assemble the full launch description
    # -------------------------------------------------------------------------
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

    ld = LaunchDescription()
    ld.add_action(crash_handler)
    ld.add_action(param_file_cmd)

    ld.add_action(LogInfo(msg='[system] ===== Autonomous Trash Collection System ====='))
    ld.add_action(LogInfo(msg='[system] Step 1/4 — Starting TurtleBot4 base modules (robot, LiDAR, description, teleop)'))
    ld.add_action(GroupAction(tb4_actions))

    ld.add_action(LogInfo(msg='[system] Step 2/4 — SLAM + Nav2 will start in 8-10 s (SD Card read)'))
    ld.add_action(slam_launch)
    ld.add_action(nav2_launch)

    ld.add_action(LogInfo(msg='[system] Step 3/4 — OAK-D vision stack will start in 25 s'))
    ld.add_action(oakd_yolo_launch)
    ld.add_action(camera_tf_override)
    # ld.add_action(camera_scan_node)
    # ld.add_action(scan_merger_node)

    ld.add_action(LogInfo(msg='[system] Step 4/4 — Mission nodes & explorer start t=35-40 s'))
    ld.add_action(camera_dependent_nodes)
    ld.add_action(explore_node)

    return ld
