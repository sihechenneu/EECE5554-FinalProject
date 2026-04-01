#!/usr/bin/env python3
"""
Pi-side launch: hardware-bound nodes only.

Launches TurtleBot4 base (Create3 + rplidar + URDF), OAK-D camera with
on-device YOLO.  Camera extrinsics are baked into the URDF via a local
xacro (urdf/turtlebot4.urdf.xacro) that reads config/camera_extrinsics.yaml,
eliminating the former camera_tf_override static-TF race condition.

Pair with laptop.launch.py on the laptop for SLAM, Nav2, exploration,
and mission orchestration.
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    ExecuteProcess,
    EmitEvent,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node as LaunchNode, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

from nav2_common.launch import RewrittenYaml


def _load_camera_extrinsics():
    """Load calibrated camera bracket pose from config/camera_extrinsics.yaml.

    Returns a dict with keys cam_x … cam_yaw (strings), or empty dict if
    no calibration file exists (xacro defaults to stock factory values).
    """
    project_root = os.environ.get(
        'EECE5554_PROJECT_ROOT',
        os.path.expanduser('~/EECE5554-FinalProject'),
    )
    yaml_path = os.path.join(project_root, 'config', 'camera_extrinsics.yaml')
    if not os.path.isfile(yaml_path):
        return {}
    try:
        import yaml
        with open(yaml_path, 'r') as f:
            data = yaml.safe_load(f) or {}
        print(f'[pi] Loaded camera extrinsics from {yaml_path}')
        return {k: str(v) for k, v in data.items()}
    except Exception as e:
        print(f'[pi] Warning: could not read {yaml_path}: {e}')
        return {}


def generate_launch_description():
    lc = LaunchContext()

    diagnostics_enable = EnvironmentVariable('TURTLEBOT4_DIAGNOSTICS', default_value='0')
    namespace = EnvironmentVariable('ROBOT_NAMESPACE', default_value='')

    # Package directories
    pkg_tb4_bringup = get_package_share_directory('turtlebot4_bringup')
    pkg_tb4_diagnostics = get_package_share_directory('turtlebot4_diagnostics')
    pkg_oakd_bringup = get_package_share_directory('oakd_bringup')
    pkg_ground_projection = get_package_share_directory('ground_projection')
    pkg_xsarm_control = get_package_share_directory('interbotix_xsarm_control')

    _this_dir = os.path.dirname(os.path.realpath(__file__))
    _cfg = os.path.join(_this_dir, '..', 'config')

    _custom_robot_yaml = os.path.join(_cfg, 'robot.yaml')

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

    # ── Crash handler ─────────────────────────────────────────────────────
    CRASH_IGNORE_SUBSTRINGS = ['create3_republisher', 'wait_for', 'tf2_echo']

    def shutdown_on_crash(event, context):
        if event.returncode != 0 and event.returncode is not None:
            proc_name = getattr(event, 'action', None)
            cmd_str = str(getattr(proc_name, 'cmd', '')) if proc_name else ''
            for ignore in CRASH_IGNORE_SUBSTRINGS:
                if ignore in cmd_str:
                    return [
                        LogInfo(msg=f'[pi] Process (PID {event.pid}) exited with code {event.returncode} — ignored (recoverable).')
                    ]
            return [
                LogInfo(msg=f'[pi] FATAL: Process (PID {event.pid}) died with code {event.returncode}. Shutting down.'),
                EmitEvent(event=Shutdown(reason=f'Process crashed with code {event.returncode}'))
            ]
        return []

    crash_handler = RegisterEventHandler(
        OnProcessExit(on_exit=shutdown_on_crash)
    )

    # ── TurtleBot4 base ──────────────────────────────────────────────────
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

    # ── Robot description with calibrated camera extrinsics ─────────────
    # Uses local xacro that accepts cam_x…cam_yaw args so the calibrated
    # camera bracket pose is baked into the URDF (no separate TF override).
    _xacro_file = os.path.join(_cfg, 'turtlebot4.urdf.xacro')
    _cal = _load_camera_extrinsics()

    _xacro_args = ' '.join(
        f'{k}:={_cal[k]}' for k in ('cam_x', 'cam_y', 'cam_z', 'cam_roll', 'cam_pitch', 'cam_yaw')
        if k in _cal
    )
    _xacro_cmd = [
        'xacro ', _xacro_file,
        ' gazebo:=ignition',
        ' namespace:=', namespace,
        ' ' + _xacro_args if _xacro_args else '',
    ]

    robot_state_publisher = LaunchNode(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'robot_description': ParameterValue(Command(_xacro_cmd), value_type=str)},
        ],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    joint_state_publisher = LaunchNode(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': False}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    # ── PincherX 100 arm driver ────────────────────────────────────────
    arm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_xsarm_control, 'launch', 'xsarm_control.launch.py'])
        ),
        launch_arguments=[
            ('robot_model', 'px100'),
            ('use_rviz', 'false'),
            ('use_world_frame', 'false'),
            ('robot_port', '/dev/ttyDXL'),
        ],
    )

    tb4_actions = [
        PushRosNamespace(namespace),
        robot_launch,
        rplidar_launch,
        robot_state_publisher,
        joint_state_publisher,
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

    # ── Wait for /odom, then start OAK-D ─────────────────────────────────
    wait_for_odom = ExecuteProcess(
        cmd=['/bin/bash', '-c',
             'echo "[pi] Waiting for /odom and /scan..."; '
             'while ! ros2 topic type /odom > /dev/null 2>&1; do sleep 1; done; '
             'echo "[pi] /odom detected, waiting for /scan..."; '
             'while ! ros2 topic type /scan > /dev/null 2>&1; do sleep 1; done; '
             'echo "[pi] /odom and /scan detected!"'],
        output='screen'
    )

    camera_actions = [
        LogInfo(msg='[pi] Starting OAK-D with YOLO configuration...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_oakd_bringup, 'launch', 'camera.launch.py'])
            ),
        ),
        LogInfo(msg='[pi] Starting ground_projection (depth → LaserScan)...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_ground_projection, 'launch', 'ground_projection.launch.py'])
            ),
        ),
        LogInfo(msg='[pi] Starting PincherX 100 arm driver...'),
        arm_launch,
    ]


    # ── Assemble ──────────────────────────────────────────────────────────
    ld = LaunchDescription()
    ld.add_action(crash_handler)
    ld.add_action(param_file_cmd)
    ld.add_action(LogInfo(msg='[pi] ===== Pi Launch: Sensors & Hardware ====='))

    ld.add_action(GroupAction(tb4_actions))
    ld.add_action(wait_for_odom)

    ld.add_action(RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_odom,
            on_exit=camera_actions
        )
    ))

    return ld
