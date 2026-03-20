#!/usr/bin/env python3
"""MoveIt 2 launch for Interbotix X-Series Arms (ROS 2 Jazzy).

Starts move_group, robot_state_publisher, and optionally RViz2 with MoveIt plugin.
Supports three modes: fake (no hardware), actual (real robot via ros2_control),
and gazebo (simulation).
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(package_name, file_path):
    abs_path = os.path.join(get_package_share_directory(package_name), file_path)
    with open(abs_path) as f:
        return yaml.safe_load(f)


def launch_setup(context, *args, **kwargs):
    robot_model = context.perform_substitution(LaunchConfiguration('robot_model'))
    robot_name = context.launch_configurations.get('robot_name', robot_model)
    base_link_frame = context.perform_substitution(LaunchConfiguration('base_link_frame'))
    show_ar_tag = context.perform_substitution(LaunchConfiguration('show_ar_tag'))
    use_world_frame = context.perform_substitution(LaunchConfiguration('use_world_frame'))
    external_urdf_loc = context.perform_substitution(LaunchConfiguration('external_urdf_loc'))
    external_srdf_loc = context.perform_substitution(LaunchConfiguration('external_srdf_loc'))
    use_moveit_rviz = context.perform_substitution(LaunchConfiguration('use_moveit_rviz'))
    use_fake = context.perform_substitution(LaunchConfiguration('use_fake'))
    use_actual = context.perform_substitution(LaunchConfiguration('use_actual'))
    use_gazebo = context.perform_substitution(LaunchConfiguration('use_gazebo'))
    dof = context.perform_substitution(LaunchConfiguration('dof'))

    moveit_share = get_package_share_directory('interbotix_xsarm_moveit')
    descriptions_share = get_package_share_directory('interbotix_xsarm_descriptions')

    # ── Robot Description (URDF) ──────────────────────────────────────────
    urdf_file = os.path.join(descriptions_share, 'urdf', f'{robot_model}.urdf.xacro')
    robot_description_content = Command([
        'xacro ', urdf_file,
        ' robot_name:=', robot_name,
        ' base_link_frame:=', base_link_frame,
        ' show_ar_tag:=', show_ar_tag,
        ' use_world_frame:=', use_world_frame,
        ' external_urdf_loc:=', external_urdf_loc,
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str),
    }

    # ── Semantic Description (SRDF) ───────────────────────────────────────
    srdf_file = os.path.join(moveit_share, 'config', 'srdf', f'{robot_model}.srdf.xacro')
    srdf_content = Command([
        'xacro ', srdf_file,
        ' robot_name:=', robot_name,
        ' base_link_frame:=', base_link_frame,
        ' show_ar_tag:=', show_ar_tag,
        ' external_srdf_loc:=', external_srdf_loc,
    ])
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(srdf_content, value_type=str),
    }

    # ── Kinematics ────────────────────────────────────────────────────────
    kinematics_yaml = load_yaml('interbotix_xsarm_moveit', 'config/kinematics.yaml')
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # ── Joint limits ──────────────────────────────────────────────────────
    joint_limits_yaml = load_yaml(
        'interbotix_xsarm_moveit', f'config/joint_limits/{dof}dof_joint_limits.yaml',
    )
    robot_description_planning = {'robot_description_planning': joint_limits_yaml}

    # ── OMPL planning pipeline ────────────────────────────────────────────
    ompl_planning_yaml = load_yaml('interbotix_xsarm_moveit', 'config/ompl_planning.yaml')
    ompl_planner_configs = {'ompl': ompl_planning_yaml}

    # Pipeline-level settings (plugin name, adapters) are loaded from a
    # static YAML file rather than a Python dict.  launch_ros serialises
    # Python lists as !!python/tuple which the C++ rcl_yaml_param_parser
    # cannot read, so we sidestep the issue entirely.
    ompl_pipeline_yaml_path = os.path.join(
        moveit_share, 'config', 'ompl_pipeline.yaml',
    )

    planning_pipelines = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
    }

    # ── Trajectory execution ──────────────────────────────────────────────
    # In fake mode there is no controller_manager service; setting
    # moveit_manage_controllers=True causes MoveIt to try to switch
    # controllers at execution time, which times-out and leaves the
    # trajectory execution manager stuck in "executing" state, producing
    # CONTROL_FAILED (-4) on every subsequent goal.
    #
    # execution_duration_monitoring: disabled in fake mode because the
    # timeout is computed as (trajectory_duration * scaling + margin) and
    # the scaling/margin params may not be picked up reliably; the fake
    # controller calls succeed() when it finishes so no monitoring needed.
    trajectory_execution = {
        'moveit_manage_controllers': use_fake != 'true',
        'trajectory_execution.allowed_execution_duration_scaling': 10.0,
        'trajectory_execution.allowed_goal_duration_margin': 5.0,
        'trajectory_execution.allowed_start_tolerance': 0.05,
        'trajectory_execution.execution_duration_monitoring': use_fake != 'true',
        'trajectory_execution.wait_for_trajectory_completion': True,
    }

    # ── Controller manager ────────────────────────────────────────────────
    if use_fake == 'true':
        fake_controllers_yaml = load_yaml(
            'interbotix_xsarm_moveit', f'config/fake_controllers/{dof}dof_controllers.yaml',
        )
        moveit_controllers = {
            'moveit_controller_manager':
                'moveit_simple_controller_manager/MoveItSimpleControllerManager',
            'moveit_simple_controller_manager': fake_controllers_yaml,
        }
    else:
        controllers_yaml = load_yaml(
            'interbotix_xsarm_moveit', f'config/controllers/{dof}dof_controllers.yaml',
        )
        moveit_controllers = {
            'moveit_controller_manager':
                'moveit_simple_controller_manager/MoveItSimpleControllerManager',
            'moveit_simple_controller_manager': controllers_yaml,
        }

    # ── Planning scene monitor ────────────────────────────────────────────
    planning_scene_monitor = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        # robot_state_publisher is the authoritative TF publisher; disabling
        # this prevents move_group from emitting conflicting TF frames that
        # fight the 50 Hz robot_state_publisher updates and collapse the RViz
        # RobotModel animation.
        'publish_transforms_updates': False,
    }

    # ── Sensors ───────────────────────────────────────────────────────────
    sensors_yaml = load_yaml('interbotix_xsarm_moveit', 'config/sensors_3d.yaml') or {}

    # Filter out empty-list values from sensors config (empty lists become
    # empty tuples during parameter evaluation, which ROS 2 rejects).
    sensors_params = {k: v for k, v in sensors_yaml.items() if v}

    # ── Assemble entities to launch ───────────────────────────────────────
    entities = []

    # Include description / control / gazebo launch depending on mode
    if use_gazebo == 'true':
        gazebo_share = get_package_share_directory('interbotix_xsarm_gazebo')
        entities.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_share, 'launch', 'xsarm_gazebo.launch.py'),
                ),
                launch_arguments={
                    'robot_model': robot_model,
                    'robot_name': robot_name,
                    'base_link_frame': base_link_frame,
                    'show_ar_tag': show_ar_tag,
                    'use_world_frame': use_world_frame,
                    'external_urdf_loc': external_urdf_loc,
                    'use_rviz': 'false',
                    'use_trajectory_controllers': 'true',
                }.items(),
            ),
        )
    elif use_actual == 'true':
        ros_control_share = get_package_share_directory('interbotix_xsarm_ros_control')
        entities.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ros_control_share, 'launch', 'xsarm_ros_control.launch.py'),
                ),
                launch_arguments={
                    'robot_model': robot_model,
                    'robot_name': robot_name,
                    'base_link_frame': base_link_frame,
                    'show_ar_tag': show_ar_tag,
                    'use_world_frame': use_world_frame,
                    'external_urdf_loc': external_urdf_loc,
                    'use_rviz': 'false',
                    'dof': dof,
                }.items(),
            ),
        )
    else:
        # Fake mode — robot_state_publisher + (joint_state_publisher OR fake controller)
        entities.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                namespace=robot_name,
                output='screen',
                parameters=[robot_description],
            ),
        )
        use_fake_controller = context.perform_substitution(
            LaunchConfiguration('use_fake_controller', default='false'),
        )
        if use_fake_controller != 'true':
            entities.append(
                Node(
                    package='joint_state_publisher',
                    executable='joint_state_publisher',
                    name='joint_state_publisher',
                    namespace=robot_name,
                    parameters=[{'rate': 100}],
                ),
            )

    # ── move_group node ───────────────────────────────────────────────────
    move_group_params = [
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning,
        ompl_planner_configs,
        ompl_pipeline_yaml_path,
        planning_pipelines,
        trajectory_execution,
        moveit_controllers,
        planning_scene_monitor,
        sensors_params,
        {
            'allow_trajectory_execution': True,
            'use_sim_time': use_gazebo == 'true',
        },
    ]
    entities.append(
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            name='move_group',
            namespace=robot_name,
            output='screen',
            parameters=move_group_params,
        ),
    )

    # ── RViz2 with MoveIt plugin ──────────────────────────────────────────
    if use_moveit_rviz == 'true':
        rviz_config = os.path.join(moveit_share, 'launch', 'moveit.rviz')
        entities.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                namespace=robot_name,
                output='screen',
                arguments=['-d', rviz_config],
                parameters=[
                    robot_description,
                    robot_description_semantic,
                    robot_description_kinematics,
                    robot_description_planning,
                    planning_pipelines,
                    ompl_planner_configs,
                    ompl_pipeline_yaml_path,
                ],
            ),
        )

    return entities


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_model', default_value='',
            description='Model name of the arm (e.g. px100, wx200)',
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value=LaunchConfiguration('robot_model'),
            description='Unique robot name; defaults to robot_model',
        ),
        DeclareLaunchArgument('base_link_frame', default_value='base_link'),
        DeclareLaunchArgument('show_ar_tag', default_value='false'),
        DeclareLaunchArgument('use_world_frame', default_value='true'),
        DeclareLaunchArgument('external_urdf_loc', default_value=''),
        DeclareLaunchArgument('external_srdf_loc', default_value=''),
        DeclareLaunchArgument('use_moveit_rviz', default_value='true'),
        DeclareLaunchArgument(
            'use_gazebo', default_value='false',
            description='Launch in Gazebo simulation mode',
        ),
        DeclareLaunchArgument(
            'use_actual', default_value='false',
            description='Launch with real robot hardware via ros2_control',
        ),
        DeclareLaunchArgument(
            'use_fake', default_value='false',
            description='Launch with fake (demo) controllers — no hardware needed',
        ),
        DeclareLaunchArgument(
            'use_fake_controller', default_value='false',
            description='Use fake_trajectory_controller (from px100_planner) for trajectory execution',
        ),
        DeclareLaunchArgument(
            'dof', default_value='5',
            description='Degrees of freedom of the arm (4, 5, or 6)',
        ),
        OpaqueFunction(function=launch_setup),
    ])
