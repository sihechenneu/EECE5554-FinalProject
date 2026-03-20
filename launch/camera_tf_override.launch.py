#!/usr/bin/env python3
"""Publish a corrected static TF for the OAK-D camera bracket.

The stock TurtleBot4 URDF places the camera at the factory location.
If you have physically relocated the camera, update the XYZ and RPY
values below to match your measurements, then include this launch file
**after** robot_description so it overrides the stock transform.

How to measure
--------------
  x  = forward distance (metres) from shell_link origin to camera bracket
  y  = leftward distance (metres); 0 if camera is centred
  z  = upward distance (metres) from shell_link origin to camera bracket
  roll  = rotation about X axis (radians); usually 0
  pitch = downward tilt (radians); negative means camera looks down
  yaw   = rotation about Z axis (radians); usually 0

Stock values (for reference):
  x = -0.118   y = 0.0   z = 0.05257   roll = 0   pitch = 0   yaw = 0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── Declare launch arguments so you can override from CLI ───────────
    x   = DeclareLaunchArgument('cam_x',     default_value='0.14',  description='Forward offset (m)')
    y   = DeclareLaunchArgument('cam_y',     default_value='0.15',     description='Left offset (m)')
    z   = DeclareLaunchArgument('cam_z',     default_value='0.178', description='Up offset (m)')
    roll  = DeclareLaunchArgument('cam_roll',  default_value='0.0',   description='Roll (rad)')
    pitch = DeclareLaunchArgument('cam_pitch', default_value='0.0',   description='Pitch (rad, neg=down)')
    yaw   = DeclareLaunchArgument('cam_yaw',   default_value='0.0',   description='Yaw (rad)')

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_tf_override',
        output='screen',
        arguments=[
            '--x',     LaunchConfiguration('cam_x'),
            '--y',     LaunchConfiguration('cam_y'),
            '--z',     LaunchConfiguration('cam_z'),
            '--roll',  LaunchConfiguration('cam_roll'),
            '--pitch', LaunchConfiguration('cam_pitch'),
            '--yaw',   LaunchConfiguration('cam_yaw'),
            '--frame-id',       'shell_link',
            '--child-frame-id', 'oakd_camera_bracket',
        ],
    )

    return LaunchDescription([x, y, z, roll, pitch, yaw, static_tf])
