import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ground_projection',
            executable='depth_to_scan_node',
            name='depth_to_scan_node',
            output='screen',
            parameters=[{
                'depth_topic': '/oakd/stereo/image_raw',
                'camera_info_topic': '/oakd/stereo/camera_info',
                'scan_topic': '/projected_depth_scan',
                'base_frame': 'base_link',
                'max_height': 0.40,
                'min_height': 0.05,
                'scan_time': 0.1,
                'range_min': 0.1,
                'range_max': 1.0,
                'downsample_step': 2,   # depth is now 640x640; step=2 → 320x320 effective
                'min_points_per_bin': 3,
                'crop_right_ratio': 0.33,
                'detection_topic': '/oakd/nn/spatial_detections',
                'detection_mask_padding': 15,
                'ground_margin': 0.03,
                'min_cluster_bins': 5,
                'persistent_min_cluster_bins': 15,
            }]
        )
    ])
