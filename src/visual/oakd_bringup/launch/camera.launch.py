#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _build_yolo_params(pkg_oakd_bringup):
    """Rewrite oakd_yolo.yaml with absolute blob/json paths and return the temp YAML path."""
    import tempfile
    import json
    import yaml

    oakd_yaml_path = os.path.join(pkg_oakd_bringup, 'config', 'oakd_yolo.yaml')
    yolo_json_path = os.path.join(pkg_oakd_bringup, 'config', 'yolov8.json')
    yolo_blob_path = os.path.join(pkg_oakd_bringup, 'config', 'yolov8n.blob')

    with open(oakd_yaml_path, 'r') as f:
        config_data = yaml.safe_load(f)

    config_data['/oakd']['ros__parameters']['nn']['i_nn_config_path'] = yolo_json_path

    # Rewrite JSON so blob path is absolute
    with open(yolo_json_path, 'r') as f:
        json_data = yaml.safe_load(f)
    json_data['model']['model_name'] = yolo_blob_path
    tmp_json = tempfile.NamedTemporaryFile(mode='w', suffix='.json', delete=False)
    json.dump(json_data, tmp_json, indent=4)
    tmp_json.close()

    # Point YAML at the rewritten JSON
    config_data['/oakd']['ros__parameters']['nn']['i_nn_config_path'] = tmp_json.name
    tmp_yaml = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    yaml.dump(config_data, tmp_yaml)
    tmp_yaml.close()

    print(f"Dynamically built OAK-D configurations for node launch!")
    print(f"  -> YAML: {tmp_yaml.name}")
    print(f"  -> JSON: {tmp_json.name}")
    print(f"  -> BLOB: {yolo_blob_path}")
    return tmp_yaml.name


def _launch_setup(context):
    pkg_oakd_bringup = get_package_share_directory('oakd_bringup')
    pkg_turtlebot4_bringup = get_package_share_directory('turtlebot4_bringup')

    # If the caller supplied a params_file, use it directly (e.g. calibration).
    # Otherwise, build the YOLO params with absolute path injection.
    params_file = LaunchConfiguration('params_file').perform(context)
    if params_file:
        resolved_params = params_file
        print(f"Using caller-supplied params_file: {resolved_params}")
    else:
        resolved_params = _build_yolo_params(pkg_oakd_bringup)

    oakd_launch_path = os.path.join(pkg_turtlebot4_bringup, 'launch', 'oakd.launch.py')

    oakd_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(oakd_launch_path),
        launch_arguments={
            'params_file': resolved_params,
            'camera': 'oakd_pro',
            'pointcloud.enable': 'false',
        }.items(),
    )
    return [oakd_launch]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value='',
            description='Optional override YAML for OAK-D parameters '
                        '(e.g. calibration config). Leave empty for default YOLO config.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
