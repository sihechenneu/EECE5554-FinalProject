#!/usr/bin/env python3
import os
import json
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _launch_setup(context):
    config_dir = os.path.join(get_package_share_directory('oakd_bringup'), 'config')
    pkg_turtlebot4_bringup = get_package_share_directory('turtlebot4_bringup')

    # --- Rewrite JSON with absolute blob path ---
    params_file = LaunchConfiguration('params_file').perform(context)
    if not os.path.isabs(params_file):
        params_file = os.path.join(config_dir, params_file)
    yaml_path = params_file
    with open(yaml_path, 'r') as f:
        config = yaml.safe_load(f)
    ros_params = config['/oakd']['ros__parameters']
    nn_cfg = ros_params.get('nn')
    if nn_cfg is not None and 'i_nn_config_path' in nn_cfg:
        nn_json_name = nn_cfg['i_nn_config_path']
        json_path = os.path.join(config_dir, nn_json_name)
        with open(json_path, 'r') as f:
            nn_json = json.load(f)
        nn_json['model']['model_name'] = os.path.join(config_dir, nn_json['model']['model_name'])
        tmp_json = tempfile.NamedTemporaryFile(mode='w', suffix='.json', delete=False)
        json.dump(nn_json, tmp_json, indent=4)
        tmp_json.close()

        # --- Rewrite YAML with absolute JSON path ---
        ros_params['nn']['i_nn_config_path'] = tmp_json.name
    tmp_yaml = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    yaml.dump(config, tmp_yaml)
    tmp_yaml.close()

    oakd_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_turtlebot4_bringup, 'launch', 'oakd.launch.py')
        ),
        launch_arguments={
            'params_file': tmp_yaml.name,
            'camera': 'oakd_pro',
            'pointcloud.enable': 'false',
        }.items(),
    )
    return [oakd_launch]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value='oakd_yolo.yaml',
            description='OAK-D params YAML (filename in config/ or absolute path).',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
