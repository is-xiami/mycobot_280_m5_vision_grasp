# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Start MoveIt against the running robot_arm Gazebo simulation."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch
import yaml


def generate_launch_description():
    """Create MoveIt nodes for the running Gazebo robot."""
    description = Path(get_package_share_directory('robot_arm'))
    config = (
        MoveItConfigsBuilder('mycobot_280_m5', package_name='robot_arm_moveit_config')
        .robot_description(
            file_path=str(description / 'urdf' / 'mycobot_280_m5.urdf.xacro'),
            mappings={'with_inertial': 'true'},
        )
        .robot_description_semantic(file_path='config/mycobot_280_m5.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .to_moveit_configs()
    )
    package_dir = Path(get_package_share_directory('robot_arm_moveit_config'))
    with (package_dir / 'config/plugin_lifetime.yaml').open(encoding='utf-8') as stream:
        compatibility = yaml.safe_load(stream)
    manifest = Path(get_package_share_directory('moveit_ros_move_group')) / 'package.xml'
    installed_version = ET.parse(manifest).getroot().findtext('version')
    enabled = installed_version == compatibility['tested_moveit_version']
    libraries = [
        str(Path(get_package_prefix(item['package'])) / 'lib' / item['library'])
        for item in compatibility['libraries']
    ]
    preload = ':'.join(libraries + [os.environ.get('LD_PRELOAD', '')])
    retain = LaunchConfiguration('retain_plugin_libraries')
    move_group = generate_move_group_launch(config)
    return LaunchDescription([
        DeclareLaunchArgument(
            'retain_plugin_libraries',
            default_value='true' if enabled else 'false',
            description='Keep plugin code mapped until process exit on tested MoveIt versions',
        ),
        SetParameter(name='use_sim_time', value=True),
        GroupAction([
            SetEnvironmentVariable(
                'LD_PRELOAD', preload, condition=IfCondition(retain),
            ),
            *move_group.entities,
        ]),
    ])
