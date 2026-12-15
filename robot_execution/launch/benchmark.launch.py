# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Start the randomized pick-and-place benchmark."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Load benchmark ranges and scoring thresholds from YAML."""
    root = Path(get_package_share_directory('robot_execution'))
    return LaunchDescription([
        DeclareLaunchArgument('trials', default_value='30'),
        Node(
            package='robot_execution', executable='grasp_benchmark',
            parameters=[
                str(root / 'config/benchmark.yaml'),
                {'trials': ParameterValue(LaunchConfiguration('trials'), value_type=int)},
            ],
            output='screen',
        ),
    ])
