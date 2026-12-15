# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Start the grasp pose generator and the grasp/place executor."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """Load both stage configurations from their installed packages."""
    planning_root = Path(get_package_share_directory('robot_grasp_planning'))
    execution_root = Path(get_package_share_directory('robot_execution'))
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(planning_root / 'launch/grasp_planning.launch.py'),
        )),
        Node(
            package='robot_execution', executable='grasp_executor',
            parameters=[str(execution_root / 'config/grasp_executor.yaml')],
            output='screen',
        ),
    ])
