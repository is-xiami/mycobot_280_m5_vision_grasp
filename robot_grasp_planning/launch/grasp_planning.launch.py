# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Start the geometric grasp pose generator."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Load pose geometry from the installed configuration."""
    root = Path(get_package_share_directory('robot_grasp_planning'))
    return LaunchDescription([
        Node(
            package='robot_grasp_planning', executable='grasp_pose_generator',
            parameters=[str(root / 'config/grasp_config.yaml')], output='screen',
        ),
    ])
