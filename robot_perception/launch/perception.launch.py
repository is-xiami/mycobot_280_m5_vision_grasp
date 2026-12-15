# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Start visual cube detection against a running simulation."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Load configured filters."""
    root = Path(get_package_share_directory('robot_perception'))
    return LaunchDescription([
        Node(
            package='robot_perception', executable='object_detector',
            parameters=[str(root / 'config/detection.yaml')], output='screen',
        ),
    ])
