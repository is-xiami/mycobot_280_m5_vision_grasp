# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Start the RGB-D/state interface after robot_arm simulation bringup."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Load interface settings from the installed YAML."""
    config = Path(get_package_share_directory('robot_learning_interfaces'))
    return LaunchDescription([
        Node(
            package='robot_learning_interfaces', executable='observation_node',
            parameters=[str(config / 'config/observation.yaml')], output='screen',
        ),
    ])
