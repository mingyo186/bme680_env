# Copyright 2025 The bme680_env Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Launch file for bme680_env package."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate a launch description for the BME680 environmental sensor node."""
    pkg_dir = get_package_share_directory('bme680_env')
    default_params = os.path.join(pkg_dir, 'config', 'bme680_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to the parameter YAML file',
        ),

        Node(
            package='bme680_env',
            executable='bme680_node.py',
            name='bme680_env_node',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
