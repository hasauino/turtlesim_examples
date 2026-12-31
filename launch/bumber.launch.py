"""Draw a map in turtlesim and give the turtle a bumber."""

import os
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Start draw.launch.py, which also has the launch arguments, and the bumber."""
    share_dir = get_package_share_directory('turtlesim_examples')

    return LaunchDescription([
        IncludeLaunchDescription(os.path.join(share_dir, 'launch', 'draw.launch.py')),
        # Only macOS needs this and the prefix below, to find the library of the Bumber message.
        # It removes DYLD_LIBRARY_PATH from everything that starts through /usr/bin/env or a shell.
        AppendEnvironmentVariable(
            'DYLD_LIBRARY_PATH', os.path.join(get_package_prefix('turtlesim_examples'), 'lib')),
        Node(
            package='turtlesim_examples',
            executable='fake_bumber.py',
            prefix=sys.executable,
            parameters=[{'turtle_name': 'turtle1', 'radius': 1.0}],
            output='screen',
        ),
    ])
