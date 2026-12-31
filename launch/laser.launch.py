"""Draw a map in turtlesim and give the turtle a laser scanner."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start draw.launch.py, which also has launch arguments, the laser scanner and RViz."""
    share_dir = get_package_share_directory('turtlesim_examples')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz'),
        IncludeLaunchDescription(os.path.join(share_dir, 'launch', 'draw.launch.py')),
        Node(
            package='turtlesim_examples',
            executable='fake_laser.py',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(share_dir, 'rviz', 'nav.rviz')],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen',
        ),
    ])
