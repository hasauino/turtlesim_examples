"""Start turtlesim and draw a map in it."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    """Start turtlesim, the map server, and the nodes that draw the map and publish the pose."""
    maps_dir = os.path.join(get_package_share_directory('turtlesim_examples'), 'maps')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='map3', choices=sorted(os.listdir(maps_dir)),
            description='Map to draw'),
        DeclareLaunchArgument(
            'task', default_value='treasure', choices=['none', 'cleaning', 'treasure'],
            description='What turtle1 does: nothing, erase where it drives, or find a treasure'),
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            output='screen',
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            parameters=[{'yaml_filename': PathJoinSubstitution(
                [maps_dir, LaunchConfiguration('map'), 'map.yaml'])}],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            parameters=[{'autostart': True, 'node_names': ['map_server']}],
            output='screen',
        ),
        Node(
            package='turtlesim_examples',
            executable='draw_map.py',
            parameters=[{'step': 0.5, 'task': LaunchConfiguration('task')}],
            output='screen',
        ),
        Node(
            package='turtlesim_examples',
            executable='tf_broadcaster.py',
            parameters=[{'turtle_name': 'turtle1', 'world_frame': 'map'}],
            output='screen',
        ),
    ])
