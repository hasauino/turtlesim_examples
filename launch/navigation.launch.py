"""Start Nav2 for the turtle. Needs laser.launch.py."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description():
    """Start the parts of Nav2 that plan a path and follow it."""
    params = ParameterFile(
        os.path.join(get_package_share_directory('turtlesim_examples'),
                     'params', 'nav2_params.yaml'),
        allow_substs=True)

    return LaunchDescription([
        Node(
            package='nav2_planner',
            executable='planner_server',
            parameters=[params],
            output='screen',
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            parameters=[params],
            remappings=[('cmd_vel', 'turtle1/cmd_vel')],
            output='screen',
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            parameters=[params],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            parameters=[{
                'autostart': True,
                'node_names': ['planner_server', 'controller_server', 'bt_navigator'],
            }],
            output='screen',
        ),
        # The turtle's position is exact, so odom does not move away from the map.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='odom_broadcaster',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            output='screen',
        ),
    ])
