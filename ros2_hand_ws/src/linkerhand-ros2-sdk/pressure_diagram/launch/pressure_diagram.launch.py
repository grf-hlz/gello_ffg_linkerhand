#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'hand_type',
            default_value='right',
            choices=['left', 'right'],
            description='要显示的灵巧手: left | right',
        ),
        Node(
            package='pressure_diagram',
            executable='pressure_diagram',
            name='pressure_diagram_node',
            output='screen',
            parameters=[{
                'hand_type': LaunchConfiguration('hand_type'),
            }],
        ),
    ])
