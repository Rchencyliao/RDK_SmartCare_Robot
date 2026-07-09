#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='track_people',
            executable='track_people_node',
            name='track_people_node',
            output='screen'
        )
    ])
