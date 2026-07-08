import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    gmapping_params = os.path.join(
        get_package_share_directory('rdk_rm_slam'), 'config', 'slam_gmapping.yaml')

    return LaunchDescription([
        Node(
            package='slam_gmapping',
            executable='slam_gmapping',
            name='slam_gmapping',
            output='screen',
            parameters=[gmapping_params],
        ),
    ])
