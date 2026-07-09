from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('ros2_slam_nav_deploy'),
        'config',
        'explore_lite.yaml'
    ])
    return LaunchDescription([
        Node(
            package='explore_lite',
            executable='explore',
            name='explore_node',
            parameters=[config],
            remappings=[('cmd_vel', '/cmd_vel_joy')],
            output='screen',
        )
    ])
