from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os

def generate_launch_description():
    rplidar_launch_dir = '/home/sunrise/project/2_ws/install/rplidar_ros/share/rplidar_ros/launch'
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rplidar_launch_dir, 'rplidar_a1_launch.py')),
            launch_arguments={'scan_mode': 'Standard', 'inverted': 'false'}.items(),
        ),
    ])
