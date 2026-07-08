import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    ydlidar_pkg_share = FindPackageShare(package='ydlidar_ros2_driver').find('ydlidar_ros2_driver')
    lidar_launch_file_path = os.path.join(ydlidar_pkg_share, 'launch', 'x3_ydlidar_launch.py')

    rdk_pkg_share = FindPackageShare(package='rdk_rm_slam').find('rdk_rm_slam')
    tf_static_launch_file_path = os.path.join(rdk_pkg_share, 'launch', 'tf_static.launch.py')
    ekf_launch_file_path = os.path.join(rdk_pkg_share, 'launch', 'ekf.launch.py')

    lidar_launch = IncludeLaunchDescription(PythonLaunchDescriptionSource(lidar_launch_file_path))
    tf_static = IncludeLaunchDescription(PythonLaunchDescriptionSource(tf_static_launch_file_path))
    ekf_launch = IncludeLaunchDescription(PythonLaunchDescriptionSource(ekf_launch_file_path))

    return LaunchDescription([
        lidar_launch,
        tf_static,
        ekf_launch,
    ])
