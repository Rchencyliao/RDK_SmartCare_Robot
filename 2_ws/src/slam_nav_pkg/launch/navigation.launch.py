import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    map_file = LaunchConfiguration(
        'map',
        default=os.path.join(
            get_package_share_directory('slam_nav_pkg'),
            'maps',
            'lab_map.yaml'
        )
    )

    nav2_params_file = os.path.join(
        get_package_share_directory('slam_nav_pkg'),
        'config',
        'nav2_params.yaml'
    )

    slam_localization_params_file = os.path.join(
        get_package_share_directory('slam_nav_pkg'),
        'config',
        'mapper_params_localization.yaml'
    )

    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_file
    }

    configured_params = RewrittenYaml(
        source_file=nav2_params_file,
        root_key='',
        param_rewrites=param_substitutions,
        convert_types=True
    )

    slam_localization_node = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_localization_params_file, {'use_sim_time': use_sim_time}]
    )

    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'navigation_launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'autostart': 'true'
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'map',
            default_value=map_file,
            description='Full path to map yaml file to load'
        ),
        slam_localization_node,
        nav2_bringup_launch,
    ])
