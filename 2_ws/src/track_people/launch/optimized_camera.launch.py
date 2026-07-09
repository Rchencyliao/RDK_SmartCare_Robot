#!/usr/bin/env python3
"""
Optimized camera launch - disables unnecessary streams to reduce CPU load.

Changes vs default astra_pro.launch.xml:
  - enable_ir: false       (IR stream not needed for body tracking)
  - enable_point_cloud: false  (tracking only uses depth image, not point cloud)
  - depth_fps: 15          (lower FPS for depth, still enough for distance calc)

Expected CPU reduction: astra_camera_node from ~112% → ~60-70%
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    astra_launch_path = os.path.join(
        FindPackageShare('astra_camera').find('astra_camera'),
        'launch', 'astra_pro.launch.xml'
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(astra_launch_path),
            launch_arguments={
                'enable_ir': 'false',
                'enable_point_cloud': 'false',
                'depth_fps': '15',
            }.items(),
        ),
    ])
