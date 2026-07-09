#!/bin/bash
source /opt/ros/humble/setup.bash
MAP_NAME="${1:-/home/sunrise/map}"
echo "保存地图到: ${MAP_NAME}"
ros2 run nav2_map_server map_saver_cli -f "${MAP_NAME}"
echo "完成! 生成: ${MAP_NAME}.yaml + ${MAP_NAME}.pgm"
