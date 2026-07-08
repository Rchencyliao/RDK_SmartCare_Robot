#!/bin/bash
MAPFILE=/home/sunrise/map.yaml

pkill -9 -f rplidar 2>/dev/null || true
pkill -9 -f wheeltec_robot 2>/dev/null || true
pkill -9 -f nav2 2>/dev/null || true
pkill -9 -f lifecycle 2>/dev/null || true
pkill -9 -f amcl 2>/dev/null || true
sleep 2

source /opt/ros/humble/setup.bash
source /home/sunrise/project/2_ws/install/setup.bash
source /home/sunrise/ros2_ws/install/setup.bash

# 1. 底盘
ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py car_mode:=mini_4wd &
sleep 4

# 2. 雷达 + TF + EKF
ros2 launch rdk_rm_slam bringup_car.launch.py &
sleep 3

# 3. Nav2 (AMCL + 地图)
ros2 launch rdk_rm_slam navigation2_no_rviz.launch.py use_composition:=False map:=$MAPFILE &

echo ""
echo "OK. rviz2: 2D Pose Estimate -> 2D Goal Pose"
wait
