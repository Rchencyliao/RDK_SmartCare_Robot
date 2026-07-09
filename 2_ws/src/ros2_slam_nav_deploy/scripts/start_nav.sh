#!/bin/bash
set -e

echo "=========================================="
echo "   RDK Navigation 一键启动"
echo "=========================================="

pkill -9 -f rplidar 2>/dev/null || true
pkill -9 -f wheeltec_robot 2>/dev/null || true
pkill -9 -f slam_toolbox 2>/dev/null || true
pkill -9 -f explore_node 2>/dev/null || true
pkill -9 -f nav2 2>/dev/null || true
sleep 2

source /opt/ros/humble/setup.bash
source /home/sunrise/project/2_ws/install/setup.bash

echo "[1/3] 底盘 + EKF + TF..."
ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py car_mode:=mini_4wd &
sleep 4

echo "[2/3] RPLIDAR A1 (Standard模式)..."
ros2 launch rplidar_ros rplidar_a1_launch.py scan_mode:=Standard &
sleep 3

echo "[3/3] Nav2 导航 (AMCL + 规划 + 控制)..."
ros2 launch nav2_bringup bringup_launch.py \
  slam:=False \
  map:=/home/sunrise/map.yaml \
  params_file:=/home/sunrise/project/2_ws/src/wheeltec_robot_nav2/param/wheeltec_params/param_mini_4wd.yaml \
  autostart:=true \
  use_composition:=False &

sleep 5
echo "触发全局重定位..."
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty {} 2>/dev/null || true

echo ""
echo "=== 导航已启动 ==="
echo "在 Rviz 中用 2D Nav Goal 设置目标点"
echo ""

wait
