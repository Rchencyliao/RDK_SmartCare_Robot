#!/bin/bash

echo "Sourcing ROS 2 environment..."
source /opt/ros/humble/setup.bash
source ~/rdk_rm_slam_ws/install/setup.bash

echo "Launching rdk_rm_slam differential drive navigation..."

# 1. 雷达 + 静态TF + EKF
gnome-terminal --tab --title="sensors" -- bash -c "ros2 launch rdk_rm_slam bringup_sensors.launch.py; exec bash"

# 2. Nav2 导航（带 RViz）
sleep 3
gnome-terminal --tab --title="nav2" -- bash -c "ros2 launch rdk_rm_slam navigation2.launch.py use_sim_time:=False map:=$HOME/rdk_rm_slam_ws/slam_map.yaml; exec bash"

# 3. 里程计
gnome-terminal --tab --title="odo" -- bash -c "ros2 run rdk_rm_slam odo; exec bash"

# 4. 串口通信
gnome-terminal --tab --title="serial" -- bash -c "ros2 run rdk_rm_slam serial_port; exec bash"

# 5. 速度指令转换
gnome-terminal --tab --title="cmd_vel2serial" -- bash -c "ros2 run rdk_rm_slam cmd_vel2serial.py; exec bash"

# 6. 代价地图清除
gnome-terminal --tab --title="clear_costmap" -- bash -c "ros2 run rdk_rm_slam clear_cost_map; exec bash"

echo "All processes launched."
