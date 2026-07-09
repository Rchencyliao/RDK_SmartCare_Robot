#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/rdk_rm_slam_ws/install/setup.bash

sudo systemctl stop nav.service 2>/dev/null
pkill -f ros 2>/dev/null
ros2 daemon stop
ros2 daemon start
sleep 1
echo "All ROS2 processes stopped."
