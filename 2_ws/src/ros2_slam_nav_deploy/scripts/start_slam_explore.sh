#!/bin/bash
echo "=== RDK 省资源启动 ==="

source /opt/ros/humble/setup.bash
for d in /home/sunrise/project/2_ws/install/*/; do
  [ -f "${d}share/$(basename $d)/local_setup.bash" ] && . "${d}share/$(basename $d)/local_setup.bash" 2>/dev/null || true
done

D=/home/sunrise/project/2_ws/src/ros2_slam_nav_deploy
N=/home/sunrise/project/2_ws/src/wheeltec_robot_nav2/param/wheeltec_params/param_mini_4wd_lite.yaml

# 1. 底盘 EKF 5Hz
echo "[1] 底盘..."
ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py car_mode:=mini_4wd &
sleep 6

# 2. TF桥接
echo "[2] TF..."
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 odom_combined odom &
sleep 2

# 3. 雷达
echo "[3] 雷达..."
ros2 launch rplidar_ros rplidar_a1_launch.py scan_mode:=Standard &
sleep 4

# 4. SLAM
echo "[4] SLAM..."
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file $D/config/mapper_params_online_async.yaml \
  -r odom:=odom_combined &
sleep 6

# 5. Nav2
echo "[5] Nav2..."
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=False params_file:=$N autostart:=true &
sleep 20

# 6. explore
echo "[6] Explore..."
ros2 run explore_lite explore --ros-args \
  --params-file $D/config/explore_lite.yaml \
  -r cmd_vel:=/cmd_vel_joy &
sleep 3

echo "=== ALL UP ==="
free -m | head -2
wait
