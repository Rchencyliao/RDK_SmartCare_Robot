#!/bin/bash
set -e

LOG_DIR=/tmp/slam_logs
rm -rf $LOG_DIR; mkdir -p $LOG_DIR

log()  { echo "$(date +%H:%M:%S)  $*"; }

# ── 时间同步 ──
log "⏳ 同步时间..."
sudo systemctl stop ntp 2>/dev/null || true
sudo ntpd -gq >/dev/null 2>&1 || true
sudo systemctl start ntp >/dev/null 2>&1 || true
for i in $(seq 1 20); do [ "$(date +%Y)" -gt 2024 ] && break; sleep 1; done
log "✅ $(date '+%H:%M:%S')"

cleanup() {
    log "🛑 停止..."
    pkill -9 -f rplidar 2>/dev/null || true
    pkill -9 -f wheeltec_robot 2>/dev/null || true
    pkill -9 -f slam_toolbox 2>/dev/null || true
    pkill -9 -f astra_camera 2>/dev/null || true
    exit 0
}
trap cleanup SIGINT SIGTERM

pkill -9 -f rplidar 2>/dev/null || true
pkill -9 -f wheeltec_robot 2>/dev/null || true
pkill -9 -f slam_toolbox 2>/dev/null || true
pkill -9 -f astra_camera 2>/dev/null || true
sleep 1

rm -f /home/sunrise/map_save.posegraph /home/sunrise/map_save.data

source /opt/ros/humble/setup.bash
source /home/sunrise/project/2_ws/install/setup.bash

# ── 1. 底盘 (默认EKF，输出 odom_combined) ──
log "🔧 底盘"
ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py car_mode:=mini_4wd >$LOG_DIR/chassis.log 2>&1 &
sleep 4

# ── 2. 雷达 ──
log "📡 雷达"
ros2 launch rplidar_ros rplidar_a1_launch.py scan_mode:=Standard >$LOG_DIR/lidar.log 2>&1 &
sleep 4

# ── 3. 相机 ──
log "📷 相机"
ros2 launch astra_camera astra_pro.launch.xml \
    camera_name:=camera enable_color:=true \
    enable_depth:=false enable_point_cloud:=false enable_ir:=false \
    color_width:=640 color_height:=480 color_fps:=15 \
    publish_tf:=true tf_publish_rate:=10.0 >$LOG_DIR/camera.log 2>&1 &
sleep 4

sleep 4
# ── 4. SLAM (wait for TF tree) ──
log "🗺️  SLAM"
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file /home/sunrise/slam_config/mapper_params_online_async.yaml -p transform_timeout:=3.0 \
  -r odom:=odom_combined >$LOG_DIR/slam.log 2>&1 &

log ""
log "================================="
log "  日志: $LOG_DIR/"
log "================================="

wait
