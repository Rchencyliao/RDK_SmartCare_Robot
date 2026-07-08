# RDK Smart Care Robot

> **A ROS2 Humble-based intelligent care robot with YOLO11 pose estimation, SLAM, and autonomous navigation, powered by Horizon RDK.**

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![Hardware](https://img.shields.io/badge/Hardware-Wheeltec%20RDK-orange)](https://www.wheeltec.net/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green)](LICENSE)

---

## Table of Contents

- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Workspace Structure](#workspace-structure)
- [Features](#features)
  - [1. Chassis Control — `turn_on_wheeltec_robot`](#1-chassis-control--turn_on_wheeltec_robot)
  - [2. Odometry & Serial Driver — `RDK_rm_slam`](#2-odometry--serial-driver--rdk_rm_slam)
  - [3. Sensor Fusion — EKF](#3-sensor-fusion--ekf)
  - [4. SLAM Mapping](#4-slam-mapping)
  - [5. Autonomous Navigation — Nav2](#5-autonomous-navigation--nav2)
  - [6. Visual Human Tracking — `track_people`](#6-visual-human-tracking--track_people)
  - [7. Waypoint Cycle Navigation — `nav2_waypoint_cycle`](#7-waypoint-cycle-navigation--nav2_waypoint_cycle)
  - [8. Web Control Panel — `web_video_server`](#8-web-control-panel--web_video_server)
  - [9. Launch Scripts](#9-launch-scripts)
- [Hardware Requirements](#hardware-requirements)
- [Software Dependencies](#software-dependencies)
- [Quick Start](#quick-start)
- [Full Topic List](#full-topic-list)
- [Development Guide](#development-guide)
- [FAQ](#faq)
- [License](#license)

---

## Overview

This project builds an intelligent care robot based on the **Horizon RDK (Robot Development Kit)** and **Wheeltec** chassis. It integrates SLAM mapping, autonomous navigation, YOLO11 visual human tracking with fall detection, and a web-based remote control panel.

**Core Capabilities:**
- **🧭 SLAM Mapping** — Laser-based SLAM with loop closure detection via SLAM Toolbox
- **🚗 Autonomous Navigation** — Nav2 stack (AMCL + DWB + Smac Planner)
- **👁️ Visual Tracking** — YOLO11n-pose human pose estimation + SORT multi-target tracking
- **🆘 Fall Detection** — 4-rule parallel detection with buzzer alert + web push
- **🌐 Web Control** — Live video streaming, remote joystick control, fall image gallery

---

## System Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│                     🚗 RDK Smart Care Robot                       │
├──────────────────────────────────────────────────────────────────┤
│                                                                  │
│  Launch Scripts     rdk_slam.sh (Mapping)   car_nav.sh (Nav)     │
│                                                                  │
│ ┌──── ROS2 Application Layer ───────────────────────────────────┐│
│ │  SLAM Toolbox       Nav2(AMCL/DWB/Smac)    track_people     ││
│ │  (Mapping+Loop)     (Localization+Planning)  (YOLO+FallDet)  ││
│ │  waypoint_cycle     web_video_server                          ││
│ │  (Waypoint Nav)     (Web Dashboard :8080)                    ││
│ └──────────┬────────────────────────────────────────────────────┘│
│            │ EKF Fusion (robot_localization)                     │
│ ┌──────────▼────────────────────────────────────────────────────┐│
│ │          RDK_rm_slam — Odometry + Serial Driver                ││
│ │   odo → serial_port → cmd_vel2serial → clear_cost_map         ││
│ └──────────┬────────────────────────────────────────────────────┘│
│            │                                                     │
│ ┌──────────▼────────────────────────────────────────────────────┐│
│ │   turn_on_wheeltec_robot — Chassis Driver                     ││
│ │   ├─ Serial ↔ STM32                                           ││
│ │   ├─ IMU + Quaternion Attitude Estimation (Mahony)            ││
│ │   ├─ Odometry Calculation + Velocity Control                  ││
│ │   ├─ Battery Voltage Monitor (/PowerVoltage)                  ││
│ │   ├─ RGB LED Strip (set_rgb_color)                            ││
│ │   ├─ Buzzer Control (buzzer_control, for fall alerts)         ││
│ │   └─ Chassis Security Level (chassis_security)                ││
│ └───────────────────────────────────────────────────────────────┘│
│                                                                  │
│  Sensors: [RPLIDAR A1] [Astra Pro Camera] [MPU6050/9250 IMU]    │
│  Platform: Horizon RDK + STM32 Chassis Controller                │
│                                                                  │
└──────────────────────────────────────────────────────────────────┘
```

---

## Workspace Structure

```
RDK_git_ws/
│
├── car_nav.sh                        # Navigation launch script
├── rdk_slam.sh                       # SLAM mapping launch script
├── .gitignore
├── README.md                         # This file (English)
├── README_cn.md                      # Chinese version
│
├── 2_ws/                             # Workspace 1: Chassis + Sensors + Vision
│   ├── src/
│   │   ├── turn_on_wheeltec_robot/  # ★ Chassis Control (C++)
│   │   ├── track_people/            # ★ YOLO Visual Tracking (Python)
│   │   ├── web_video_server-ros2/   # ★ Web Control Panel (C++/HTML)
│   │   ├── wheeltec_lidar_ros2/     # LiDAR driver (30+ models)
│   │   ├── wheeltec_robot_msg/      # Custom messages (Data.msg)
│   │   ├── wheeltec_robot_nav2/     # Nav2 params + map files
│   │   ├── wheeltec_robot_slam/     # slam_gmapping library
│   │   ├── wheeltec_robot_urdf/     # 30+ car model URDFs
│   │   ├── wheeltec_rviz2/          # RViz2 launcher + configs
│   │   ├── slam_nav_pkg/            # SLAM/Nav integrated launcher
│   │   ├── nav2_waypoint_cycle/     # Waypoint cycle navigation (Python)
│   │   ├── ros2_astra_camera-master/ # Astra camera driver
│   │   └── depend/                  # Third-party dependencies
│   │       ├── ackermann_msgs-ros2/ # Ackermann steering messages
│   │       ├── serial_ros2/         # Serial communication library
│   │       └── tf2_tools/           # TF debugging tools
│   ├── build/
│   ├── install/
│   └── log/
│
└── ros2_ws/                          # Workspace 2: SLAM + Navigation
    ├── src/
    │   ├── RDK_rm_slam/             # ★ Odometry + Serial + Nav (C++)
    │   └── serial/                  # Serial library (copy)
    ├── build/
    ├── install/
    └── log/
```

---

## Features

### 1. Chassis Control — `turn_on_wheeltec_robot`

**Core Source Files (3 C++ files):**

| File | Lines | Description |
|------|-------|-------------|
| `src/wheeltec_robot.cpp` | 675 | Main chassis controller: serial comm, IMU, odometry, voltage, LED, buzzer |
| `src/Quaternion_Solution.cpp` | 135 | Mahony filter quaternion attitude estimation |
| `src/ImuProcessor.cpp` | 56 | IMU quaternion → RPY Euler angles (debug output) |

**Topics:**

| Function | Topic | Dir | Type | Description |
|----------|-------|-----|------|-------------|
| Odometry | `/odom` | Pub | `nav_msgs/Odometry` | Encoder differential model |
| IMU | `/imu/data_raw` | Pub | `sensor_msgs/Imu` | Accel + Gyro + Quaternion |
| Battery | `/PowerVoltage` | Pub | `std_msgs/Float32` | Every 10 frames |
| Velocity | `/cmd_vel` | Sub | `geometry_msgs/Twist` | → Serial → STM32 |
| RGB LED | `set_rgb_color` | Sub | `std_msgs/UInt8MultiArray` | [0]=enable, [1-3]=RGB |
| Buzzer | `buzzer_control` | Sub | `std_msgs/Bool` | Triggered on fall alert |
| Security | `chassis_security` | Sub | `std_msgs/Int8` | Safety level control |

**Serial Protocol (with STM32):**

TX Frame (11 bytes):
```
0x7B | Function Code | Data[2-8] | BCC Checksum | 0x7D
```

| Function Code | Function | Data |
|--------------|----------|------|
| `0x00` | Velocity command | linear x/y + angular z |
| `0x04` | RGB LED strip | enable + R/G/B |
| `0x05` | Buzzer | 0=off, 1=on |

RX Frame (24 bytes):
```
0x7B | Velocity[6B] | IMU[12B] | Voltage[2B] | Checksum | 0x7D
```

**Supported Car Models (30+, select via `wheeltec_param.yaml` `car_mode`):**
```
mini_mec / mini_akm / mini_tank / mini_4wd / mini_diff / mini_omni
senior_akm / senior_mec_bs / senior_mec_dl / senior_omni
top_akm_bs / top_akm_dl / top_mec_bs / top_mec_dl / top_omni
flagship_mec_bs / flagship_mec_dl / flagship_4wd_bs
V550_mec / V550_4wd / V550_akm
S100_diff / S200_diff / brushless_senior_diff
autoware_senior_akm / autoware_s200_* / autoware_top_akm_*
R550A_PLUS_4wd_arm / R550A_PLUS_diff_arm / R550A_PLUS_mec_arm
```

**Supported LiDAR (select via `wheeltec_param.yaml` `lidar_type`):**
```
rplidar_a1 / rplidar_c1 / rplidar_a2m12 / rplidar_a3 / rplidar_s1/s2/s3 / rplidar_t1
ldstl19p / ldstl06nbj / ldstl19n / ld06 / ld19 / stl26 / stl27l
ls_M10_uart / ls_M10_net / ls_M10P_* / ls_N10_* / ls_N10Plus_*
lscx / lslidar_ch
```

**Supported Cameras (select via `wheeltec_param.yaml` `camera_mode`):**
```
astra / astra_pro / dabai_u3 / gemini / usb
```

**Supported IMU (select via `wheeltec_param.yaml` `imu_mode`):**
```
stm32  (onboard STM32 IMU)
H30    (external high-precision IMU)
```

---

### 2. Odometry & Serial Driver — `RDK_rm_slam`

**4 C++ nodes + 1 Python node:**

| Node | File | Description |
|------|------|-------------|
| `odo` | `src/odo.cpp` | Subscribe `/nav/odo` → differential kinematics → publish `/odom_raw` + TF (odom→base_link) |
| `serial_port` | `src/serial_port.cpp` | **100Hz dual-thread** serial driver: receive chassis data, send navigation commands |
| `cmd_vel2serial` | `src/cmd_vel2serial.cpp` | Velocity conversion: `/cmd_vel_nav` → `/nav/control` |
| `cmd_vel2serial.py` | `scripts/cmd_vel2serial.py` | Python version (same functionality) |
| `clear_cost_map` | `src/clear_cost_map.cpp` | Clear Nav2 local + global costmap every second |

**Serial Protocol:**

| Direction | Frame Format | Rate |
|-----------|-------------|------|
| RX | `0x4A` + vx(4B) + angular_z(4B) + yaw(4B) + `0x2B` | 14 bytes |
| TX | `0xA4` + vx(4B) + angular_z(4B) + `0x2B` | 100Hz |

**Custom Messages:**
```
OdoMsg.msg:       float32 vx, angular_z, yaw
NavigationMsg.msg: float32 linear_velocity_x, angular_velocity_z
```

---

### 3. Sensor Fusion — EKF

Based on `robot_localization`:

| Input | Topic | Configuration |
|-------|-------|---------------|
| Odometry | `/odom_raw` | X/Y position, X linear velocity, Z angular velocity |
| IMU | `/imu/data` | R/P/Y attitude, Z angular velocity (differential) |
| Output | `odom_combined` | Fused odometry (30Hz) |

**4 EKF Modes (selectable via `wheeltec_ekf.launch.py`):**
- **Default** — Standard EKF fusion
- **Cartographer** — For Cartographer SLAM
- **Navigation** — For Nav2 navigation
- **SLAM** — For SLAM mapping

---

### 4. SLAM Mapping

| Method | Launch | Features |
|--------|--------|----------|
| **SLAM Toolbox** (default) | `rdk_slam.sh` | Loop closure, ASync/Localization modes |
| Gmapping (backup) | `ros2 launch rdk_rm_slam gmapping.launch.py` | 30 particles |

**SLAM Toolbox Config (mapper_params_online_async.yaml):**
- Resolution: 0.05m
- Loop closure: enabled, search distance 5.0m
- Scan matching: Ceres optimizer
- Map update interval: 1.0s

**Localization Mode:**
- Uses `mapper_params_localization.yaml`
- Loads saved map from `/home/sunrise/map`

---

### 5. Autonomous Navigation — Nav2

**Complete Nav2 Configuration (`diff_drive.yaml`):**

| Component | Implementation | Parameters |
|-----------|---------------|------------|
| **AMCL** | Adaptive Monte Carlo | 500-2000 particles, `odom_combined` frame |
| **Global Planner** | SmacPlanner2D | Dubin motion model, Hybrid A* |
| **Local Planner** | DWB | Max vel 0.15m/s, 7 critics |
| **Global Costmap** | Static + Obstacle + Inflation | Resolution 0.05m |
| **Local Costmap** | Rolling window 5×5m | Update frequency 30Hz |
| **Behavior Tree** | `navigate_w_replanning_and_recovery.xml` | With replanning + recovery |
| **Recovery** | Spin → Back up → Wait | cycle_frequency: 100Hz |
| **Velocity Smoother** | Acceleration limiter | Max accel/decel 1.5/2.0 m/s² |

**Velocity Mux (`twist_mux.yaml`):**

| Source | Topic | Priority |
|--------|-------|----------|
| Nav2 | `cmd_vel_nav` | 10 (lowest) |
| Keyboard | `cmd_vel_key` | 100 |
| Joystick | `cmd_vel_joy` | 200 (highest) |

---

### 6. Visual Human Tracking — `track_people` ⭐

| Feature | Technology |
|---------|-----------|
| **Human Detection** | YOLO11n-pose (17 COCO keypoints) |
| **Model Inference** | Horizon RDK BPU acceleration (`hbm_runtime`) |
| **Model File** | `yolo11n_pose_bayese_640x640_nv12.bin` |
| **Input Size** | 640×640 NV12 (YUV format) |
| **Multi-Target Tracking** | SORT (IOU-based, max_age=30, min_hits=3) |
| **Human Following** | Astra Pro depth camera → PID distance/angular control |
| **Lost-Target Search** | Smart direction selection + periodic rotation |
| **Fall Detection** | **4 parallel rules**: aspect ratio / tilt angle / shoulder height / center drop |
| **Buzzer Alert** | Fall → publish `buzzer_control`=True, recover → False (dedup) |
| **Web Push** | HTTP POST → `http://192.168.3.223:8080/fall_alert` |
| **Image Save** | Auto-save fall frames to `/home/sunrise/fall_images/` |

**Topics:**

| Topic | Dir | Type | Description |
|-------|-----|------|-------------|
| `/camera/color/image_raw` | Sub | `sensor_msgs/Image` | RGB image input |
| `/camera/depth/image_raw` | Sub | `sensor_msgs/Image` | Depth image input |
| `/cmd_vel` | Pub | `geometry_msgs/Twist` | Following velocity |
| `/track_people/image_raw` | Pub | `sensor_msgs/Image` | Visualization result (every 3 frames) |
| `buzzer_control` | Pub | `std_msgs/Bool` | Trigger buzzer on fall |

**Dynamic Parameter Tuning:**
```bash
ros2 param set /track_people_node target_distance 1.0
ros2 param set /track_people_node enable_fall_detection false
ros2 param set /track_people_node fall_ratio_threshold 0.8
```

---

### 7. Waypoint Cycle Navigation — `nav2_waypoint_cycle`

**Python node for multi-point navigation:**

- Click waypoints in RViz using `Publish Point` tool
- Robot navigates to each point in sequence, then loops back to the first
- Supports retry on failure (once), then skip
- Press `c` to clear all waypoints

**Topics:**

| Topic | Dir | Description |
|-------|-----|-------------|
| `/clicked_point` | Sub | RViz click to set waypoint |
| `/goal_pose` | Pub | Send navigation goal to Nav2 |
| `/path_point` | Pub | MarkerArray visualization |
| `navigate_to_pose/_action/status` | Sub | Navigation state monitor |

---

### 8. Web Control Panel — `web_video_server` 🌐

**HTTP Server (listening on `0.0.0.0:8080`):**

| Route | Function |
|-------|----------|
| `/` | **Main Dashboard** (dashboard.html) |
| `/stream?topic=...&type=mjpeg` | **MJPEG video stream** |
| `/stream_viewer?topic=...&type=mjpeg` | **Live video page** |
| `/snapshot?topic=...` | Snapshot (JPEG) |
| `/robot_control` | **Remote control panel** (virtual joystick) |
| `/control_joystick?linear_x=...&angular_z=...` | Joystick API → `/cmd_vel` |
| `/get_voltage` | **Battery voltage JSON** |
| `/fall_alert` | Fall alert push (POST) |
| `/fall_images` | **Fall image gallery** |
| `/fall_image/*` | View fall image |
| `/delete_all_fall_images` | Delete all fall images (POST) |
| `/system_control?action=...&target=...` | Node status query / control |
| `/list_streams` | Active stream list |

**Supported Video Codecs:**

| Codec | Format | Use Case |
|-------|--------|----------|
| MJPEG | Motion JPEG | Default, best browser compatibility |
| PNG | PNG stream | Lossless, high bandwidth |
| H.264 | H.264 | Low bandwidth, hardware encoding |
| VP8/VP9 | WebM | Web-optimized, high compression |
| ROS Compressed | Compressed Image | Direct passthrough of compressed topics |

**Web Pages:**

| Page | Description |
|------|-------------|
| **Dashboard** | System status, battery, video stream links, fall images |
| **Stream Viewer** | Live video viewer (fullscreen support) |
| **Robot Control** | Virtual joystick + direction buttons |
| **Fall Images** | View / delete fall detection screenshots |

**System Service (auto-start):**
```
robot_control.service → systemd → ros2 run web_video_server web_video_server
```

---

### 9. Launch Scripts

#### `rdk_slam.sh` — SLAM Mapping
```
1. Time sync (ntpd)
2. Kill residual processes
3. Source both workspaces
4. Start chassis (turn_on_wheeltec_robot)
5. Start LiDAR (RPLIDAR A1)
6. Start camera (Astra Pro)
7. Start SLAM Toolbox (async, odom→odom_combined)
```

#### `car_nav.sh` — Autonomous Navigation
```
1. Kill old processes (rplidar, wheeltec_robot, nav2, amcl)
2. Source both workspaces
3. Start chassis
4. Start LiDAR + TF + EKF (bringup_car.launch.py)
5. Start Nav2 (navigation2_no_rviz, load map.yaml)
```

---

## Hardware Requirements

| Component | Current Configuration | Alternatives |
|-----------|----------------------|--------------|
| **Compute** | Horizon RDK X3 / X5 | — |
| **Chassis** | Wheeltec mini_4wd | 30+ models available |
| **LiDAR** | RPLIDAR A1 | 30+ models available |
| **Depth Camera** | Astra Pro | astra / dabai / gemini / usb |
| **IMU** | MPU6050 on-board | H30 external |
| **Battery** | 12V LiPo | Built-in voltage monitoring |

---

## Software Dependencies

| Package | Version | Purpose |
|---------|---------|---------|
| ROS2 | Humble | Robot operating system |
| `hbm_runtime` | — | Horizon BPU inference engine |
| `robot_localization` | — | EKF sensor fusion |
| `nav2_bringup` | — | Nav2 navigation stack |
| `slam_toolbox` | — | SLAM mapping |
| `slam_gmapping` | — | Gmapping backup |
| `serial` | — | Serial communication |
| `astra_camera` | — | Astra camera driver |
| `rplidar_ros` | — | RPLIDAR driver |
| `async_web_server_cpp` | — | Web server |
| `image_transport` | — | Image transport |
| `cv_bridge` | — | ROS ↔ OpenCV bridge |
| `opencv-python` | — | Image processing |
| `numpy` | — | Numerical computing |
| `requests` | — | Web alert push |

---

## Quick Start

### Prerequisites
```bash
# ROS2 Humble
sudo apt install ros-humble-desktop

# Dependencies
sudo apt install ros-humble-robot-localization \
                 ros-humble-nav2-bringup \
                 ros-humble-slam-toolbox \
                 ros-humble-slam-gmapping \
                 ros-humble-serial

# Python dependencies
pip3 install opencv-python numpy requests hbm_runtime
```

### Build
```bash
# Chassis workspace
cd RDK_git_ws/2_ws
colcon build --symlink-install

# SLAM workspace
cd RDK_git_ws/ros2_ws
colcon build --symlink-install
```

### SLAM Mapping
```bash
./rdk_slam.sh
# After mapping, save the map
ros2 run nav2_map_server map_saver_cli -f ~/map
```

### Autonomous Navigation
```bash
./car_nav.sh
# Set initial pose and navigation goal in RViz
```

### Visual Tracking
```bash
# Start camera if not already running
ros2 launch track_people optimized_camera.launch.py

# Start YOLO tracking (includes fall detection + buzzer)
ros2 launch track_people track_people.launch.py
```

### Web Control Panel
```bash
ros2 run web_video_server web_video_server
# Open browser to http://<RDK_IP>:8080/
```

### RViz2 Visualization
```bash
ros2 launch wheeltec_rviz2 wheeltec_rviz.launch.py
```

---

## Full Topic List

### Chassis
| Topic | Dir | Type | Description |
|-------|-----|------|-------------|
| `/odom` | Pub | `nav_msgs/Odometry` | Odometry (encoder integration) |
| `/imu/data_raw` | Pub | `sensor_msgs/Imu` | Raw IMU data |
| `/PowerVoltage` | Pub | `std_msgs/Float32` | Battery voltage |
| `/cmd_vel` | Sub | `geometry_msgs/Twist` | Velocity command |
| `set_rgb_color` | Sub | `std_msgs/UInt8MultiArray` | RGB LED strip |
| `buzzer_control` | Sub | `std_msgs/Bool` | Buzzer control |
| `chassis_security` | Sub | `std_msgs/Int8` | Chassis safety level |

### Odometry & Navigation
| Topic | Dir | Type | Description |
|-------|-----|------|-------------|
| `/nav/odo` | Pub | `rdk_rm_slam/OdoMsg` | Raw odometry from MCU |
| `/nav/control` | Pub | `rdk_rm_slam/NavigationMsg` | Navigation control command |
| `/odom_raw` | Pub | `nav_msgs/Odometry` | Differential kinematic odometry |
| `odom_combined` | Pub | `nav_msgs/Odometry` | EKF fused odometry |
| `/cmd_vel_nav` | Sub | `geometry_msgs/Twist` | Nav2 velocity output |
| `/map` | Pub | `nav_msgs/OccupancyGrid` | Map |
| `/scan` | Sub | `sensor_msgs/LaserScan` | LiDAR scan |

### Nav2 Costmaps
| Topic | Type | Description |
|-------|------|-------------|
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` | Global costmap |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | Local costmap (5×5m rolling) |
| `/plan` | `nav_msgs/Path` | Global planned path |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Navigation target |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Initial pose |

### Visual Tracking
| Topic | Dir | Type | Description |
|-------|-----|------|-------------|
| `/camera/color/image_raw` | Sub | `sensor_msgs/Image` | RGB image |
| `/camera/depth/image_raw` | Sub | `sensor_msgs/Image` | Depth image |
| `/track_people/image_raw` | Pub | `sensor_msgs/Image` | Detection visualization |

### Web Server (Port 8080)
| Route | Description |
|-------|-------------|
| `/` | Dashboard |
| `/stream?topic=...` | MJPEG video stream |
| `/snapshot?topic=...` | Snapshot |
| `/robot_control` | Remote control panel |
| `/get_voltage` | Voltage JSON |
| `/fall_images` | Fall image gallery |

### TF Tree
| Frame | Description |
|-------|-------------|
| `map` | Map coordinate system |
| `odom` / `odom_combined` | Odometry coordinate system |
| `base_footprint` | Robot base footprint |
| `base_link` | Robot base link |
| `laser` | LiDAR |
| `camera_link` | Camera |
| `gyro_link` / `imu_link` | IMU |

---

## Development Guide

### Extending Serial Protocol

Follow the existing patterns for RGB LED (function code `0x04`) and buzzer (function code `0x05`):

1. Declare callback function in `wheeltec_robot.h`
2. Implement serial frame packing in `wheeltec_robot.cpp`
3. Register topic subscription in the constructor

### Adding a New Car Model

1. Set `car_mode` in `wheeltec_param.yaml`
2. Add TF offset params in `robot_model.yaml`
3. Add URDF file in `wheeltec_robot_urdf/urdf/`
4. Add Nav2 params in `wheeltec_robot_nav2/param/wheeltec_params/`

---

## FAQ

### Buzzer not working?
Verify STM32 firmware supports function code `0x05`:
```bash
ros2 topic pub /buzzer_control std_msgs/Bool "data: true"
```

### YOLO inference slow?
Ensure `hbm_runtime` is properly installed with BPU hardware acceleration. The node skips every 3 frames for visualization by default, which doesn't affect control frequency.

### Map save failed?
Check `map.yaml` for correct `image` path and matching resolution.

### How to open RViz?
```bash
ros2 launch wheeltec_rviz2 wheeltec_rviz.launch.py
```

### How to set initial pose?
Use the **2D Pose Estimate** tool in RViz2.

---

## License

Apache License 2.0

---

## Acknowledgements

- [Wheeltec](https://www.wheeltec.net/) — Chassis hardware & ROS driver
- [Horizon Robotics](https://www.horizon.ai/) — RDK platform & BPU inference engine
- [Ultralytics](https://www.ultralytics.com/) — YOLO11 model
- ROS2 / Nav2 / SLAM Toolbox open-source community
