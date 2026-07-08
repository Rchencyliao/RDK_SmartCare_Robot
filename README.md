# 智能看护小车系统 — RDK Smart Care Robot

> **基于 ROS2 Humble + 地平线 RDK + YOLO11 的智能看护机器人**
> A ROS2 Humble-based intelligent care robot with YOLO11 pose estimation, SLAM, and autonomous navigation.

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![Hardware](https://img.shields.io/badge/Hardware-Wheeltec%20RDK-orange)](https://www.wheeltec.net/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green)](LICENSE)

---

## 📋 目录 | Table of Contents

- [项目概述 | Overview](#-项目概述--overview)
- [系统架构 | System Architecture](#-系统架构--system-architecture)
- [功能模块 | Features](#-功能模块--features)
- [硬件要求 | Hardware Requirements](#-硬件要求--hardware-requirements)
- [软件依赖 | Software Dependencies](#-软件依赖--software-dependencies)
- [工作空间结构 | Workspace Structure](#-工作空间结构--workspace-structure)
- [快速开始 | Quick Start](#-快速开始--quick-start)
- [话题清单 | Topic List](#-话题清单--topic-list)
- [参数配置 | Parameters](#-参数配置--parameters)
- [开发指南 | Development Guide](#-开发指南--development-guide)
- [常见问题 | FAQ](#-常见问题--faq)

---

## 📌 项目概述 | Overview

本项目基于 **地平线 RDK（机器人开发套件）** 和 **轮趣科技（Wheeltec）智能底盘**，构建了一个面向智能看护场景的机器人系统。集成了 SLAM 建图、自主导航、YOLO11 视觉人体追踪、跌倒检测报警等功能。

**核心能力：**
- **🧭 SLAM 建图** — 基于 SLAM Toolbox 的激光 SLAM，支持回环检测
- **🚗 自主导航** — Nav2 导航栈（AMCL + DWB + Smac Planner）
- **👁️ 视觉追踪** — YOLO11n-pose 人体姿态估计 + SORT 多目标跟踪
- **🆘 跌倒检测** — 四规则并行检测 + 蜂鸣器报警 + Web 推送

---

## 🏗 系统架构 | System Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│                     🚗 智能看护小车系统 RDK                        │
├──────────────────────────────────────────────────────────────────┤
│                                                                  │
│  启动脚本         rdk_slam.sh (建图)   car_nav.sh (导航)          │
│                                                                  │
│ ┌──── ROS2 应用层 ────────────────────────────────────────────┐  │
│ │  SLAM Toolbox    Gmapping    Nav2(AMCL/DWB)   track_people │  │
│ │  (建图+回环)     (备用)      (定位+规划)       (YOLO视觉)   │  │
│ └──────────┬───────────────────────────────────────────────────┘  │
│            │ EKF 融合                                             │
│ ┌──────────▼───────────────────────────────────────────────────┐  │
│ │          RDK_rm_slam — 里程计 + 串口驱动                      │  │
│ │   odo → serial_port → cmd_vel2serial → clear_cost_map        │  │
│ └──────────┬───────────────────────────────────────────────────┘  │
│            │                                                     │
│ ┌──────────▼───────────────────────────────────────────────────┐  │
│ │   turn_on_wheeltec_robot — 底盘驱动                           │  │
│ │   ├─ 串口通信 ↔ STM32 下位机                                  │  │
│ │   ├─ IMU 采集 + 四元数姿态解算                                │  │
│ │   ├─ 里程计推算 + 速度闭环                                    │  │
│ │   ├─ 电池电压监测                                             │  │
│ │   ├─ RGB 灯带控制                                             │  │
│ │   └─ 蜂鸣器控制（跌倒报警）                                    │  │
│ └───────────────────────────────────────────────────────────────┘  │
│                                                                  │
│  传感器: [RPLIDAR A1] [Astra Pro 相机] [MPU6050/9250 IMU]       │
│  计算平台: 地平线 RDK + STM32 底盘控制器                          │
│                                                                  │
└──────────────────────────────────────────────────────────────────┘
```

---

## ✨ 功能模块 | Features

### 1️⃣ 底盘控制 — `turn_on_wheeltec_robot`

| 功能 | 说明 |
|------|------|
| 串口通信 | 与 STM32 下位机通过自定义协议通信（帧头 `0x7B`，BCC 校验） |
| 速度闭环 | 订阅 `/cmd_vel` → 串口转发给 STM32 |
| IMU 采集 | MPU6050/9250 加速度 + 陀螺仪，Mahony 滤波四元数解算 |
| 里程计发布 | 编码器差速模型积分 → `/odom` |
| 电池电压 | `/PowerVoltage` |
| RGB 灯带 | 订阅 `set_rgb_color` 设置底盘灯带颜色 |
| 蜂鸣器 | 订阅 `buzzer_control`，跌倒报警时触发 |
| 底盘安全 | 订阅 `chassis_security` 控制安全防护等级 |

### 2️⃣ 里程计与串口 — `RDK_rm_slam`

| 节点 | 功能 |
|------|------|
| `odo` | 接收下位机里程计数据，差速运动学积分 → `/odom_raw` + TF |
| `serial_port` | 100Hz 双线程串口通信，接收/发送底盘数据 |
| `cmd_vel2serial` | `/cmd_vel_nav` 到 `/nav/control` 协议转换 |
| `clear_cost_map` | 每秒清除 Nav2 局部/全局代价地图 |

### 3️⃣ 传感器融合 — EKF

- 融合 `/odom_raw`（里程计）+ `/imu/data`（IMU）→ `odom_combined`
- 4 种 EKF 配置模式：默认 / Cartographer / Nav / SLAM

### 4️⃣ SLAM 建图 — SLAM Toolbox / Gmapping

| 方式 | 启动命令 | 特点 |
|------|----------|------|
| **SLAM Toolbox**（默认） | `rdk_slam.sh` | 支持回环检测，ASync 模式 |
| Gmapping（备选） | `gmapping.launch.py` | 传统粒子滤波，30 粒子 |

### 5️⃣ 自主导航 — Nav2

- **AMCL** — 500-2000 粒子，`odom_combined` 帧
- **全局规划** — SmacPlanner2D（Dubin 运动模型）
- **局部规划** — DWB，最大速度 0.15 m/s
- **行为树** — `navigate_w_replanning_and_recovery.xml`
- **恢复行为** — 旋转 → 后退 → 等待

### 6️⃣ 视觉人体追踪 — `track_people` ⭐

| 功能 | 技术栈 |
|------|--------|
| 人体检测 | **YOLO11n-pose**（17 个 COCO 关键点） |
| 模型推理 | 地平线 RDK BPU 硬件加速（`hbm_runtime`） |
| 输入尺寸 | 640×640 NV12 |
| 多目标跟踪 | SORT（IOU + 卡尔曼风格） |
| 人体跟随 | 深度相机测距 → 前后/左右 PID 控制 |
| 跟丢搜索 | 智能方向选择 + 周期性变向旋转 |
| **跌倒检测** | **4 规则并行**：宽高比 / 倾斜角 / 肩部高度 / 重心跌落 |
| **蜂鸣器报警** | 🚨 跌倒 → 蜂鸣器响，恢复 → 停（带去重） |
| Web 推送 | HTTP POST 到 `http://192.168.3.223:8080/fall_alert` |
| 图像保存 | 自动保存跌倒帧到 `/home/sunrise/fall_images/` |

---

## 🛠 硬件要求 | Hardware Requirements

| 组件 | 型号 | 说明 |
|------|------|------|
| **计算平台** | 地平线 RDK X3 / X5 | 运行 ROS2 + YOLO 推理 |
| **底盘** | 轮趣科技 Wheeltec（mini_4wd 等 30+ 车型） | STM32 驱动 |
| **激光雷达** | RPLIDAR A1（当前配置） | 12m 测距，8K 采样率 |
| **深度相机** | Astra Pro（当前配置） | 640×480 彩色 + 深度 |
| **IMU** | MPU6050 / MPU9250 | 板载或外接 |
| **电池** | 12V 锂电池 | 底盘自带电压检测 |

**支持的雷达（可配置）：**
```
rplidar_a1 / rplidar_c1 / ldstl19p / ldstl06nbj / ldstl19n
ls_M10_uart / ls_M10_net / ls_M10P_uart / ls_N10_uart
ls_N10Plus_uart / lscx
```

**支持的相机（可配置）：**
```
astra / astra_pro / dabai_u3 / gemini / usb
```

---

## 📦 软件依赖 | Software Dependencies

| 依赖 | 版本 | 用途 |
|------|------|------|
| ROS2 | Humble | 机器人操作系统 |
| `hbm_runtime` | — | 地平线 BPU 推理引擎 |
| `robot_localization` | — | EKF 传感器融合 |
| `nav2_bringup` | — | Nav2 导航栈 |
| `slam_toolbox` | — | SLAM 建图 |
| `slam_gmapping` | — | Gmapping 备用建图 |
| `serial` | — | 串口通信库 |
| `astra_camera` | — | Astra 相机驱动 |
| `rplidar_ros` | — | RPLIDAR 驱动 |
| `opencv-python` | — | 图像处理 |
| `numpy` | — | 数值计算 |
| `requests` | — | Web 报警推送 |

---

## 📁 工作空间结构 | Workspace Structure

```
RDK_git_ws/
├── 2_ws/                              # 工作空间1：底盘 + 传感器 + 视觉
│   ├── src/
│   │   ├── turn_on_wheeltec_robot/   # ★ 底盘控制 (C++)
│   │   │   ├── src/wheeltec_robot.cpp     # 底盘主控
│   │   │   ├── src/ImuProcessor.cpp       # IMU 处理
│   │   │   ├── src/Quaternion_Solution.cpp # 四元数解算
│   │   │   ├── launch/                    # 启动文件
│   │   │   │   ├── turn_on_wheeltec_robot.launch.py
│   │   │   │   ├── base_serial.launch.py
│   │   │   │   ├── wheeltec_ekf.launch.py
│   │   │   │   └── wheeltec_lidar.launch.py
│   │   │   └── config/                    # 配置文件
│   │   │       ├── wheeltec_param.yaml
│   │   │       ├── ekf.yaml
│   │   │       └── robot_model.yaml
│   │   ├── track_people/              # ★ YOLO 视觉追踪 (Python)
│   │   │   ├── track_people/track_people_node.py  # 主节点
│   │   │   ├── track_people/diagnostic_model.py    # 模型诊断
│   │   │   ├── track_people/check_quant.py         # 量化检查
│   │   │   └── launch/track_people.launch.py
│   │   ├── wheeltec_lidar_ros2/       # 激光雷达驱动
│   │   ├── wheeltec_robot_msg/        # 自定义消息
│   │   └── wheeltec_robot_urdf/       # URDF 模型
│   ├── build/                         # 编译输出
│   └── install/                       # 安装文件
│
├── ros2_ws/                           # 工作空间2：SLAM + 导航
│   ├── src/
│   │   ├── RDK_rm_slam/              # ★ RDK SLAM 主包
│   │   │   ├── src/
│   │   │   │   ├── odo.cpp                   # 里程计
│   │   │   │   ├── serial_port.cpp            # 串口驱动
│   │   │   │   ├── cmd_vel2serial.cpp         # 速度转码
│   │   │   │   └── clear_cost_map.cpp         # 代价地图清理
│   │   │   ├── launch/
│   │   │   │   ├── bringup_car.launch.py
│   │   │   │   ├── bringup_sensors.launch.py
│   │   │   │   ├── navigation2.launch.py
│   │   │   │   ├── navigation2_no_rviz.launch.py
│   │   │   │   └── ekf.launch.py
│   │   │   ├── config/
│   │   │   │   ├── ekf.yaml
│   │   │   │   └── diff_drive.yaml    # Nav2 完整配置
│   │   │   ├── msg/                   # 自定义消息
│   │   │   │   ├── OdoMsg.msg
│   │   │   │   └── NavigationMsg.msg
│   │   │   ├── maps/                  # 已保存地图
│   │   │   └── scripts/
│   │   └── serial/                    # 串口库
│   ├── build/
│   └── install/
│
├── car_nav.sh                         # 导航启动脚本
├── rdk_slam.sh                        # SLAM 建图启动脚本
└── README.md                          # 本文件
```

---

## 🚀 快速开始 | Quick Start

### 环境准备 | Prerequisites

```bash
# 安装 ROS2 Humble
sudo apt install ros-humble-desktop

# 安装依赖
sudo apt install ros-humble-robot-localization \
                 ros-humble-nav2-bringup \
                 ros-humble-slam-toolbox \
                 ros-humble-slam-gmapping \
                 ros-humble-serial

# 安装 Python 依赖
pip3 install opencv-python numpy requests hbm_runtime
```

### 编译 | Build

```bash
# 编译底盘工作空间
cd RDK_git_ws/2_ws
colcon build --symlink-install

# 编译 SLAM 工作空间
cd RDK_git_ws/ros2_ws
colcon build --symlink-install
```

### SLAM 建图 | Mapping

```bash
# 方式1：一键启动（SLAM Toolbox）
./rdk_slam.sh

# 方式2：分步启动
source /opt/ros/humble/setup.bash
source ~/RDK_git_ws/2_ws/install/setup.bash
source ~/RDK_git_ws/ros2_ws/install/setup.bash

ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py
ros2 launch rdk_rm_slam bringup_car.launch.py &
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file /home/sunrise/slam_config/mapper_params_online_async.yaml \
  -r odom:=odom_combined

# 建图完成后保存地图
ros2 run nav2_map_server map_saver_cli -f ~/map
```

### 自主导航 | Navigation

```bash
# 一键启动（已有地图）
./car_nav.sh

# 手动设置初始位姿
# 在 RViz2 中使用 "2D Pose Estimate" 工具
```

### 视觉追踪 | Visual Tracking

```bash
# 启动相机（如未启动）
ros2 launch track_people optimized_camera.launch.py

# 启动 YOLO 视觉追踪（含跌倒检测 + 蜂鸣器报警）
ros2 launch track_people track_people.launch.py
```

### RViz2 可视化

```bash
# 导航模式下自动启动 RViz
# 或手动启动
rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz
```

---

## 📡 话题清单 | Topic List

### 底盘 | Chassis

| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/odom` | 发布 | `nav_msgs/Odometry` | 里程计 |
| `/imu/data_raw` | 发布 | `sensor_msgs/Imu` | IMU 数据 |
| `/PowerVoltage` | 发布 | `std_msgs/Float32` | 电池电压 |
| `/cmd_vel` | 订阅 | `geometry_msgs/Twist` | 速度指令 |
| `/set_rgb_color` | 订阅 | `std_msgs/UInt8MultiArray` | RGB 灯带 |
| `/buzzer_control` | 订阅 | `std_msgs/Bool` | 蜂鸣器控制 |
| `/chassis_security` | 订阅 | `std_msgs/Int8` | 安全等级 |

### 里程计与导航 | Odom & Navigation

| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/nav/odo` | 发布 | `rdk_rm_slam/OdoMsg` | 下位机里程计原始数据 |
| `/nav/control` | 发布 | `rdk_rm_slam/NavigationMsg` | 导航控制指令 |
| `/odom_raw` | 发布 | `nav_msgs/Odometry` | 差速运动学里程计 |
| `odom_combined` | 发布 | `nav_msgs/Odometry` | EKF 融合里程计 |
| `/cmd_vel_nav` | 订阅 | `geometry_msgs/Twist` | Nav2 速度指令 |
| `/map` | 发布 | `nav_msgs/OccupancyGrid` | 地图 |
| `/scan` | 订阅 | `sensor_msgs/LaserScan` | 激光雷达数据 |

### Nav2 代价地图 | Nav2 Costmaps

| 话题 | 说明 |
|------|------|
| `/global_costmap/costmap` | 全局代价地图 |
| `/local_costmap/costmap` | 局部代价地图（滚动 5×5m） |
| `/plan` | 全局规划路径 |

### 视觉追踪 | Visual Tracking

| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/camera/color/image_raw` | 订阅 | `sensor_msgs/Image` | RGB 图像 |
| `/camera/depth/image_raw` | 订阅 | `sensor_msgs/Image` | 深度图像 |
| `/track_people/image_raw` | 发布 | `sensor_msgs/Image` | 检测可视化结果 |
| `/buzzer_control` | 发布 | `std_msgs/Bool` | 蜂鸣器控制（跌倒时触发） |

---

## ⚙️ 参数配置 | Parameters

### 硬件配置 (wheeltec_param.yaml)

```yaml
car_mode: mini_4wd        # 车型：mini_mec / mini_akm / mini_4wd / ...
lidar_type: rplidar_a1    # 雷达型号
imu_mode: stm32            # IMU 类型：stm32 / H30
camera_mode: astra_pro     # 相机型号：astra / astra_pro / usb / ...
```

### 视觉追踪参数 (动态调参)

```bash
# 调整跟随距离
ros2 param set /track_people_node target_distance 1.0

# 关闭跌倒检测
ros2 param set /track_people_node enable_fall_detection false

# 调整跌倒检测灵敏度
ros2 param set /track_people_node fall_ratio_threshold 0.8
```

---

## 🔧 开发指南 | Development Guide

### 添加新功能 | Adding Features

**蜂鸣器控制示例**（已实现，可作参考）：

1. 在 `wheeltec_robot.h` 声明订阅者和回调函数
2. 在 `wheeltec_robot.cpp` 实现回调 + 串口发送
3. 在构造中注册话题
4. 在调用端发布消息即可

### 串口协议格式 | Serial Protocol

**发送帧（11 字节，向下位机）：**

```
0x7B | 功能码 | 数据[2-8] | 校验 | 0x7D
```

| 功能码 | 功能 | 数据说明 |
|--------|------|----------|
| `0x00` | 速度指令 | 线速度 x/y + 角速度 z |
| `0x04` | RGB 灯带 | 使能位 + R/G/B |
| `0x05` | 蜂鸣器 | 0=关, 1=开 |

**接收帧（24 字节，来自下位机）：**

```
0x7B | 速度[6B] | IMU[12B] | 电压[2B] | 校验 | 0x7D
```

### 添加新车型 | Adding a New Car Model

1. 在 `wheeltec_param.yaml` 的 `car_mode` 中选择车型
2. 在 `robot_model.yaml` 中添加对应的 URDF 和 TF 参数

---

## ❓ 常见问题 | FAQ

### Q: 蜂鸣器不响？

A: 确认 STM32 固件支持功能码 `0x05`。可以用以下命令手动测试：

```bash
ros2 topic pub /buzzer_control std_msgs/Bool "data: true"
```

### Q: YOLO 推理速度慢？

A: 确认 `hbm_runtime` 已正确安装并使用了 BPU 硬件加速。视觉节点默认跳帧策略（每 3 帧发布可视化），不影响跟随控制频率。

### Q: 地图保存后加载失败？

A: 检查 `map.yaml` 中 `image` 路径是否正确，分辨率与建图时一致。

### Q: 如何开启 RViz？

A: 使用 `navigation2.launch.py`（带 RViz）而非 `navigation2_no_rviz.launch.py`：

```bash
ros2 launch rdk_rm_slam navigation2.launch.py map:=/path/to/map.yaml
```

### Q: 如何手动调整初始位姿？

A: 在 RViz2 中使用 **2D Pose Estimate** 工具，或在终端发布：

```bash
ros2 topic pub /initialpose geometry_msgs/PoseWithCovarianceStamped "{...}"
```

---

## 📄 License

本项目基于 Apache License 2.0 开源。各子模块的许可证请参见相应目录下的 LICENSE 文件。

This project is open-sourced under the Apache License 2.0. See individual submodule directories for their respective licenses.

---

## 🤝 致谢 | Acknowledgements

- [轮趣科技 (Wheeltec)](https://www.wheeltec.net/) — 底盘硬件与 ROS 驱动
- [地平线 (Horizon Robotics)](https://www.horizon.ai/) — RDK 平台与 BPU 推理引擎
- [Ultralytics](https://www.ultralytics.com/) — YOLO11 模型
- 开源社区 ROS2、Nav2、SLAM Toolbox 等

---

> **项目状态：** 开发中 | **维护者：** @sunrise
