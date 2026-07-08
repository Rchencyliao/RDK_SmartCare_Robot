# 智能看护小车系统

> **基于 ROS2 Humble + 地平线 RDK + YOLO11 的智能看护机器人**

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![Hardware](https://img.shields.io/badge/Hardware-Wheeltec%20RDK-orange)](https://www.wheeltec.net/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green)](LICENSE)

---

## 目录

- [项目概述](#项目概述)
- [系统架构](#系统架构)
- [工作空间结构](#工作空间结构)
- [功能模块](#功能模块)
  - [1. 底盘控制 — `turn_on_wheeltec_robot`](#1-底盘控制--turn_on_wheeltec_robot)
  - [2. 里程计与串口驱动 — `RDK_rm_slam`](#2-里程计与串口驱动--rdk_rm_slam)
  - [3. 传感器融合 — EKF](#3-传感器融合--ekf)
  - [4. SLAM 建图](#4-slam-建图)
  - [5. 自主导航 — Nav2](#5-自主导航--nav2)
  - [6. 视觉人体追踪 — `track_people`](#6-视觉人体追踪--track_people)
  - [7. 路径点循环导航 — `nav2_waypoint_cycle`](#7-路径点循环导航--nav2_waypoint_cycle)
  - [8. Web 控制面板 — `web_video_server`](#8-web-控制面板--web_video_server)
  - [9. 启动脚本](#9-启动脚本)
- [硬件要求](#硬件要求)
- [软件依赖](#软件依赖)
- [快速开始](#快速开始)
- [完整话题清单](#完整话题清单)
- [开发指南](#开发指南)
- [常见问题](#常见问题)
- [License](#license)

---

## 项目概述

本项目基于 **地平线 RDK（机器人开发套件）** 和 **轮趣科技（Wheeltec）智能底盘**，构建了一个面向智能看护场景的机器人系统。集成了 SLAM 建图、自主导航、YOLO11 视觉人体追踪与跌倒检测、Web 远程控制面板等功能。

**核心能力：**
- **🧭 SLAM 建图** — 基于 SLAM Toolbox 的激光 SLAM，支持回环检测
- **🚗 自主导航** — Nav2 导航栈（AMCL + DWB + Smac Planner）
- **👁️ 视觉追踪** — YOLO11n-pose 人体姿态估计 + SORT 多目标跟踪
- **🆘 跌倒检测** — 四规则并行检测 + 蜂鸣器报警 + Web 推送
- **🌐 Web 控制** — 视频直播、远程遥控、跌倒图片查看

---

## 系统架构

```
┌──────────────────────────────────────────────────────────────────┐
│                     🚗 智能看护小车系统                            │
├──────────────────────────────────────────────────────────────────┤
│                                                                  │
│  启动脚本         rdk_slam.sh (建图)   car_nav.sh (导航)          │
│                                                                  │
│ ┌──── ROS2 应用层 ────────────────────────────────────────────┐  │
│ │  SLAM Toolbox       Nav2(AMCL/DWB/Smac)    track_people    │  │
│ │  (建图+回环)         (定位+规划+恢复)         (YOLO视觉+跌倒) │  │
│ │  waypoint_cycle     web_video_server                        │  │
│ │  (路径点循环导航)     (Web控制面板 :8080)                     │  │
│ └──────────┬───────────────────────────────────────────────────┘  │
│            │ EKF 融合 (robot_localization)                       │
│ ┌──────────▼───────────────────────────────────────────────────┐  │
│ │          RDK_rm_slam — 里程计 + 串口驱动                      │  │
│ │   odo → serial_port → cmd_vel2serial → clear_cost_map        │  │
│ └──────────┬───────────────────────────────────────────────────┘  │
│            │                                                     │
│ ┌──────────▼───────────────────────────────────────────────────┐  │
│ │   turn_on_wheeltec_robot — 底盘驱动                           │  │
│ │   ├─ 串口通信 ↔ STM32 下位机                                  │  │
│ │   ├─ IMU 采集 + 四元数姿态解算 (Mahony 滤波)                  │  │
│ │   ├─ 里程计推算 + 速度闭环                                    │  │
│ │   ├─ 电池电压监测 (/PowerVoltage)                             │  │
│ │   ├─ RGB 灯带控制 (set_rgb_color)                             │  │
│ │   ├─ 蜂鸣器控制 (buzzer_control, 跌倒报警用)                  │  │
│ │   └─ 底盘安全等级 (chassis_security)                          │  │
│ └───────────────────────────────────────────────────────────────┘  │
│                                                                  │
│  传感器: [RPLIDAR A1] [Astra Pro 相机] [MPU6050/9250 IMU]       │
│  计算平台: 地平线 RDK + STM32 底盘控制器                          │
│                                                                  │
└──────────────────────────────────────────────────────────────────┘
```

---

## 工作空间结构

```
RDK_git_ws/
│
├── car_nav.sh                        # 导航启动脚本
├── rdk_slam.sh                       # SLAM 建图启动脚本
├── .gitignore
├── README.md                         # 英文版文档
├── README_cn.md                      # 本文档（中文版）
│
├── 2_ws/                             # 工作空间1：底盘 + 传感器 + 视觉
│   ├── src/
│   │   ├── turn_on_wheeltec_robot/  # ★ 底盘控制 (C++)
│   │   ├── track_people/            # ★ YOLO 视觉追踪 (Python)
│   │   ├── web_video_server-ros2/   # ★ Web 控制面板 (C++/HTML)
│   │   ├── wheeltec_lidar_ros2/     # 激光雷达驱动 (30+ 型号)
│   │   ├── wheeltec_robot_msg/      # 自定义消息 (Data.msg)
│   │   ├── wheeltec_robot_nav2/     # Nav2 导航参数 + 地图
│   │   ├── wheeltec_robot_slam/     # slam_gmapping 算法库
│   │   ├── wheeltec_robot_urdf/     # 30+ 车型 URDF 模型
│   │   ├── wheeltec_rviz2/          # RViz2 启动 + 配置
│   │   ├── slam_nav_pkg/            # SLAM/导航整合启动
│   │   ├── nav2_waypoint_cycle/     # 路径点循环导航 (Python)
│   │   ├── ros2_astra_camera-master/ # Astra 相机驱动
│   │   └── depend/                  # 第三方依赖
│   │       ├── ackermann_msgs-ros2/ # Ackermann 转向消息
│   │       ├── serial_ros2/         # 串口通信库
│   │       └── tf2_tools/           # TF 调试工具
│   ├── build/
│   ├── install/
│   └── log/
│
└── ros2_ws/                          # 工作空间2：SLAM + 导航
    ├── src/
    │   ├── RDK_rm_slam/             # ★ 里程计 + 串口 + 导航 (C++)
    │   └── serial/                  # 串口库
    ├── build/
    ├── install/
    └── log/
```

---

## 功能模块

### 1. 底盘控制 — `turn_on_wheeltec_robot`

**核心源码（3 个 C++ 文件）：**

| 文件 | 行数 | 功能 |
|------|------|------|
| `src/wheeltec_robot.cpp` | 675 | 底盘主控：串口通信、IMU 采集、里程计、电压、灯带、蜂鸣器 |
| `src/Quaternion_Solution.cpp` | 135 | Mahony 滤波四元数姿态解算 |
| `src/ImuProcessor.cpp` | 56 | IMU 四元数 → RPY 欧拉角（调试输出） |

**话题清单：**

| 功能 | 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|------|
| 里程计 | `/odom` | 发布 | `nav_msgs/Odometry` | 编码器差速模型积分 |
| IMU | `/imu/data_raw` | 发布 | `sensor_msgs/Imu` | 加速度+角速度+四元数 |
| 电池电压 | `/PowerVoltage` | 发布 | `std_msgs/Float32` | 每 10 帧发布一次 |
| 速度控制 | `/cmd_vel` | 订阅 | `geometry_msgs/Twist` | → 串口 → STM32 |
| RGB 灯带 | `set_rgb_color` | 订阅 | `std_msgs/UInt8MultiArray` | [0]=使能, [1-3]=RGB |
| 蜂鸣器 | `buzzer_control` | 订阅 | `std_msgs/Bool` | 跌倒报警时触发 |
| 底盘安全 | `chassis_security` | 订阅 | `std_msgs/Int8` | 安全防护等级 |

**串口协议（与 STM32 通信）：**

发送帧（11 字节）：
```
0x7B | 功能码 | 数据[2-8] | BCC校验 | 0x7D
```

| 功能码 | 功能 | 数据说明 |
|--------|------|----------|
| `0x00` | 速度指令 | 线速度 x/y + 角速度 z |
| `0x04` | RGB 灯带 | 使能位 + R/G/B |
| `0x05` | 蜂鸣器 | 0=关, 1=开 |

接收帧（24 字节）：
```
0x7B | 速度[6B] | IMU[12B] | 电压[2B] | 校验 | 0x7D
```

**支持的车型（30+ 种，通过 `wheeltec_param.yaml` 的 `car_mode` 选择）：**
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

**支持的雷达（通过 `wheeltec_param.yaml` 的 `lidar_type` 选择）：**
```
rplidar_a1 / rplidar_c1 / rplidar_a2m12 / rplidar_a3 / rplidar_s1/s2/s3 / rplidar_t1
ldstl19p / ldstl06nbj / ldstl19n / ld06 / ld19 / stl26 / stl27l
ls_M10_uart / ls_M10_net / ls_M10P_* / ls_N10_* / ls_N10Plus_*
lscx / lslidar_ch
```

**支持的相机（通过 `wheeltec_param.yaml` 的 `camera_mode` 选择）：**
```
astra / astra_pro / dabai_u3 / gemini / usb
```

**支持的 IMU（通过 `wheeltec_param.yaml` 的 `imu_mode` 选择）：**
```
stm32  (板载 STM32 IMU)
H30    (外接高精度 IMU)
```

---

### 2. 里程计与串口驱动 — `RDK_rm_slam`

**4 个 C++ 节点 + 1 个 Python 节点：**

| 节点 | 文件 | 功能 |
|------|------|------|
| `odo` | `src/odo.cpp` | 订阅 `/nav/odo` → 差速运动学积分 → 发布 `/odom_raw` + TF (odom→base_link) |
| `serial_port` | `src/serial_port.cpp` | 100Hz 双线程串口驱动：接收下位机数据 + 发送导航速度指令 |
| `cmd_vel2serial` | `src/cmd_vel2serial.cpp` | 速度转码：`/cmd_vel_nav` → `/nav/control` |
| `cmd_vel2serial.py` | `scripts/cmd_vel2serial.py` | Python 版（同 C++ 版功能） |
| `clear_cost_map` | `src/clear_cost_map.cpp` | 每秒清理 Nav2 的 local + global costmap |

**串口协议：**

| 方向 | 帧格式 | 频率 |
|------|--------|------|
| 接收 | `0x4A` + vx(4B) + angular_z(4B) + yaw(4B) + `0x2B` | 14 字节 |
| 发送 | `0xA4` + vx(4B) + angular_z(4B) + `0x2B` | 100Hz |

**自定义消息：**
```
OdoMsg.msg:       float32 vx, angular_z, yaw
NavigationMsg.msg: float32 linear_velocity_x, angular_velocity_z
```

---

### 3. 传感器融合 — EKF

基于 `robot_localization` 包：

| 输入 | 话题 | 配置 |
|------|------|------|
| 里程计 | `/odom_raw` | X/Y 位置、X 线速度、Z 角速度 |
| IMU | `/imu/data` | R/P/Y 姿态、Z 角速度（差分模式） |
| 输出 | `odom_combined` | 融合后的里程计（30Hz） |

**4 种 EKF 模式（通过 `wheeltec_ekf.launch.py` 选择）：**
- **默认模式** — 标准 EKF 融合
- **Cartographer 模式** — Cartographer SLAM 专用
- **导航模式** — Nav2 导航专用
- **SLAM 模式** — SLAM 建图专用

---

### 4. SLAM 建图

| 方式 | 启动方式 | 特点 |
|------|----------|------|
| **SLAM Toolbox**（默认） | `rdk_slam.sh` | 支持回环检测，ASync/定位双模式 |
| Gmapping（备选） | `ros2 launch rdk_rm_slam gmapping.launch.py` | 传统粒子滤波，30 粒子 |

**SLAM Toolbox 配置参数（`mapper_params_online_async.yaml`）：**
- 分辨率：0.05m
- 回环检测：开启，搜索距离 5.0m，检测周期 0.5s
- 扫描匹配：Ceres 优化器
- 地图更新间隔：1.0s

**定位模式（加载已有地图）：**
- 使用 `mapper_params_localization.yaml`
- 加载 `/home/sunrise/map` 进行定位

---

### 5. 自主导航 — Nav2

**完整 Nav2 配置（`diff_drive.yaml`）：**

| 组件 | 实现 | 参数 |
|------|------|------|
| **AMCL 定位** | 自适应蒙特卡洛 | 500-2000 粒子，`odom_combined` 帧 |
| **全局规划** | SmacPlanner2D | Dubin 运动模型，混合 A* |
| **局部规划** | DWB | 最大速度 0.15m/s，7 个评价函数 |
| **全局代价地图** | 静态层 + 障碍层 + 膨胀层 | 分辨率 0.05m |
| **局部代价地图** | 滚动窗口 5×5m | 更新频率 30Hz |
| **行为树** | `navigate_w_replanning_and_recovery.xml` | 含重规划 + 恢复 |
| **恢复行为** | 旋转 → 后退 → 等待 | cycle_frequency: 100Hz |
| **速度平滑** | 加速度限制 | 最大加/减速度 1.5/2.0 m/s² |

**速度指令仲裁（`twist_mux.yaml`）：**
| 来源 | 话题 | 优先级 |
|------|------|--------|
| Nav2 | `cmd_vel_nav` | 10（最低） |
| 键盘 | `cmd_vel_key` | 100 |
| 摇杆 | `cmd_vel_joy` | 200（最高） |

---

### 6. 视觉人体追踪 — `track_people` ⭐

| 功能 | 技术栈 |
|------|--------|
| **人体检测** | YOLO11n-pose（17 个 COCO 关键点） |
| **模型推理** | 地平线 RDK BPU 硬件加速（`hbm_runtime`） |
| **模型文件** | `yolo11n_pose_bayese_640x640_nv12.bin` |
| **输入尺寸** | 640×640 NV12（YUV 格式） |
| **多目标跟踪** | SORT（基于 IOU，max_age=30, min_hits=3） |
| **人体跟随** | Astra Pro 深度相机测距 → 前后距离 PID + 左右自适应角速度 |
| **跟丢搜索** | 智能方向选择（根据最后目标位置）+ 周期性变向旋转 |
| **跌倒检测** | **4 规则并行**：宽高比 / 倾斜角 / 肩部高度 / 重心跌落 |
| **蜂鸣器报警** | 跌倒 → 发布 `buzzer_control`=True，恢复 → False（带去重） |
| **Web 推送** | HTTP POST → `http://192.168.3.223:8080/fall_alert` |
| **图像保存** | 自动保存跌倒帧到 `/home/sunrise/fall_images/` |

**话题：**

| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/camera/color/image_raw` | 订阅 | `sensor_msgs/Image` | RGB 图像输入 |
| `/camera/depth/image_raw` | 订阅 | `sensor_msgs/Image` | 深度图输入（测距用） |
| `/cmd_vel` | 发布 | `geometry_msgs/Twist` | 跟随控制速度 |
| `/track_people/image_raw` | 发布 | `sensor_msgs/Image` | 检测可视化结果（每 3 帧） |
| `buzzer_control` | 发布 | `std_msgs/Bool` | 跌倒时触发蜂鸣器 |

**动态调参：**
```bash
ros2 param set /track_people_node target_distance 1.0       # 跟随距离
ros2 param set /track_people_node enable_fall_detection false # 关闭跌倒检测
ros2 param set /track_people_node fall_ratio_threshold 0.8   # 宽高比阈值
```

---

### 7. 路径点循环导航 — `nav2_waypoint_cycle`

**Python 节点功能：**
- 在 RViz 中用 `Publish Point` 工具点击设置路径点
- 小车自动按顺序循环导航到达每个点
- 到达后自动前往下一个，全部走完回到第一个
- 支持失败重试（一次），仍然失败则跳过
- 按键盘 `c` 清除所有路径点

**话题：**

| 话题 | 方向 | 说明 |
|------|------|------|
| `/clicked_point` | 订阅 | RViz 点击设置路径点 |
| `/goal_pose` | 发布 | 向 Nav2 发送导航目标 |
| `/path_point` | 发布 | MarkerArray 可视化路径点 + 编号 |
| `navigate_to_pose/_action/status` | 订阅 | 监听导航状态 |

---

### 8. Web 控制面板 — `web_video_server` 🌐

**HTTP 服务器（监听 `0.0.0.0:8080`）：**

| 路由 | 功能 |
|------|------|
| `/` | **主控制面板**（dashboard.html） |
| `/stream?topic=...&type=mjpeg` | **MJPEG 视频流推送** |
| `/stream_viewer?topic=...&type=mjpeg` | **视频直播页面** |
| `/snapshot?topic=...` | 截图（JPEG） |
| `/robot_control` | **网页遥控面板**（虚拟摇杆 + 方向按钮） |
| `/control_joystick?linear_x=...&angular_z=...` | 摇杆 API → `/cmd_vel` |
| `/get_voltage` | **电池电压 JSON** |
| `/fall_alert` | 跌倒报警推送（POST） |
| `/fall_images` | **跌倒图片列表页面** |
| `/fall_image/*` | 查看跌倒图片 |
| `/delete_all_fall_images` | 删除所有跌倒图片（POST） |
| `/system_control?action=...&target=...` | 节点状态查询 / 控制 |
| `/list_streams` | 当前活跃视频流列表 |

**支持的视频编码器：**

| 编码器 | 格式 | 适用场景 |
|--------|------|----------|
| MJPEG | Motion JPEG | 默认，浏览器兼容性最好 |
| PNG | PNG 流 | 无损，高带宽 |
| H.264 | H.264 | 低带宽，需硬件编码 |
| VP8/VP9 | WebM | Web 优化，高压缩比 |
| ROS Compressed | ROS 压缩图 | 直接转发已有压缩话题 |

**Web 页面：**

| 页面 | 功能 |
|------|------|
| **Dashboard** | 系统状态、电池电压、所有视频流链接、跌倒图片入口 |
| **Stream Viewer** | 实时视频观看（支持全屏） |
| **Robot Control** | 虚拟摇杆 + 方向按钮遥控小车 |
| **Fall Images** | 查看 / 删除跌倒报警截图 |

**系统服务（开机自启）：**
```
robot_control.service → systemd → ros2 run web_video_server web_video_server
```

---

### 9. 启动脚本

#### `rdk_slam.sh` — SLAM 建图
```
1. 时间同步（ntpd）
2. 清理残留进程
3. source 两个工作空间
4. 启动底盘 (turn_on_wheeltec_robot)
5. 启动雷达 (RPLIDAR A1)
6. 启动相机 (Astra Pro, 仅彩色)
7. 启动 SLAM Toolbox (async, odom→odom_combined)
```

#### `car_nav.sh` — 自主导航
```
1. 清理进程 (rplidar, wheeltec_robot, nav2, amcl)
2. source 两个工作空间
3. 启动底盘
4. 启动雷达 + TF + EKF (bringup_car.launch.py)
5. 启动 Nav2 (navigation2_no_rviz, 加载 map.yaml)
```

---

## 硬件要求

| 组件 | 当前配置 | 可替换选项 |
|------|----------|-----------|
| **计算平台** | 地平线 RDK X3 / X5 | — |
| **底盘** | 轮趣科技 mini_4wd | 30+ 车型可选 |
| **激光雷达** | RPLIDAR A1 | 30+ 型号可选 |
| **深度相机** | Astra Pro | astra / dabai / gemini / usb |
| **IMU** | MPU6050 板载 | H30 外接高精度 |
| **电池** | 12V 锂电池 | 底盘自带电压检测 |

---

## 软件依赖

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
| `async_web_server_cpp` | — | Web 服务器 |
| `image_transport` | — | 图像传输 |
| `cv_bridge` | — | ROS ↔ OpenCV 桥接 |
| `opencv-python` | — | 图像处理 |
| `numpy` | — | 数值计算 |
| `requests` | — | Web 报警推送 |

---

## 快速开始

### 环境准备
```bash
# ROS2 Humble
sudo apt install ros-humble-desktop

# 依赖包
sudo apt install ros-humble-robot-localization \
                 ros-humble-nav2-bringup \
                 ros-humble-slam-toolbox \
                 ros-humble-slam-gmapping \
                 ros-humble-serial

# Python 依赖
pip3 install opencv-python numpy requests hbm_runtime
```

### 编译
```bash
# 底盘工作空间
cd RDK_git_ws/2_ws
colcon build --symlink-install

# SLAM 工作空间
cd RDK_git_ws/ros2_ws
colcon build --symlink-install
```

### SLAM 建图
```bash
./rdk_slam.sh
# 完成后保存地图
ros2 run nav2_map_server map_saver_cli -f ~/map
```

### 自主导航
```bash
./car_nav.sh
# 在 RViz 中设置初始位姿和导航目标
```

### 视觉追踪
```bash
# 启动相机（如未启动）
ros2 launch track_people optimized_camera.launch.py

# 启动 YOLO 追踪（含跌倒检测 + 蜂鸣器报警）
ros2 launch track_people track_people.launch.py
```

### Web 控制面板
```bash
ros2 run web_video_server web_video_server
# 浏览器打开 http://<RDK_IP>:8080/
```

### RViz2 可视化
```bash
ros2 launch wheeltec_rviz2 wheeltec_rviz.launch.py
```

---

## 完整话题清单

### 底盘
| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/odom` | 发布 | `nav_msgs/Odometry` | 里程计（编码器积分） |
| `/imu/data_raw` | 发布 | `sensor_msgs/Imu` | IMU 原始数据 |
| `/PowerVoltage` | 发布 | `std_msgs/Float32` | 电池电压 |
| `/cmd_vel` | 订阅 | `geometry_msgs/Twist` | 速度控制指令 |
| `set_rgb_color` | 订阅 | `std_msgs/UInt8MultiArray` | RGB 灯带 |
| `buzzer_control` | 订阅 | `std_msgs/Bool` | 蜂鸣器控制 |
| `chassis_security` | 订阅 | `std_msgs/Int8` | 底盘安全等级 |

### 里程计与导航
| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/nav/odo` | 发布 | `rdk_rm_slam/OdoMsg` | 下位机里程计原始数据 |
| `/nav/control` | 发布 | `rdk_rm_slam/NavigationMsg` | 导航控制指令 |
| `/odom_raw` | 发布 | `nav_msgs/Odometry` | 差速运动学里程计 |
| `odom_combined` | 发布 | `nav_msgs/Odometry` | EKF 融合里程计 |
| `/cmd_vel_nav` | 订阅 | `geometry_msgs/Twist` | Nav2 速度指令 |
| `/map` | 发布 | `nav_msgs/OccupancyGrid` | 地图 |
| `/scan` | 订阅 | `sensor_msgs/LaserScan` | 激光雷达数据 |

### Nav2 代价地图
| 话题 | 类型 | 说明 |
|------|------|------|
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` | 全局代价地图 |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | 局部代价地图（5×5m 滚动） |
| `/plan` | `nav_msgs/Path` | 全局规划路径 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | 导航目标点 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 初始位姿设置 |

### 视觉追踪
| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/camera/color/image_raw` | 订阅 | `sensor_msgs/Image` | RGB 图像 |
| `/camera/depth/image_raw` | 订阅 | `sensor_msgs/Image` | 深度图 |
| `/track_people/image_raw` | 发布 | `sensor_msgs/Image` | 检测可视化结果 |

### Web 服务器（端口 8080）
| 路由 | 功能 |
|------|------|
| `/` | 控制面板首页 |
| `/stream?topic=...` | MJPEG 视频流 |
| `/snapshot?topic=...` | 截图 |
| `/robot_control` | 遥控面板 |
| `/get_voltage` | 电压 JSON |
| `/fall_images` | 跌倒图片列表 |

### TF 变换树
| Frame | 说明 |
|-------|------|
| `map` | 地图坐标系 |
| `odom` / `odom_combined` | 里程计坐标系 |
| `base_footprint` | 机器人基座投影 |
| `base_link` | 机器人基座 |
| `laser` | 激光雷达 |
| `camera_link` | 相机 |
| `gyro_link` / `imu_link` | IMU |

---

## 开发指南

### 串口协议扩展

参照灯带（功能码 `0x04`）和蜂鸣器（功能码 `0x05`）的实现方式：

1. 在 `wheeltec_robot.h` 声明回调函数
2. 在 `wheeltec_robot.cpp` 实现串口帧打包
3. 在构造函数中注册话题订阅

### 添加新车型

1. 在 `wheeltec_param.yaml` 设置 `car_mode`
2. 在 `robot_model.yaml` 添加 TF 偏移参数
3. 在 `wheeltec_robot_urdf/urdf/` 添加 URDF 文件
4. 在 `wheeltec_robot_nav2/param/wheeltec_params/` 添加 Nav2 参数

---

## 常见问题

### 蜂鸣器不响？
确认 STM32 固件支持功能码 `0x05`：
```bash
ros2 topic pub /buzzer_control std_msgs/Bool "data: true"
```

### YOLO 推理速度慢？
确认 `hbm_runtime` 已正确安装并使用 BPU 硬件加速。节点默认每 3 帧跳帧发布可视化，不影响跟随控制。

### 地图保存失败？
检查 `map.yaml` 中 `image` 路径是否正确，分辨率与建图时保持一致。

### 如何开启 RViz？
```bash
ros2 launch wheeltec_rviz2 wheeltec_rviz.launch.py
```

### 如何手动设置初始位姿？
在 RViz2 中使用 **2D Pose Estimate** 工具。

---

## License

Apache License 2.0

---

## 致谢

- [轮趣科技 (Wheeltec)](https://www.wheeltec.net/) — 底盘硬件与 ROS 驱动
- [地平线 (Horizon Robotics)](https://www.horizon.ai/) — RDK 平台与 BPU 推理引擎
- [Ultralytics](https://www.ultralytics.com/) — YOLO11 模型
- ROS2 / Nav2 / SLAM Toolbox 开源社区
