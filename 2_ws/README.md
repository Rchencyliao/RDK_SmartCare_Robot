# WheelTec 机器人 ROS2 工作空间

基于 ROS2 的 WheelTec 轮式机器人完整驱动、SLAM 建图、自主导航与智能监控系统。

## 项目概述

本工作空间为 WheelTec 系列差速/麦克纳姆轮机器人提供完整的 ROS2 软件栈，涵盖从底层硬件驱动到上层智能应用的全链路：

- 底盘驱动与里程计
- 多种激光雷达驱动
- 深度相机驱动
- 多种 SLAM 算法（GMapping / Cartographer / SLAM Toolbox / ORB-SLAM2）
- Nav2 自主导航
- 路径点循环导航
- 人体跟踪与跌倒检测
- Web 视频服务器与控制界面

## 功能包一览

| 功能包 | 类型 | 功能描述 |
|--------|------|----------|
| `turn_on_wheeltec_robot` | C++ | 核心底盘驱动：串口通信、IMU 姿态解算、里程计 |
| `slam_nav_pkg` | Launch/Config | SLAM Toolbox + Nav2 导航集成，含建图与定位导航两种模式 |
| `wheeltec_robot_nav2` | Launch/Config | WheelTec 专用 Nav2 导航集成，支持 30+ 车型自适应参数 |
| `wheeltec_lidar_ros2` | C++ | 雷达驱动集合：RPLIDAR / 镭神LD / 雷神LS |
| `wheeltec_robot_slam` | C++ | SLAM 算法集合：GMapping / Cartographer / SLAM Toolbox / ORB-SLAM2 |
| `wheeltec_robot_msg` | Msg | 自定义消息：Data(三轴数据) |
| `ros2_astra_camera-master` | C++ | Orbbec Astra 深度相机驱动（RGBD） |
| `track_people` | Python | YOLO11-pose 人体跟踪 + 跌倒检测 + 自动跟随控制 |
| `web_video_server-ros2` | C++ | Web 视频流服务器 + 机器人遥控/监控/报警 Web 界面 |
| `nav2_waypoint_cycle` | Python | RViz 点击设置路径点循环导航 |
| `serial` | C++ | 跨平台串口通信库 |
| `ros2_slam_nav_deploy` | Launch/Config | RDK 平台 SLAM+导航部署配置 |
| `wheeltec_rviz2` | Config | RViz2 可视化配置 |
| `depend/` | 第三方 | ackermann_msgs、serial_ros2、tf2_tools 依赖 |

## 系统架构

```
┌─────────────────────────────────────────────────────────────────────┐
│                        上层应用                                      │
│  ┌──────────────┐  ┌──────────────────────────┐                      │
│  │ track_people  │  │  nav2_waypoint_cycle     │                      │
│  │ 人体跟踪/跌倒  │  │    路径点循环导航        │                      │
│  └──────┬───────┘  └──────────┬───────────────┘                      │
│         │                      │                                      │
├─────────┼──────────────────────┼──────────────────────────────────────┤
│         │           Nav2 自主导航栈                                      │
│         │          (AMCL + DWB + SmacPlanner)                           │
│         │                  │                                            │
├─────────┼──────────────────┼──────────────────────────────────────────┤
│         │            SLAM 建图/定位                                        │
│         │   (GMapping / Cartographer / SLAM Toolbox)                      │
│         │                  │                                               │
├─────────┼──────────────────┼──────────────────────────────────────────────┤
│                    传感器驱动层                                       │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐              │
│  │ turn_on_     │  │  雷达驱动     │  │  Astra相机   │              │
│  │ wheeltec_    │  │ RPLIDAR/LD/LS│  │  RGBD 驱动   │              │
│  │ robot        │  │              │  │              │              │
│  │ (底盘+IMU    │  │  /scan       │  │  /image_raw  │              │
│  │  +里程计)    │  │              │  │  /depth      │              │
│  └──────┬───────┘  └──────────────┘  └──────────────┘              │
│         │                                                            │
├─────────┼────────────────────────────────────────────────────────────┤
│  硬件层  │   STM32 下位机 (串口 115200 baud)                         │
│         └─── 电机编码器 / IMU(MPU6050) / 电压                        │
└─────────────────────────────────────────────────────────────────────┘
```

## 数据流

```
/cmd_vel (Twist) ──→ [wheeltec_robot] ──→ 串口发送帧 ──→ STM32
                                                      │
STM32 ──→ 串口接收帧 ──→ [wheeltec_robot] ─┬─→ /odom_raw (Odometry)
                                            └─→ /imu/data (IMU)
                                                    │
                          /odom_raw + /imu/data ──→ [EKF] ──→ /odom (融合里程计)
                                                    │
                              /scan + /odom ──→ [SLAM] ──→ /map (OccupancyGrid)
                                                    │
                          /map + /scan + /odom ──→ [Nav2] ──→ /cmd_vel (Twist)
```

## 核心功能包详解

### turn_on_wheeltec_robot — 底盘驱动

- 串口通信协议：帧头 `0x7B`、帧尾 `0x7D`、BCC 校验
- Mahony 滤波算法进行 IMU 姿态解算
- 差速运动学模型计算里程计
- 支持 30+ 车型（mini_4wd、mini_mec、ackermann 等）

### track_people — 人体跟踪与跌倒检测

- YOLO11n-pose 姿态估计 + 地平线 BPU 推理引擎
- SORT 多目标跟踪
- 5 规则并行跌倒检测：宽高比、倾斜角、肩高、重心跌落、举手
- 麦克纳姆轮横移 + 自适应角速度跟踪
- HTTP Web 报警 + 跌倒图像保存

### web_video_server — Web 控制界面

- 支持 MJPEG / PNG / VP8 / H264 / VP9 编码
- 机器人遥控（键盘/摇杆）
- 电压监控、跌倒报警显示
- SLAM 建图/定位/保存地图控制
- 地图实时查看

## 快速开始

### 环境要求

- ROS2 Humble / Foxy
- Ubuntu 22.04
- C++14 编译器
- Python 3.8+

### 编译

```bash
# 克隆仓库
git clone https://github.com/<your-username>/2_ws.git
cd 2_ws

# 安装依赖
rosdep install --from-paths src --ignore-src -r -y

# 编译
colcon build --symlink-install

# 加载环境
source install/setup.bash
```

### 启动底盘驱动

```bash
ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py
```

### SLAM 建图

```bash
# GMapping
ros2 launch wheeltec_robot_slam slam_gmapping.launch.py

# SLAM Toolbox
ros2 launch slam_nav_pkg slam_mapping.launch.py
```

### 自主导航

```bash
ros2 launch slam_nav_pkg navigation.launch.py
```

### 人体跟踪

```bash
ros2 launch track_people track_people.launch.py
```

### Web 控制界面

```bash
ros2 launch web_video_server web_video_server.launch.py
# 浏览器打开 http://<robot-ip>:8080
```

## 配置说明

### 车型配置

修改 `turn_on_wheeltec_robot/config/wheeltec_param.yaml`：

```yaml
car_mode: mini_4wd        # 车型：mini_4wd / mini_mec / ackermann 等
lidar_type: rplidar_a1    # 雷达型号
imu_mode: stm32           # IMU 方案：stm32 / H30
camera_mode: astra_pro    # 相机型号
```

### EKF 传感器融合

修改 `turn_on_wheeltec_robot/config/ekf.yaml` 调整融合频率与噪声参数。

### Nav2 导航参数

各车型专用参数位于 `wheeltec_robot_nav2/param/wheeltec_params/param_<car_mode>.yaml`。

## 支持的硬件

- **底盘**：WheelTec 系列差速/麦克纳姆轮/阿克曼底盘
- **下位机**：STM32（串口 115200 baud）
- **IMU**：MPU6050（内置或外置）
- **激光雷达**：RPLIDAR A1/A2/A3/C1/S1/S2/T1、镭神 LD06/LD19、雷神 CX/CH/LS
- **深度相机**：Orbbec Astra / Astra Pro / Dabai / Gemini

## 依赖

- ROS2 Humble（nav2-bringup, robot-localization, slam-toolbox, navigation2 等）
- OpenCV
- Orbbec OpenNI2 SDK
- Horizon BPU 推理引擎（人体跟踪功能）
- YDLIDAR SDK / RPLIDAR SDK

## 项目结构

```
2_ws/
├── src/
│   ├── turn_on_wheeltec_robot/   # 底盘驱动核心
│   ├── slam_nav_pkg/             # SLAM + Nav2 集成
│   ├── wheeltec_robot_nav2/      # Nav2 导航集成
│   ├── wheeltec_lidar_ros2/      # 雷达驱动
│   ├── wheeltec_robot_slam/      # SLAM 算法
│   ├── wheeltec_robot_msg/       # 自定义消息
│   ├── ros2_astra_camera-master/ # 深度相机
│   ├── track_people/             # 人体跟踪
│   ├── web_video_server-ros2/    # Web 视频
│   ├── nav2_waypoint_cycle/      # 路径点循环
│   ├── serial/                   # 串口库
│   ├── ros2_slam_nav_deploy/     # 部署配置
│   ├── wheeltec_rviz2/           # RViz 配置
│   └── depend/                   # 第三方依赖
├── build/
├── install/
└── log/
```

## License

请参阅各功能包的 `package.xml` 中的 license 声明。
