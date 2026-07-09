# RDK 差速驱动机器人 ROS2 工作空间

基于 ROS2 的 RDK 平台差速驱动机器人 SLAM 建图与自主导航系统。

## 项目概述

本工作空间为 RDK 差速驱动机器人提供完整的 SLAM 建图与自主导航软件栈，从底层串口通信到上层导航规划全链路实现：

- 串口驱动与下位机通信
- 里程计计算与发布
- EKF 传感器融合（里程计 + IMU）
- GMapping SLAM 建图
- Nav2 自主导航（AMCL 定位 + DWB 控制器 + SmacPlanner2D）
- 代价地图周期清除

## 功能包一览

| 功能包 | 类型 | 功能描述 |
|--------|------|----------|
| `rdk_rm_slam` | C++ | 差速机器人 SLAM + 导航主包：串口驱动、里程计、速度转换、代价地图清除 |
| `serial` | C++ | 跨平台串口通信库（Linux / Windows） |

## 系统架构

```
┌──────────────────────────────────────────────────────────────────┐
│                       Nav2 自主导航栈                             │
│            AMCL 定位 + DWB 局部规划 + SmacPlanner2D 全局规划      │
│                              │                                   │
├──────────────────────────────┼───────────────────────────────────┤
│                       SLAM 建图 / 定位                           │
│                     GMapping (粒子滤波)                           │
│                              │                                   │
├──────────────────────────────┼───────────────────────────────────┤
│                        传感器融合                                 │
│              EKF (robot_localization)                             │
│            融合 /odom_raw + /imu/data → /odom                     │
│                              │                                   │
├──────────────────────────────┼───────────────────────────────────┤
│                        驱动节点层                                 │
│  ┌─────────────┐  ┌──────────────┐  ┌────────────────────┐      │
│  │ serial_port │  │     odo      │  │  cmd_vel2serial    │      │
│  │  串口驱动   │  │   里程计     │  │    速度转换         │      │
│  └──────┬──────┘  └──────────────┘  └────────────────────┘      │
│         │                                                        │
├─────────┼────────────────────────────────────────────────────────┤
│  硬件层  │   STM32 下位机 (串口 115200 baud)                      │
│         └─── 编码器 / MPU6050 IMU                                │
└──────────────────────────────────────────────────────────────────┘
```

## 数据流

```
Nav2 控制器 ──→ /cmd_vel_nav (Twist)
                     │
              [cmd_vel2serial]
                     │
              /nav/control (NavigationMsg)
                     │
              [serial_port_node] ──→ 串口发送帧 ──→ STM32
                     │
              STM32 ──→ 串口接收帧 ──→ /nav/odo (OdoMsg)
                     │
              [odo_node] ──→ /odom_raw (Odometry) + TF(odom→base_link)
                     │
              /odom_raw + /imu/data ──→ [EKF] ──→ /odom (融合里程计)
                     │
              /scan + /odom ──→ [GMapping] ──→ /map (OccupancyGrid)
                     │
              /map + /scan + /odom ──→ [Nav2] ──→ /cmd_vel_nav (Twist)
```

### 串口通信协议

**发送帧**（主机 → STM32）：
```
[0xA4] [vx(float, 4字节)] [angular_z(float, 4字节)] [0x2B]
```

**接收帧**（STM32 → 主机）：
```
[0x4A] [vx(float, 4字节)] [angular_z(float, 4字节)] [yaw(float, 4字节)] [0x2B]
```

## 核心节点详解

### serial_port — 串口驱动节点

- **节点名**：`serial_driver_node`
- **订阅**：`/nav/control` (NavigationMsg) — 接收导航速度指令
- **发布**：`/nav/odo` (OdoMsg) — 发布下位机里程计数据
- **双线程架构**：发送线程 100Hz + 接收线程持续读取
- **超时保护**：200 次未收到新指令自动归零，防止失控
- **参数**：`port_name`（默认 `/dev/ttyUSB0`）、`baudrate`（默认 115200）

### odo — 里程计节点

- **节点名**：`odo_node`
- **订阅**：`/nav/odo` (OdoMsg) — 接收下位机原始数据
- **发布**：`/odom_raw` (Odometry) + TF `odom → base_link`
- **差速运动学积分**：`x += vx * cos(θ) * dt`，`y += vx * sin(θ) * dt`
- **航向角**：直接使用 IMU 上报的 yaw（非轮式积分）
- **心跳机制**：0.5s 未收到数据则发布零速度 TF，防止导航崩溃

### cmd_vel2serial — 速度转换节点

- **订阅**：`/cmd_vel_nav` (Twist) — Nav2 导航速度
- **发布**：`/nav/control` (NavigationMsg) — 串口控制消息
- 提供C++和Python两个版本

### clear_cost_map — 代价地图清除节点

- 以 1Hz 周期调用 Nav2 清除代价地图服务
- 防止动态障碍物残留影响导航规划

## 自定义消息

### NavigationMsg.msg — 导航控制消息
```
std_msgs/Header header
float32 linear_velocity_x    # 前进速度 (m/s)
float32 angular_velocity_z   # 角速度 (rad/s)
```

### OdoMsg.msg — 里程计数据消息
```
std_msgs/Header header
float32 vx         # 前进线速度 (m/s)
float32 angular_z  # 角速度 (rad/s)
float32 yaw        # 航向角 (rad)
```

## Launch 文件

| Launch 文件 | 功能 |
|-------------|------|
| `bringup_sensors.launch.py` | 启动 YDLIDAR X3 雷达 + 静态 TF + EKF |
| `bringup_car.launch.py` | 启动 RPLIDAR 雷达（旧版） |
| `tf_static.launch.py` | 发布 base_link→laser、base_link→imu_link 静态 TF |
| `ekf.launch.py` | 启动 EKF 传感器融合 |
| `gmapping.launch.py` | 启动 GMapping SLAM 建图 |
| `navigation2.launch.py` | 启动 Nav2 导航（带 RViz） |
| `navigation2_no_rviz.launch.py` | 启动 Nav2 导航（无头模式） |

## 配置文件

| 配置文件 | 说明 |
|----------|------|
| `config/ekf.yaml` | EKF 融合参数（30Hz，2D 模式，odom0 + imu0） |
| `config/slam_gmapping.yaml` | GMapping 参数（30 粒子，5cm 分辨率，6m 激光范围） |
| `config/diff_drive.yaml` | Nav2 导航参数（AMCL + DWB + SmacPlanner2D） |
| `maps/map.yaml` | 实际环境地图 |
| `maps/sim_map.yaml` | 仿真环境地图 |

### 关键导航参数

- **AMCL**：500~2000 粒子，likelihood_field 激光模型
- **DWB 控制器**：最大线速度 0.15m/s，最大角速度 0.5rad/s
- **SmacPlanner2D**：全局规划，Dubins 运动模型
- **代价地图**：5×5m 局部窗口，5cm 分辨率
- **footprint**：矩形 [-0.135, -0.09] ~ [0.135, 0.09]

### 传感器安装位置

- 雷达：base_link 前方 10cm，上方 15cm
- IMU：base_link 上方 5cm

## 快速开始

### 环境要求

- ROS2 Humble / Foxy
- Ubuntu 22.04
- C++14 编译器
- YDLIDAR X3 / RPLIDAR 激光雷达

### 编译

```bash
# 克隆仓库
git clone https://github.com/<your-username>/ros2_ws.git
cd ros2_ws

# 安装依赖
rosdep install --from-paths src --ignore-src -r -y

# 编译
colcon build --symlink-install

# 加载环境
source install/setup.bash
```

### 一键启动

```bash
# 启动所有节点（sensors + nav2 + odo + serial + cmd_vel2serial + clear_costmap）
cd src/RDK_rm_slam
bash begin.sh
```

### 一键停止

```bash
bash stop.sh
```

### 分步启动

```bash
# 1. 启动传感器（雷达 + TF + EKF）
ros2 launch rdk_rm_slam bringup_sensors.launch.py

# 2. 启动导航
ros2 launch rdk_rm_slam navigation2.launch.py

# 3. 启动里程计
ros2 run rdk_rm_slam odo

# 4. 启动串口驱动
ros2 run rdk_rm_slam serial_port

# 5. 启动速度转换
ros2 run rdk_rm_slam cmd_vel2serial

# 6. 启动代价地图清除
ros2 run rdk_rm_slam clear_cost_map
```

### SLAM 建图

```bash
ros2 launch rdk_rm_slam gmapping.launch.py
```

### 保存地图

```bash
ros2 run nav2_map_server map_saver_cli -f maps/my_map
```

## 串口库 (serial)

`serial` 包是跨平台 C++ 串口通信库，为 `serial_port` 节点提供底层串口操作：

- 支持平台：Linux（POSIX termios）、Windows（Win32 API）、macOS
- 线程安全：POSIX mutex / Win32 Mutex
- 支持自定义波特率
- 完整的串口配置：数据位(5-8)、校验位(无/奇/偶)、停止位(1/1.5/2)、流控
- 超时控制：字节间超时 + 总超时

## 硬件要求

- **底盘**：差速驱动机器人
- **下位机**：STM32（串口 115200 baud）
- **IMU**：MPU6050
- **激光雷达**：YDLIDAR X3 或 RPLIDAR A1

## 项目结构

```
ros2_ws/
├── src/
│   ├── RDK_rm_slam/
│   │   ├── src/                    # 源码
│   │   │   ├── serial_port.cpp    # 串口驱动节点
│   │   │   ├── odo.cpp            # 里程计节点
│   │   │   ├── cmd_vel2serial.cpp # 速度转换节点
│   │   │   └── clear_cost_map.cpp # 代价地图清除
│   │   ├── scripts/
│   │   │   └── cmd_vel2serial.py  # Python版速度转换
│   │   ├── msg/
│   │   │   ├── NavigationMsg.msg  # 导航控制消息
│   │   │   └── OdoMsg.msg         # 里程计消息
│   │   ├── launch/                # 启动文件
│   │   ├── config/                # 参数配置
│   │   ├── maps/                  # 地图文件
│   │   ├── begin.sh               # 一键启动
│   │   └── stop.sh                # 一键停止
│   └── serial/                    # 串口通信库
│       ├── include/serial/        # 头文件
│       └── src/                   # 实现
├── build/
├── install/
└── log/
```

## License

请参阅各功能包的 `package.xml` 中的 license 声明。
