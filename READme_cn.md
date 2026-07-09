# ROS2 机器人集成仓库

本仓库包含两个 ROS2 工作区，支持机器人传感、SLAM、导航和硬件集成。

## 仓库概览

- `2_ws/`：WheelTec 机器人 ROS2 工作区
- `ros2_ws/`：RDK 差分驱动机器人 ROS2 工作区

每个工作区包含源代码包、启动文件、配置文件以及构建生成的安装产物。

## `2_ws` — WheelTec 机器人 ROS2 工作区

该工作区围绕 WheelTec 机器人平台构建，提供完整的 ROS2 软件栈，包含：

- 底盘驱动与里程计
- 激光雷达和深度相机驱动
- GMapping、Cartographer、SLAM Toolbox、ORB-SLAM2 等 SLAM 算法
- Nav2 导航与航点循环
- 人体跟踪与跌倒检测
- Web 视频流、远程控制和监控

### 关键软件包

- `turn_on_wheeltec_robot`：基于串口的底盘驱动、IMU 融合、里程计
- `wheeltec_lidar_ros2`：RPLIDAR、LD 系列、LS 系列激光雷达驱动
- `ros2_astra_camera-master`：Orbbec Astra 深度相机集成
- `wheeltec_robot_slam`：SLAM 算法集成与启动支持
- `wheeltec_robot_nav2`：WheelTec 平台的 Nav2 集成
- `slam_nav_pkg`：slam_toolbox + Nav2 地图构建和导航工作流
- `track_people`：人员跟踪、跌倒检测与跟随行为
- `web_video_server-ros2`：Web 视频流与远程监控
- `nav2_waypoint_cycle`：RViz 目标航点循环导航
- `serial`：共享串口通信库
- `wheeltec_robot_msg`：自定义消息定义
- `ros2_slam_nav_deploy`：RDK 平台部署启动与配置
- `wheeltec_rviz2`：RViz2 可视化配置

### 构建与环境

```bash
cd 2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### 常用启动命令

```bash
ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py
ros2 launch slam_nav_pkg slam_mapping.launch.py
ros2 launch slam_nav_pkg navigation.launch.py
ros2 launch track_people track_people.launch.py
ros2 launch web_video_server web_video_server.launch.py
```

## `ros2_ws` — RDK 差分驱动机器人 ROS2 工作区

该工作区以 RDK 差分驱动机器人为核心，侧重 SLAM、导航与串口硬件通信。

### 关键软件包

- `RDK_rm_slam`：差分驱动 SLAM 与导航主包
- `serial`：跨平台 ROS2 串口通信库

### 工作区功能

- RDK 硬件串口驱动
- 原始里程计与 IMU 融合（EKF）
- GMapping SLAM
- Nav2 导航（AMCL / DWB / SmacPlanner2D）
- costmap 清除与导航恢复支持

### 构建与环境

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### 常用启动命令

```bash
ros2 launch RDK_rm_slam bringup_sensors.launch.py
ros2 launch RDK_rm_slam gmapping.launch.py
ros2 launch RDK_rm_slam navigation2.launch.py
```

## 使用注意

- 推荐使用 Ubuntu 22.04 上的 ROS2 Humble 或 Foxy
- 每个工作区相互独立，运行前请先 `source` 对应工作区的 `install/setup.bash`
- 许多功能依赖实际硬件驱动和串口设备
- 如需了解包级细节，请查看各包中的 `package.xml`、`CMakeLists.txt`、`launch/` 和 `config/` 文件

## 相关链接

- `2_ws/README.md`：WheelTec 工作区文档
- `ros2_ws/README.md`：RDK 工作区文档
- `2_ws/src/slam_nav_pkg/README.md`：slam_toolbox + Nav2 地图构建与导航指南
- `2_ws/src/serial/README.md`：串口库使用说明

## 许可证与贡献

本仓库整合多个 ROS2 项目和硬件相关集成。如果要在 GitHub 发布，建议补充 LICENSE 文件并更新项目描述。
