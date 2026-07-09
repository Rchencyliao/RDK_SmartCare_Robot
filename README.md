# ROS2 Robot Integration Repository

This repository contains two ROS2 workspaces for robot sensing, SLAM, navigation, and hardware integration.

## Repository Overview

- `2_ws/`: WheelTec robot ROS2 workspace
- `ros2_ws/`: RDK differential-drive robot ROS2 workspace

Each workspace includes source packages, launch files, configuration, and built install artifacts.

## `2_ws` — WheelTec Robot ROS2 Workspace

This workspace is built around the WheelTec robot platform and provides a complete ROS2 stack for:

- chassis drive and odometry
- lidar and depth camera drivers
- SLAM with GMapping, Cartographer, SLAM Toolbox, ORB-SLAM2
- Navigation with Nav2 and waypoint cycling
- Person tracking and fall detection
- Web-based video, remote control, and monitoring

### Key packages

- `turn_on_wheeltec_robot`: serial-based chassis driver, IMU fusion, odometry
- `wheeltec_lidar_ros2`: lidar drivers for RPLIDAR, LD series, LS series
- `ros2_astra_camera-master`: Orbbec Astra depth camera integration
- `wheeltec_robot_slam`: SLAM algorithms integration and launch support
- `wheeltec_robot_nav2`: Nav2 integration for WheelTec platforms
- `slam_nav_pkg`: slam_toolbox + Nav2 mapping and navigation workflow
- `track_people`: person tracking, fall detection, and follow behavior
- `web_video_server-ros2`: web video streaming and remote monitoring
- `nav2_waypoint_cycle`: waypoint cycle navigation for RViz goals
- `serial`: shared serial communication library
- `wheeltec_robot_msg`: custom message definitions
- `ros2_slam_nav_deploy`: deployment launch and configuration for RDK platform
- `wheeltec_rviz2`: RViz2 visualization configuration

### Build and setup

```bash
cd 2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Typical launch commands

```bash
ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py
ros2 launch slam_nav_pkg slam_mapping.launch.py
ros2 launch slam_nav_pkg navigation.launch.py
ros2 launch track_people track_people.launch.py
ros2 launch web_video_server web_video_server.launch.py
```

## `ros2_ws` — RDK Differential-Drive Robot ROS2 Workspace

This workspace focuses on RDK differential-drive SLAM and navigation, with serial communication to the low-level controller.

### Key packages

- `RDK_rm_slam`: main differential-drive SLAM and navigation package
- `serial`: cross-platform ROS2 serial communication library

### Workspace features

- serial port driver for RDK hardware
- raw odometry and IMU fusion via EKF
- GMapping SLAM
- Nav2 navigation with AMCL / DWB / SmacPlanner2D
- costmap clearing and navigation recovery support

### Build and setup

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Typical launch commands

```bash
ros2 launch RDK_rm_slam bringup_sensors.launch.py
ros2 launch RDK_rm_slam gmapping.launch.py
ros2 launch RDK_rm_slam navigation2.launch.py
```

## Common usage notes

- Use ROS2 Humble or Foxy on Ubuntu 22.04 when possible
- Each workspace is independent; source the appropriate `install/setup.bash` before running commands
- Many packages require hardware drivers and serial devices to be connected
- Review `package.xml`, `CMakeLists.txt`, and `launch/` or `config/` files for package-specific details

## Useful links

- `2_ws/README.md`: WheelTec workspace documentation
- `ros2_ws/README.md`: RDK workspace documentation
- `2_ws/src/slam_nav_pkg/README.md`: slam_toolbox + Nav2 mapping and navigation guide
- `2_ws/src/serial/README.md`: serial library usage notes

## License and contribution

This repository appears to combine multiple ROS2 projects and hardware-specific integrations. If you intend to publish it on GitHub, consider adding a license file and updating package descriptions with your repository name.
