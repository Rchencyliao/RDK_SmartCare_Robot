# ROS2 SLAM + 自主导航方案（slam_toolbox + Nav2）

针对实验室桌腿多、相似特征多的场景优化的 SLAM 建图与导航方案。使用 **slam_toolbox** 进行建图和纯定位（替代 AMCL），使用 **Navigation2** 进行路径规划和导航。

## 项目结构

```
slam_nav_pkg/
├── config/
│   ├── mapper_params_online_async.yaml   # SLAM 建图参数（针对桌腿场景优化）
│   ├── mapper_params_localization.yaml   # SLAM 纯定位参数（替代AMCL）
│   ├── nav2_params.yaml                  # Nav2 导航栈参数
│   └── twist_mux.yaml                    # 速度指令多路复用
├── launch/
│   ├── slam_mapping.launch.py            # 建图启动
│   ├── navigation.launch.py              # 导航启动（纯定位+Nav2）
│   └── rviz.launch.py                    # RViz 启动
├── maps/
│   ├── lab_map.yaml                      # 地图元数据（占位，建图后替换）
│   └── README.txt
├── CMakeLists.txt
├── package.xml
└── README.md
```

## 依赖安装

```bash
# 1. 安装 slam_toolbox
sudo apt install ros-humble-slam-toolbox

# 2. 安装 Navigation2
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup

# 3. 安装 RViz2
sudo apt install ros-humble-rviz2

# 4. 安装键盘控制（建图时手动驾驶用）
sudo apt install ros-humble-teleop-twist-keyboard

# 5. 安装 twist_mux（速度多路复用，可选）
sudo apt install ros-humble-twist-mux
```

## 编译

```bash
cd ~/ros2_ws
colcon build --packages-select slam_nav_pkg
source install/setup.bash
```

## 第一步：SLAM 建图

### 1. 启动机器人底盘和激光雷达

根据你的硬件启动底盘和激光驱动，确保以下话题有数据：

```bash
# 检查激光话题
ros2 topic echo /scan --once

# 检查里程计话题
ros2 topic echo /odom --once
```

### 2. 启动 SLAM 建图

```bash
ros2 launch slam_nav_pkg slam_mapping.launch.py
```

### 3. 启动键盘控制，手动驾驶

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

按 `i` 前进、`,` 后退、`j` 左转、`l` 右转、`k` 停止。

### 4. 打开 RViz 查看建图效果

```bash
rviz2
```

在 RViz 中配置：
- Fixed Frame: `map`
- 添加 `Map` 话题：`/map`
- 添加 `LaserScan` 话题：`/scan`
- 添加 `RobotModel`
- 添加 `TF`（可选）

### 5. 保存地图

建图完成后，保存地图：

```bash
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: '/home/你的用户名/ros2_ws/src/slam_nav_pkg/maps/lab_map'}"
```

> 把路径替换成你实际的 maps 目录路径。

## 第二步：导航

### 1. 修改纯定位参数中的地图路径

编辑 `config/mapper_params_localization.yaml`，把 `map_file_name` 改成你实际的地图路径：

```yaml
map_file_name: /home/你的用户名/ros2_ws/src/slam_nav_pkg/maps/lab_map.pgm
```

重新编译：
```bash
cd ~/ros2_ws
colcon build --packages-select slam_nav_pkg
source install/setup.bash
```

### 2. 启动导航

```bash
ros2 launch slam_nav_pkg navigation.launch.py
```

### 3. 打开 RViz

```bash
rviz2
```

配置：
- Fixed Frame: `map`
- 添加 `Map`（全局地图）
- 添加 `Map`（局部代价地图，话题 `/local_costmap/costmap`）
- 添加 `Map`（全局代价地图，话题 `/global_costmap/costmap`）
- 添加 `LaserScan`（话题 `/scan`）
- 添加 `Path`（话题 `/plan`）
- 添加 `RobotModel`
- 添加 `TF`（可选）

### 4. 设置初始位姿

在 RViz 工具栏点击 **"2D Pose Estimate"**，在地图上点击机器人当前位置并拖动设置朝向。

> 注意：我们用的是 slam_toolbox 纯定位模式，不是 AMCL。初始位姿通过 slam_toolbox 的服务设置，或者你可以在启动时让机器人从建图起点开始。

### 5. 设置导航目标

点击 **"2D Nav Goal"**，在地图上点击目标位置并拖动设置朝向。机器人会自动规划路径并导航过去。

## 针对桌腿场景的参数说明

### 建图优化参数（mapper_params_online_async.yaml）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `loop_detection_period` | 0.5 | 回环检测频率（秒），越频繁越容易发现回环 |
| `loop_match_minimum_chain_size` | 10 | 回环匹配最小特征链，降低可提高灵敏度 |
| `loop_search_space_size` | 30.0 | 回环搜索范围（米），增大更容易找回环 |
| `link_match_minimum_response_fine` | 0.45 | 帧间匹配置信度阈值，适当降低让匹配更灵活 |
| `scan_buffer_size` | 10 | 扫描缓冲帧数，增加可提高稳定性 |
| `minimum_travel_distance_m` | 0.1 | 最小移动距离（米）才处理新帧 |
| `minimum_travel_heading_rad` | 0.05 | 最小转动角度（弧度）才处理新帧 |

### 纯定位优化参数（mapper_params_localization.yaml）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `loop_detection_period` | 0.3 | 更频繁的局部回环检测，防止漂移 |
| `loop_match_minimum_chain_size` | 6 | 降低阈值，更容易匹配上 |
| `loop_search_space_size` | 15.0 | 局部搜索范围 |
| `link_match_minimum_response_fine` | 0.4 | 降低匹配置信度要求，更灵活 |

## 常见问题

### Q1: 建图时地图混叠/重影

1. 确保机器人移动速度不要太快（建议 < 0.3 m/s）
2. 转弯时慢一点
3. 绕圈走，让回环检测发挥作用
4. 可以增大 `loop_search_space_size` 和降低 `loop_match_minimum_response_coarse`

### Q2: 导航时机器人不动

1. 检查初始位姿是否设置正确
2. 检查 TF 树是否完整（`ros2 run tf2_tools view_frames`）
3. 检查 `/scan` 话题是否有数据
4. 检查 `map → odom → base_link` 的 TF 是否都在
5. 查看 Nav2 日志有没有报错

### Q3: slam_toolbox 纯定位模式怎么设初始位姿？

有几种方式：

**方式1：启动时从地图原点开始**
确保你启动导航时机器人实际位置和建图起点一致。

**方式2：用服务调用**
```bash
# 触发重新定位（需要提供大致初始位姿）
ros2 service call /slam_toolbox/deserialize_map slam_toolbox/srv/DeserializePoseGraph \
  "{filename: '', match_type: 0, initial_pose: {x: 0.0, y: 0.0, theta: 0.0}}"
```

**方式3：在 RViz 中用 2D Pose Estimate**
slam_toolbox 支持通过 `/initialpose` 话题接收初始位姿。

### Q4: 可以用 AMCL 吗？

可以，但我们推荐用 slam_toolbox 的纯定位模式，因为：
1. 它用和建图时相同的算法做定位，一致性更好
2. 它有局部回环检测，不容易漂移
3. 在相似特征多的场景（桌腿）下表现优于 AMCL

如果你一定要用 AMCL，把 `navigation.launch.py` 中的 slam_toolbox 节点替换成 AMCL 即可。

## GitHub 链接

| 项目 | 链接 |
|---|---|
| slam_toolbox | https://github.com/SteveMacenski/slam_toolbox |
| Navigation2 | https://github.com/ros-planning/navigation2 |
| Nav2 官方教程（SLAM+导航） | https://docs.nav2.org/tutorials/docs/navigation2_with_slam.html |
| Cartographer（备选方案） | https://github.com/ros2/cartographer_ros |

## 技术要点

- **建图**：slam_toolbox 异步模式，Ceres 求解器，强回环检测
- **定位**：slam_toolbox 纯定位模式（替代 AMCL），滚动窗口优化
- **规划**：Nav2 Navfn 全局规划器 + DWB 局部规划器
- **代价地图**：2D 代价地图，膨胀层半径 0.55m
- **机器人模型**：差分驱动，圆形机器人（半径 0.22m），请根据实际修改
