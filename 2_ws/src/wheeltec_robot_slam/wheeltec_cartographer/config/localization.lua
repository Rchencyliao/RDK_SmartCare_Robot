-- Cartographer 纯定位模式配置
-- 用法: 先建好地图保存 .pbstream，再用此配置启动
-- ros2 launch wheeltec_cartographer cartographer.launch.py configuration_basename:=localization.lua

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
    map_builder = MAP_BUILDER,
    trajectory_builder = TRAJECTORY_BUILDER,
    map_frame = "map",
    tracking_frame = "base_footprint",
    published_frame = "base_footprint",
    odom_frame = "odom_combined",
    provide_odom_frame = false,
    publish_frame_projected_to_2d = true,
    use_odometry = true,
    use_nav_sat = false,
    use_landmarks = false,
    num_laser_scans = 1,
    num_multi_echo_laser_scans = 0,
    num_subdivisions_per_laser_scan = 1,
    num_point_clouds = 0,
    lookup_transform_timeout_sec = 0.2,
    submap_publish_period_sec = 0.3,
    pose_publish_period_sec = 5e-3,
    trajectory_publish_period_sec = 30e-3,
    rangefinder_sampling_ratio = 1.,
    odometry_sampling_ratio = 0.1,
    fixed_frame_pose_sampling_ratio = 1.,
    imu_sampling_ratio = 1.,
    landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- 定位模式下关键参数
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 5.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 1e2
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 20

-- 定位模式：不增新submap，只匹配已有submap
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 45
MAP_BUILDER.num_background_threads = 6

-- 回环 & 全局定位 — 激进搜索，确保从不准确的初始位姿也能找回位置
POSE_GRAPH.constraint_builder.min_score = 0.50           -- 放宽匹配，允许更多候选
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.55  -- 全局定位阈值放低
POSE_GRAPH.global_sampling_ratio = 0.01                  -- 全局定位搜索频率升高（默认10倍）
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3       -- 正常回环搜索频率

POSE_GRAPH.optimize_every_n_nodes = 90                   -- 减频优化（默认值）

POSE_GRAPH.optimization_problem.odometry_translation_weight = 1000

-- 定位模式不增新轨迹/子图
POSE_GRAPH.overlapping_submaps_trimmer_2d = nil

return options
