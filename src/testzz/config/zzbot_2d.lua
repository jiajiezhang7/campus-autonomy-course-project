include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  -- base_link改为odom,发布map到odom之间的位姿态
  -- 注意：如果把published_frame改为odom，则cartographer则会发布map->odom的tf
  --      而我这里改为了base_link目的是为了让cartographer直接发布map->base_link的tf
  published_frame = "odom",
  odom_frame = "odom",
  -- true改为false
  -- Note：这里的意思是：是否提供里程计的tf树
  provide_odom_frame = false,
  -- false改为true，仅发布2D位资
  publish_frame_projected_to_2d = true,
  -- false改为true，使用里程计数据
  -- Note：这里的意思是：是否使用oodm话题数据
  use_odometry = true,  --- 改回true了
  use_nav_sat = false,
  use_landmarks = false,
  -- 0改为1,使用一个雷达
  num_laser_scans = 1,
  -- 1改为0，不使用多波雷达
  num_multi_echo_laser_scans = 0,
  -- 10改为1，1/1=1等于不分割
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 0.1, -- yongqi 因为odom不准，降低其使用频率
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}


-- false改为true，启动2D SLAM
MAP_BUILDER.use_trajectory_builder_2d = true

-- 0改成0.10,比机器人半径小的都忽略
TRAJECTORY_BUILDER_2D.min_range = 0.3
-- 30改成3.5,限制在雷达最大扫描范围内，越小一般越精确些
TRAJECTORY_BUILDER_2D.max_range = 8. -- 10
-- 5改成3,传感器数据超出有效范围最大值
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 1.
-- true改成false,不使用IMU数据，大家可以开启，然后对比下效果
TRAJECTORY_BUILDER_2D.use_imu_data = false
-- false改成true,使用实时回环检测来进行前端的扫描匹配(因为卡所以改)
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- 1.0改成0.1,提高对运动的敏感度
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)

-- -- 设置激光扫描的frame ID
-- TRAJECTORY_BUILDER_2D.laser_frame = "hesai_lidar"


-- -- 6.06 Jiajie-GPT: 调整里程计数据的置信度
-- TRAJECTORY_BUILDER_2D.trajectory_builder.trajectory_builder_2d.odometry_translation_weight = 0.5 -- 默认1.0，降低此值以减少对里程计的信任
-- TRAJECTORY_BUILDER_2D.trajectory_builder.trajectory_builder_2d.odometry_rotation_weight = 0.5 -- 默认1.0，降低此值以减少对里程计的信任


-- 0.55改成0.65,Fast csm的最低分数，高于此分数才进行优化。 （6.05 Important）
POSE_GRAPH.constraint_builder.min_score = 0.4
--0.6改成0.7,全局定位最小分数，低于此分数则认为目前全局定位不准确
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

-- 设置0可关闭全局SLAM
-- POSE_GRAPH.optimize_every_n_nodes = 0
-- 调整以下参数以提高建图质量

-- 调整传感器的噪声模型
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.9  -- 默认0.9，减小此值以提高分辨率
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 150 -- 默认150，增加此值以减少噪声
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 100  -- 默认100，减小此值以减少远距离噪声

-- 调整扫描匹配参数
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 20.  -- 默认20，调整以改变对占用空间的权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.  -- 默认10
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.  -- 默认40

-- 调整运动滤波器以减少噪声
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.2  -- 默认0.2，减小此值以增加灵敏度
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 5 -- 默认5，减小此值以更频繁地进行更新

-- 优化的频率
POSE_GRAPH.optimize_every_n_nodes = 35 -- 默认90，可以根据需要调整

-- 根据第一台车加入的参数：
POSE_GRAPH.optimization_problem.huber_scale = 1e2
POSE_GRAPH.constraint_builder.min_score = 0.65
return options