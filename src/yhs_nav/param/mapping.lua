--opyright 2016 The Cartographer Authors
--
-- Licensed under the Apache License, Version 2.0 (the "License");
-- you may not use this file except in compliance with the License.
-- You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
-- Unless required by applicable law or agreed to in writing, software
-- distributed under the License is distributed on an "AS IS" BASIS,
-- WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
-- See the License for the specific language governing permissions and
-- limitations under the License.

  -- map ──→ odom ──→ base_link ──→ laser_link
  --  ↑               ↑              ↑
  -- 发布位姿       底盘坐标系      激光雷达


include "map_builder.lua"
include "trajectory_builder.lua"
options = {
  map_builder = MAP_BUILDER,                 -- 地图构建器的默认配置表 用 2D还是3D SLAM、位姿图参数
  trajectory_builder = TRAJECTORY_BUILDER,   -- 轨迹构建器的默认配置表（激光数据处理、扫描匹配参数等
  map_frame = "map",                         -- Cartographer 发布的地图坐标系。建好的地图固定在这个坐标系下 
  tracking_frame = "imu_link",               -- 跟踪坐标系--用来做位姿预测的帧。IMU数据在这个坐标系下，Catographer用它推算“下一帧雷达大概在什么位置”
  published_frame = "base_link",             -- 发布的位姿对应的坐标系。Cartographer 发布的  /tf 是 map → base_link
  odom_frame = "odom",                       -- 里程计坐标系名
  provide_odom_frame = true,                 -- Cartgrapher 自己发布odom->map的TF，如果设置为false,需要外部提供odom TF
  publish_frame_projected_to_2d = false,     -- 不把位姿强制投影到 2D 平面。false =  保留真实的 3D 位姿
  use_odometry = true,                       -- 使用里程计数据。Cartographer 用轮速 odom 做位姿预测
  use_nav_sat = false,                       -- 不使用 GPS（室内场景，没 GPS 信号）
  use_landmarks = false,                     -- 不使用地标（landmark）辅助定位
  num_laser_scans = 0,                       -- 不使用 2D 激光 scan（因为用的是 3D 雷达输出的点云）
  num_multi_echo_laser_scans = 0,            -- 不使用多回波激光scan
  num_subdivisions_per_laser_scan = 1,       -- 每帧激光数据分成 1 段（不拆分）。值> 1 可以降低延迟但对齐精度下降
  num_point_clouds = 1,--0                   -- 使用 1 个点云作为输入。对应 sensors.yaml 中 RoboSense 发布的 /rslidar_points 
  lookup_transform_timeout_sec = 0.2,        -- 等待TF变换的超时时间，0.2秒内拿不到TF就放弃这帧。
  submap_publish_period_sec = 0.5,           -- 每 0.5 秒发布一次子图（submap）数据。用于Rviz 可视化 
  pose_publish_period_sec = 5e-3,            -- 5e-3 每5毫秒发布一次机器人位姿。200hz，非常高，用于实时的精确定位
  trajectory_publish_period_sec = 30e-3,     -- 30e-3 每30毫秒发布一次完整轨迹。约33hz
  rangefinder_sampling_ratio = 1,            -- 测距仪_采样_比率 雷达数据100% 使用，不降采样
  odometry_sampling_ratio = 1.0,             -- 里程计数据100% 使用
  fixed_frame_pose_sampling_ratio = 1.,      -- 固定帧位位姿全部使用
  imu_sampling_ratio = 1.,                   -- IMU数据100%使用
  landmarks_sampling_ratio = 0.5,            -- 地标数据只用50%（但是use_landmarks = flase ,实际不生效）
}

MAP_BUILDER.use_trajectory_builder_2d = true -- 使用 2D 轨迹构建器。 虽然雷达是 3D 的，但 Cartographer 把点云投影到 2D
                                             --做扫描匹配，用 2D 子图（不建 3D 体素地图），更快、更适合平面移动机器人。

--TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 2  --被注释掉了，使用默认值（1）。这行曾被考虑过——设为 2会用两帧雷达数据叠加，增加点云密度但增加延迟。

TRAJECTORY_BUILDER_2D.submaps.num_range_data = 60 -- 降低减少延迟 每个子图包含 60 帧雷达数据。 注释 降低减少延迟说明这是调优结果——值小一点可以减少延迟。
TRAJECTORY_BUILDER_2D.min_range = 0.5             -- 距雷达 0.5m 以内的点丢弃。太近的点可能是机器人自身、地面反射噪声
TRAJECTORY_BUILDER_2D.max_range = 50              -- 距雷达 50m 以内的点保留。超过 50m 的点信噪比太低，丢弃
TRAJECTORY_BUILDER_2D.min_z = 0.3 -- dxs 0.3 --0.3 -- Cartographer 做 2D SLAM，需要把 3D 点云压到平面上。只保留 高度在 0.3m ~ 1.5m之间的点
TRAJECTORY_BUILDER_2D.max_z = 1.5 -- dxs 1.5 --1.2 计算量显著增加
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 1.5 --dxs 5 当雷达某条射线没打中任何东西（比如打到天空、或者超过 50m 距离），Cartographer在这条射线方向上插入一个假想的障碍物，距离 = 1.5m
TRAJECTORY_BUILDER_2D.use_imu_data = true         -- 使用 IMU 数据。IMU 提供重力方向（用于点云投影）和角速度（用于位姿预测） 
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
                                                  -- 每一帧新的激光数据进来，Cartographer要做一件事：把这一帧的点云对齐到已有的地图上。也就是找到一个最优的 (Δx, Δy,Δθ)，
                                                  -- 让新帧的激光点和已有地图的障碍物尽量重合。
                                                  -- 相关性扫描匹配的原理是穷举。它在搜索窗口内按一个分辨率（比如1cm、1°）逐格尝试每个位姿，计算如果放在这个位姿上，激光点落在已有地图障碍物上
                                                  -- 的"得分"。得分最高的那个位姿就是初始匹配结果。
-- 体素滤波
TRAJECTORY_BUILDER_2D.voxel_filter_size = 0.1 --提高减少延迟  体素下采样滤波器的网格大小 = 0.1m。 把 10cm³ 内的所有点压缩成一个点。注释提高减少延迟——体素越大，点数越少，速度越快，但精度越低。
-- Ceres 是 Cartographer的非线性优化求解器。它把新一帧雷达数据对齐到已有子图上，最小化一个代价函数
-- 优化目标 = occupied_space_weight × "点落在已有障碍物上的得分"
--            + translation_weight × "平移了多少"
--            + rotation_weight × "旋转了多少"
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 10 --100 -- dxs 1  -- 当前帧的激光点落在已有地图障碍物上的权重。越大越要求"新帧和已有地图严格对齐"
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 1--1e-1 -- dxs 1e-1   -- 平移变化的正则化权重。阻止优化器把新帧平移得太远，相当于"相信 odom的平移量"
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 1 -- 旋转变化的正则化权重。阻止优化器把新帧旋转得太多，相当于"相信 odom的旋转量"

-- 概率网格
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.55 
  -- 命中的概率 = 0.55。 当一个激光点 hit 某个格子时，这个格子的"被占用概率"更新为
  -- 0.55。

  -- hit_probability = 0.55:

  --   0          0.5         0.55         1.0
  --   ├───────────┼───────────┼───────────┤
  --   空闲       未知         命中后      确定被占用

  --   0.55 略高于 0.5，意味着：
  --   "我看到了障碍物，但不太确定，先标记为 55% 的概率有障碍物"
  --   多次命中后会累积到接近 1.0


-- 运动滤波器 如果机器人的位姿变化太小，就跳过这一帧，不插入子图。避免静止时重复插入相同的点：
-- 运动滤波器规则：
--     旋转 < 1° 且 平移 < 0.2m → 跳过此帧，不插入子图
--     旋转 ≥ 1° 或 平移 ≥ 0.2m → 插入子图
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1) --0.2 旋转弧度超过1
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.2  -- 平移超过0.2m
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.1 --提高减少延迟 子图的栅格分辨率为 0.1m（10cm）。每个格子是 10cm × 10cm。

-- 位姿图（Pose Graph）是 Cartographer的后端全局优化部分，负责回环检测和全局位姿修正。
POSE_GRAPH.optimize_every_n_nodes = 5 --10 --降低减少延迟 优化频率，每插入5个节点就做一次全局优化
                                           --每插入 5 个节点就做一次全局优化。 注释 --10 --降低减少延迟 说明默认值是10，被调成 5 来加快优化频率。节点是子图之间的连接点——每 5
                                           --个子图节点做一次位姿图优化。值越小优化越频繁、漂移越少、但计算量越大。
-- 里程计权重（全局优化中）：在全局位姿图优化时，odom 作为约束边被加进去。这两个权重控制了信任 odom的程度
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1  -- odom 平移信息的"可信度"。越小 = 越不信任 更依赖激光匹配

POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1  -- odom 旋转信息的"可信度"

-- 回环检测
POSE_GRAPH.constraint_builder.min_score = 0.55 -- 回环检测的最低匹配分数。当前帧和之前帧的特征匹配得分>0.55才认为是一个回环，设太低会产生假回环（误把两个相似但不相关的地方关联起来，设置太高可能漏掉真回环）
POSE_GRAPH.constraint_builder.max_constraint_distance = 30 -- 回环检测的最大搜索距离（m）。只在当前位姿 30m范围内搜索回环候选。限制搜索范围减少计算量
POSE_GRAPH.constraint_builder.log_matches = false -- 不输出回环检测的详细日志

--POSE_GRAPH.max_num_final_iterations = 200  --200 --结束建图之后的优化迭代次数
--POSE_GRAPH.global_sampling_ratio = 0.003 --0.1    
--                                                      全局采样的比例。 被注释掉。在建图结束后的最终优化阶段，
--                                                      从所有节点中采样 0.3%来做全局匹配。这是一个极端低的值——在当前项目建图规模下效果不佳，所以被注释掉了（对比 localization.lua 里这个值是 0.3）。
--POSE_GRAPH.log_residual_histograms = false --true 不输出残差直方图日志
--POSE_GRAPH.global_constraint_search_after_n_seconds = 100000. --提高减少延迟(提高增大延迟。。)
                                                   -- 每 100000 秒才做一次全局约束搜索——实际上等于禁用运行时的全局回环检测。被注释掉了，说明当前使用默认值（更频繁的搜索）。

--dxs add--
--POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 50 --降低减少延迟

return options
