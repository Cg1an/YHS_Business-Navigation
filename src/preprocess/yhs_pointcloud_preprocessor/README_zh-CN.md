# YHS Pointcloud Preprocessor

## 功能概述

`yhs_pointcloud_preprocessor` 是一个点云预处理功能包。当前节点把多个预处理步骤串联在一个进程内完成，主处理链路为：

```
输入点云
  -> 运动畸变校正    distortion_corrector
  -> 多边形区域滤除  polygon_remover
  -> 离群点滤除     outlier_remover
  -> 输出点云
```

同时节点可以额外发布一行稀疏点云，用于 APP 可视化：

```
输入点云
  -> 运动畸变校正后点云，如果启用畸变校正
  -> 按 ring 和方位角稀疏化
  -> 一行点云输出
```

当前功能模块包括：

- **点云运动畸变校正**
  - 使用里程计 `nav_msgs/Odometry` 的线速度和 IMU `sensor_msgs/Imu` 的角速度
  - 读取每个点的 `timestamp` 字段，将扫描周期内较早采集的点补偿到扫描最晚时刻附近
  - 直接修改 `PointCloud2` 原始 buffer 中的 `x/y/z` 字段，并将每个点的 `timestamp` 写为 `0.0` 
  - 支持 TBB 并行和 AVX2/FMA SIMD 优化

- **多边形区域点云滤除**
  - 在 `base_frame` 中配置二维多边形区域
  - 每帧根据 TF 将多边形顶点变换到点云坐标系
  - 按 XY 多边形包含关系和 Z 范围删除点
  - 默认用于删除车体轮廓或自车区域点

- **离群点滤除**
  - 支持 `radius` 和 `grid` 两种模式
  - `radius` 模式执行三维半径邻居计数
  - `grid` 模式执行体素邻域占用判断
  - 直接操作 `PointCloud2`，保留原始字段，不做 PCL 点类型转换
  - 支持距离范围、XYZ ROI 范围和 TBB 并行

- **一行稀疏点云生成**
  - 从指定 `ring` 范围内筛选点
  - 按方位角分桶，最多生成 360 个稀疏点
  - 每个方位桶优先选择非地面候选点，否则选择 fallback 点
  - 输出仅包含 `xyz` 字段，并将 `z` 固定为配置值

## 目录结构

```
yhs_pointcloud_preprocessor/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── yhs_pointcloud_preprocessor.launch
├── include/
│   └── yhs_pointcloud_preprocessor/
│       ├── distortion_corrector.h
│       ├── one_row_cloud_publisher.h
│       ├── outlier_remover.h
│       └── polygon_remover.h
└── src/
    ├── yhs_pointcloud_preprocessor_node.cpp
    ├── distortion_corrector/
    │   └── distortion_corrector.cpp
    ├── one_row_cloud_publisher/
    │   └── one_row_cloud_publisher.cpp
    ├── outlier_remover/
    │   └── outlier_remover.cpp
    └── polygon_remover/
        └── polygon_remover.cpp
```

## 依赖

- Ubuntu 16/18/20
- ROS Kinetic/Melodic/Noetic
- PCL
- TBB

## 话题说明

输入：

| 默认话题                | 消息类型                    | 说明                          |
| ---------------------- | ------------------------- | ----------------------------- |
| `/rslidar_points_init` | `sensor_msgs/PointCloud2` | 原始输入点云                    |
| `/odom`                | `nav_msgs/Odometry`       | 提供线速度 `twist.twist.linear` |
| `/imu_data`            | `sensor_msgs/Imu`         | 提供角速度 `angular_velocity`   |

输出：

| 默认话题                   | 消息类型                    | 说明        |
| ------------------------- | ------------------------- | ---------- |
| `/rslidar_points`         | `sensor_msgs/PointCloud2` | 主输出点云   |
| `/rslidar_points_one_row` | `sensor_msgs/PointCloud2` | 一行稀疏点云 |

## 参数说明

**根参数：**

| 参数                           | 类型   | 默认值                  | 说明                                                                        |
| ----------------------------- | ------ |-------------------------- | --------------------------------------------------------------------------- |
| `enable_distortion_corrector` | bool   | `true`                    | 是否启用点云运动畸变校正。                                                      |
| `enable_polygon_remover`      | bool   | `true`                    | 是否启用多边形区域滤除。                                                        |
| `enable_outlier_remover`      | bool   | `true`                    | 是否启用离群点滤除。当前 YAML 配置为关闭。                                        |
| `enable_one_row_cloud`        | bool   | `true`                    | 是否发布一行稀疏点云。未设置时按源码默认启用。                                      |
| `input_points_topic`          | string | `/rslidar_points_init`    | 节点实际订阅的输入点云话题。                                                     |
| `output_points_topic`         | string | `/rslidar_points`         | 节点实际发布的主输出点云话题。                                                   |
| `one_row_output_topic`        | string | `/rslidar_points_one_row` | 一行稀疏点云输出话题。                                                          |
| `one_row_ring_min`            | int    | `12`                      | 一行点云使用的最小 ring。小于 0 时会被修正为 0。                                   |
| `one_row_ring_max`            | int    | `36`                      | 一行点云使用的最大 ring。小于 `one_row_ring_min` 时会被修正为 `one_row_ring_min`。 |
| `one_row_fixed_z`             | float  | `0.2`                     | 一行点云输出点的固定 z 值。                                                     |

**distortion_corrector 参数：**

| 参数                           | 类型   | 默认值                  | 说明                                                 |
| ----------------------------- | ------ | ---------------------- | -------------------------------------------------- |
| `base_frame`                  | string | `base_link`            | 里程计线速度所在车体坐标系。用于将线速度旋转到点云坐标系。   |
| `imu_frame`                   | string | `imu_link`             | IMU 坐标系。用于将角速度旋转到点云坐标系。                |
| `input_odom_topic`            | string | `/odom`                | 节点订阅的里程计话题。                                  |
| `input_imu_topic`             | string | `/imu_data`            | 节点订阅的 IMU 话题。                                  |
| `queue_window_sec`            | double | `1.0`                  | odom/imu 缓存队列保留时间窗口。                         |
| `use_fixed_lidar_tf_cache`    | bool   | `true`                 | 是否缓存雷达到车体/IMU 的固定 TF。                       |
| `timestamp_is_relative`       | bool   | `false`                | 点云每点 `timestamp` 是否为相对点云 header stamp 的偏移。 |

**polygon_remover 参数：**

| 参数                   | 类型     | 默认值                                           | 说明                                         |
| --------------------- | -------- | -------------------------------------------------- | -------------------------------------------- |
| `base_frame`          | string   | `base_link`                                        | 多边形顶点所在坐标系。                           |
| `min_z`               | double   | `-inf`                                             | 参与多边形滤除的最小 z。                         |
| `max_z`               | double   | `inf`                                              | 参与多边形滤除的最大 z。                         |
| `invert`              | bool     | `false`                                            | false 删除多边形内部点；true 删除多边形外部点。    |
| `polygon_vertices`    | double[] | `[0.5, 0.28, 0.5, -0.28, -0.5, -0.28, -0.5, 0.28]` | 多边形顶点数组，格式为 `[x1, y1, x2, y2, ...]`。 |

**outlier_remover 参数：**

| 参数                   | 类型   | 默认值        | 说明                                                                   |
| --------------------- | ------ | --------------- | --------------------------------------------------------------------- |
| `mode`                | string | `radius`        | 离群点模式。支持 `radius` 和 `grid`。非法值会重置为 `radius`。               |
| `search_radius`       | double | `0.35`          | `radius` 模式半径邻域搜索半径，单位 m。也作为 `grid_size` 非法时的 fallback。 |
| `min_neighbors`       | int    | `3`             | `radius` 模式中保留点所需的最小半径内邻居数。设为 0 时所有参与判断的点都保留。    |
| `grid_size`           | double | `search_radius` | `grid` 模式体素边长，单位 m。                                             |
| `min_neighbor_grids`  | int    | `1`             | `grid` 模式中保留某个 cell 所需的邻近占用 cell 数量。                       |
| `min_points_per_grid` | int    | `1`             | `grid` 模式中一个 cell 被视为有效占用所需的最小点数。                        |
| `remove_non_finite`   | bool   | `true`          | 是否删除 `x/y/z` 非有限值点。false 时非有限点直接保留。                      |
| `use_tbb`             | bool   | `true`          | 是否启用 TBB 并行。仅在编译时找到 TBB 时有效。                              |
| `tbb_min_points`      | int    | `8000`          | 参与离群点判断的点数达到该阈值才启用 TBB，避免小点云调度开销。                  |
| `min_filter_range`    | double | `0.0`           | 距离原点小于该值的点直接保留，不参与离群点判断。`<=0` 表示不启用最小距离限制。     |
| `max_filter_range`    | double | `0.0`           | 距离原点大于该值的点直接保留，不参与离群点判断。`<=0` 表示不启用最大距离限制。     |
| `filter_min_x`        | double | `-inf`          | ROI 最小 x。ROI 外点直接保留，不参与离群点判断。                             |
| `filter_max_x`        | double | `inf`           | ROI 最大 x。                                                            |
| `filter_min_y`        | double | `-inf`          | ROI 最小 y。                                                            |
| `filter_max_y`        | double | `inf`           | ROI 最大 y。                                                            |
| `filter_min_z`        | double | `-inf`          | ROI 最小 z。                                                            |
| `filter_max_z`        | double | `inf`           | ROI 最大 z。                                                            |

**示例参数：**

```yaml
yhs_pointcloud_preprocessor:

  enable_distortion_corrector: true
  enable_polygon_remover: true
  enable_outlier_remover: false
  enable_one_row_cloud: true
  input_points_topic: /rslidar_points_init
  output_points_topic: /rslidar_points
  one_row_output_topic: /rslidar_points_one_row
  one_row_ring_min: 12
  one_row_ring_max: 36
  one_row_fixed_z: 0.2

  distortion_corrector:
    base_frame: base_link
    imu_frame: fake_imu_link
    input_odom_topic: /odom
    input_imu_topic: /rslidar_imu
    queue_window_sec: 1.0
    use_fixed_lidar_tf_cache: true
    timestamp_is_relative: false

  polygon_remover:
    base_frame: base_link
    min_z: -1.0e3
    max_z: 1.0e3
    invert: false
    polygon_vertices: [0.5, 0.28, 0.5, -0.28, -0.5, -0.28, -0.5, 0.28]

  outlier_remover:
    mode: grid
    search_radius: 0.3
    min_neighbors: 3
    grid_size: 0.3
    min_neighbor_grids: 1
    min_points_per_grid: 1
    remove_non_finite: true
    use_tbb: true
    tbb_min_points: 8000
    min_filter_range: 0.0
    max_filter_range: 50.0
    filter_min_x: -1.0e308
    filter_max_x: 1.0e308
    filter_min_y: -1.0e308
    filter_max_y: 1.0e308
    filter_min_z: -1.0e308
    filter_max_z: 1.0e308
```
