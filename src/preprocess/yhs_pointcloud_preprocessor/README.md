# YHS Pointcloud Preprocessor

## Overview

`yhs_pointcloud_preprocessor` is a point cloud preprocessing package. The current node chains multiple preprocessing stages in a single process. The main processing pipeline is:

```text
Input point cloud
  -> Motion distortion correction  distortion_corrector
  -> Polygon region filtering      polygon_remover
  -> Outlier filtering             outlier_remover
  -> Output point cloud
```

The node can also publish an additional sparse one-row point cloud for APP visualization:

```text
Input point cloud
  -> Motion-corrected point cloud, if distortion correction is enabled
  -> Sparsify by ring and azimuth
  -> One-row point cloud output
```

Current functional modules include:

- **Point cloud motion distortion correction**
  - Uses the linear velocity from `nav_msgs/Odometry` and the angular velocity from `sensor_msgs/Imu`.
  - Reads the `timestamp` field of each point and compensates points acquired earlier in the scan period to a time close to the latest point in the scan.
  - Directly modifies the `x/y/z` fields in the raw `PointCloud2` buffer and writes each point's `timestamp` field as `0.0`.
  - Supports TBB parallelization and AVX2/FMA SIMD optimization.

- **Polygon region point cloud filtering**
  - Configures a 2D polygon region in `base_frame`.
  - Transforms polygon vertices into the point cloud frame using TF for each frame.
  - Removes points according to the XY polygon containment result and the Z range.
  - Intended by default for removing vehicle outline points or ego-vehicle region points.

- **Outlier filtering**
  - Supports two modes: `radius` and `grid`.
  - `radius` mode performs 3D radius neighbor counting.
  - `grid` mode performs voxel-neighborhood occupancy checks.
  - Operates directly on `PointCloud2`, preserves original fields, and does not convert to PCL point types.
  - Supports distance range filtering, XYZ ROI filtering, and TBB parallelization.

- **One-row sparse point cloud generation**
  - Selects points from a configured `ring` range.
  - Bins points by azimuth and generates up to 360 sparse points.
  - Each azimuth bin prefers a non-ground candidate point; otherwise it uses a fallback point.
  - The output contains only `xyz` fields, and `z` is fixed to the configured value.

## Directory Structure

```text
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

## Dependencies

- Ubuntu 16/18/20
- ROS Kinetic/Melodic/Noetic
- PCL
- TBB

## Topics

Inputs:

| Default topic | Message type | Description |
| ------------- | ------------ | ----------- |
| `/rslidar_points_init` | `sensor_msgs/PointCloud2` | Raw input point cloud |
| `/odom` | `nav_msgs/Odometry` | Provides linear velocity from `twist.twist.linear` |
| `/imu_data` | `sensor_msgs/Imu` | Provides angular velocity from `angular_velocity` |

Outputs:

| Default topic | Message type | Description |
| ------------- | ------------ | ----------- |
| `/rslidar_points` | `sensor_msgs/PointCloud2` | Main output point cloud |
| `/rslidar_points_one_row` | `sensor_msgs/PointCloud2` | One-row sparse point cloud |

## Parameters

**Root parameters:**

| Parameter | Type | Default value | Description |
| --------- | ---- | ------------- | ----------- |
| `enable_distortion_corrector` | bool | `true` | Enables point cloud motion distortion correction. |
| `enable_polygon_remover` | bool | `true` | Enables polygon region filtering. |
| `enable_outlier_remover` | bool | `true` | Enables outlier filtering. It is disabled in the current YAML configuration. |
| `enable_one_row_cloud` | bool | `true` | Enables publishing of the one-row sparse point cloud. If unset, the source default enables it. |
| `input_points_topic` | string | `/rslidar_points_init` | Actual input point cloud topic subscribed by the node. |
| `output_points_topic` | string | `/rslidar_points` | Actual main output point cloud topic published by the node. |
| `one_row_output_topic` | string | `/rslidar_points_one_row` | Output topic for the one-row sparse point cloud. |
| `one_row_ring_min` | int | `12` | Minimum ring used for the one-row point cloud. Values below 0 are corrected to 0. |
| `one_row_ring_max` | int | `36` | Maximum ring used for the one-row point cloud. If it is smaller than `one_row_ring_min`, it is corrected to `one_row_ring_min`. |
| `one_row_fixed_z` | float | `0.2` | Fixed z value for output points in the one-row point cloud. |

**distortion_corrector parameters:**

| Parameter | Type | Default value | Description |
| --------- | ---- | ------------- | ----------- |
| `base_frame` | string | `base_link` | Vehicle body frame where odometry linear velocity is expressed. Used to rotate linear velocity into the point cloud frame. |
| `imu_frame` | string | `imu_link` | IMU frame. Used to rotate angular velocity into the point cloud frame. |
| `input_odom_topic` | string | `/odom` | Odometry topic subscribed by the node. |
| `input_imu_topic` | string | `/imu_data` | IMU topic subscribed by the node. |
| `queue_window_sec` | double | `1.0` | Retention time window for odom/imu cache queues. |
| `use_fixed_lidar_tf_cache` | bool | `true` | Whether to cache the fixed TF between lidar and vehicle body/IMU. |
| `timestamp_is_relative` | bool | `false` | Whether each point's `timestamp` is an offset relative to the point cloud header stamp. |

**polygon_remover parameters:**

| Parameter | Type | Source default value | Description |
| --------- | ---- | -------------------- | ----------- |
| `base_frame` | string | `base_link` | Coordinate frame where polygon vertices are defined. |
| `min_z` | double | `-inf` | Minimum z value that participates in polygon filtering. |
| `max_z` | double | `inf` | Maximum z value that participates in polygon filtering. |
| `invert` | bool | `false` | `false` removes points inside the polygon; `true` removes points outside the polygon. |
| `polygon_vertices` | double[] | `[0.5, 0.28, 0.5, -0.28, -0.5, -0.28, -0.5, 0.28]` | Polygon vertex array in the format `[x1, y1, x2, y2, ...]`. |

**outlier_remover parameters:**

| Parameter | Type | Source default value | Description |
| --------- | ---- | -------------------- | ----------- |
| `mode` | string | `radius` | Outlier filtering mode. Supports `radius` and `grid`. Invalid values are reset to `radius`. |
| `search_radius` | double | `0.35` | Radius-search distance in `radius` mode, in meters. Also used as the fallback when `grid_size` is invalid. |
| `min_neighbors` | int | `3` | Minimum number of neighbors inside the radius required to keep a point in `radius` mode. If set to 0, all participating points are kept. |
| `grid_size` | double | `search_radius` | Voxel size in `grid` mode, in meters. |
| `min_neighbor_grids` | int | `1` | Number of neighboring occupied cells required to keep a cell in `grid` mode. |
| `min_points_per_grid` | int | `1` | Minimum number of points required for a cell to be considered valid/occupied in `grid` mode. |
| `remove_non_finite` | bool | `true` | Whether to remove points with non-finite `x/y/z`. If false, non-finite points are kept directly. |
| `use_tbb` | bool | `true` | Whether to enable TBB parallelization. Effective only when TBB is found at build time. |
| `tbb_min_points` | int | `8000` | TBB is enabled only when the number of points participating in outlier filtering reaches this threshold, avoiding scheduling overhead for small point clouds. |
| `min_filter_range` | double | `0.0` | Points closer than this distance to the origin are kept directly and do not participate in outlier filtering. `<=0` disables the minimum range limit. |
| `max_filter_range` | double | `0.0` | Points farther than this distance from the origin are kept directly and do not participate in outlier filtering. `<=0` disables the maximum range limit. |
| `filter_min_x` | double | `-inf` | Minimum x of the ROI. Points outside the ROI are kept directly and do not participate in outlier filtering. |
| `filter_max_x` | double | `inf` | Maximum x of the ROI. |
| `filter_min_y` | double | `-inf` | Minimum y of the ROI. |
| `filter_max_y` | double | `inf` | Maximum y of the ROI. |
| `filter_min_z` | double | `-inf` | Minimum z of the ROI. |
| `filter_max_z` | double | `inf` | Maximum z of the ROI. |

**Example parameters:**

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
