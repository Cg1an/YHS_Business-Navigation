# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html) as far as the ROS package versioning allows.

## [Unreleased]

### Added

- Added support for filtering point clouds based on multiple specific angular ranges.

## [1.0.0] - 2026-04-28 (muzs)

### Added

- Added the `yhs_pointcloud_preprocessor` ROS node for chaining point cloud preprocessing stages in one process.
- Added motion distortion correction for `sensor_msgs/PointCloud2` using `nav_msgs/Odometry` linear velocity, `sensor_msgs/Imu` angular velocity, per-point `timestamp`, and TF transforms.
- Added polygon-region filtering for removing points inside or outside a configured 2D polygon in `base_frame`, with optional Z-range limits.
- Added outlier filtering as an independent module with two selectable modes:
  - `radius`: true 3D radius-neighbor counting.
  - `grid`: voxel-neighborhood occupancy filtering.
- Added optional outlier filtering controls for non-finite points, distance range limits, and XYZ ROI limits.
- Added sparse one-row point cloud publishing for APP visualization, selecting points by `ring` range and azimuth bins.
- Added configurable input/output topics:
  - `input_points_topic`
  - `output_points_topic`
  - `one_row_output_topic`
  - `input_odom_topic`
  - `input_imu_topic`
- Added runtime enable switches for major processing stages:
  - `enable_distortion_corrector`
  - `enable_polygon_remover`
  - `enable_outlier_remover`
  - `enable_one_row_cloud`
- Added TBB-accelerated paths for motion distortion correction and outlier filtering when TBB is available at build time.
- Added AVX2/FMA optimization for the distortion correction numeric path on supported x86 platforms.
- Added Chinese and English README files describing package functionality, topics, parameters, and example YAML configuration.

### Changed

- Refactored the one-row sparse point cloud logic from the main node into the `OneRowCloudPublisher` submodule.
- Refactored outlier filtering into the `OutlierRemover` submodule and linked it as the `yhs_outlier_remover` library target.
- Kept the main node focused on orchestration: subscribing inputs, invoking enabled modules, publishing outputs, and reporting stage timings.
- Optimized outlier filtering by replacing PCL/KdTree-style processing with a custom hash-grid implementation over direct `PointCloud2` buffer access.
- Optimized `radius` mode neighbor-cell search order to check the current cell first, then face neighbors, edge neighbors, and corner neighbors.
- Optimized outlier output copying by using fast pass-through for unchanged clouds and compacting kept point ranges when points are removed.
- Made `grid` outlier mode available as a lower-cost alternative to `radius` mode.
- Preserved original point fields in polygon and outlier filtered outputs while compacting filtered clouds to `height = 1`.

### Fixed

- Validated `x/y/z` datatype as `FLOAT32` in the outlier filtering module before direct buffer reads.
- Added parameter validation and fallback handling for invalid outlier settings such as negative neighbor counts, invalid search radius, invalid grid size, and inverted ROI bounds.
- Guarded TBB usage in the outlier module so `use_tbb=true` falls back safely when the package is built without TBB support.
