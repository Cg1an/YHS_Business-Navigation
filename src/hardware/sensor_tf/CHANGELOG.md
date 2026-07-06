# Changelog

All notable changes to the `sensor_tf` package are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and version numbers follow semantic versioning style.

## [1.0.0] - 2026-04-28 (muzs)

### Added

- Added the `sensor_tf_node` node for publishing sensor static transforms from ROS parameters.
- Added support for loading multiple sensor extrinsic configurations from the `sensors_tf` parameter.
- Added support for configuring independent `parent` and `child` frames for each sensor.
- Added support for two transform formats:
  - 6-element `tf` array: `[x, y, z, roll, pitch, yaw]`.
  - 7-element `tf` array: `[x, y, z, qx, qy, qz, qw]`.
- Added batched static transform publication through `tf2_ros::StaticTransformBroadcaster`.

### Changed

- Improved parameter parsing robustness:
  - Uses default zero `xyz+rpy` values when the `tf` array length is invalid.
  - Uses `0.0` as the default value when a `tf` array element is not numeric.
  - Uses `world` as the default parent frame when `parent` is not a string.
  - Uses the sensor name as the default child frame when `child` is not a string.
- Normalizes quaternion-based configurations to avoid publishing non-unit rotations.
- Falls back to identity rotation and prints a warning when a zero-length quaternion is provided.
