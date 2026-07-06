#include "yhs_pointcloud_preprocessor/one_row_cloud_publisher.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include <sensor_msgs/PointField.h>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace yhs_pointcloud_preprocessor {
namespace {

struct CloudFieldOffsets {
  int x{-1};
  int y{-1};
  int z{-1};
  int ring{-1};
  int ring_datatype{-1};
};

struct SparsePoint {
  float x;
  float y;
  float z;
};

struct BinState {
  bool has_valid_point{false};
  float min_z{std::numeric_limits<float>::infinity()};
  const SparsePoint * best_non_ground{nullptr};
  float best_non_ground_planar_sq{-1.0f};
  float best_non_ground_z{-std::numeric_limits<float>::infinity()};
  const SparsePoint * fallback_point{nullptr};
  float fallback_z{-std::numeric_limits<float>::infinity()};
  float fallback_planar_sq{-1.0f};
};

bool findCloudFields(const sensor_msgs::PointCloud2 & cloud, CloudFieldOffsets & fields)
{
  for (const auto & field : cloud.fields) {
    if (field.name == "x") {
      fields.x = static_cast<int>(field.offset);
    } else if (field.name == "y") {
      fields.y = static_cast<int>(field.offset);
    } else if (field.name == "z") {
      fields.z = static_cast<int>(field.offset);
    } else if (field.name == "ring") {
      fields.ring = static_cast<int>(field.offset);
      fields.ring_datatype = field.datatype;
    }
  }

  return fields.x >= 0 && fields.y >= 0 && fields.z >= 0;
}

bool readRing(const uint8_t * point_ptr, const CloudFieldOffsets & fields, uint16_t & ring)
{
  if (fields.ring < 0) {
    return false;
  }

  switch (fields.ring_datatype) {
    case sensor_msgs::PointField::UINT8: {
      uint8_t value = 0;
      std::memcpy(&value, point_ptr + fields.ring, sizeof(value));
      ring = value;
      return true;
    }
    case sensor_msgs::PointField::INT8: {
      int8_t value = 0;
      std::memcpy(&value, point_ptr + fields.ring, sizeof(value));
      ring = static_cast<uint16_t>(std::max<int>(0, value));
      return true;
    }
    case sensor_msgs::PointField::UINT16: {
      uint16_t value = 0;
      std::memcpy(&value, point_ptr + fields.ring, sizeof(value));
      ring = value;
      return true;
    }
    case sensor_msgs::PointField::INT16: {
      int16_t value = 0;
      std::memcpy(&value, point_ptr + fields.ring, sizeof(value));
      ring = static_cast<uint16_t>(std::max<int>(0, value));
      return true;
    }
    case sensor_msgs::PointField::UINT32: {
      uint32_t value = 0;
      std::memcpy(&value, point_ptr + fields.ring, sizeof(value));
      ring = static_cast<uint16_t>(std::min<uint32_t>(value, std::numeric_limits<uint16_t>::max()));
      return true;
    }
    case sensor_msgs::PointField::INT32: {
      int32_t value = 0;
      std::memcpy(&value, point_ptr + fields.ring, sizeof(value));
      ring = static_cast<uint16_t>(
        std::max<int32_t>(0, std::min<int32_t>(value, std::numeric_limits<uint16_t>::max())));
      return true;
    }
    default:
      return false;
  }
}

}  // namespace

OneRowCloudPublisher::OneRowCloudPublisher(ros::NodeHandle & nh, ros::NodeHandle & pnh)
: nh_(nh), pnh_(pnh)
{
  pnh_.param<std::string>("one_row_output_topic", output_topic_, std::string("/rslidar_points_one_row"));
  pnh_.param("one_row_ring_min", ring_min_, 12);
  pnh_.param("one_row_ring_max", ring_max_, 36);
  pnh_.param("one_row_fixed_z", fixed_z_, 0.2f);

  ring_min_ = std::max(0, ring_min_);
  ring_max_ = std::max(ring_min_, ring_max_);

  pub_points_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 10);
}

bool OneRowCloudPublisher::publishCloud(const sensor_msgs::PointCloud2 & input)
{
  sensor_msgs::PointCloud2 output;
  if (!buildCloud(input, output)) {
    return false;
  }

  pub_points_.publish(output);
  return true;
}

bool OneRowCloudPublisher::buildCloud(const sensor_msgs::PointCloud2 & input, sensor_msgs::PointCloud2 & output) const
{
  output.header = input.header;
  output.fields.clear();
  output.data.clear();
  output.height = 1;
  output.width = 0;
  output.is_bigendian = input.is_bigendian;
  output.is_dense = false;
  output.point_step = 0;
  output.row_step = 0;

  const std::size_t point_count = static_cast<std::size_t>(input.width) * static_cast<std::size_t>(input.height);
  if (point_count == 0 || input.data.empty()) {
    return true;
  }

  CloudFieldOffsets fields;
  if (!findCloudFields(input, fields)) {
    ROS_WARN_THROTTLE(1.0, "One-row cloud generation skipped: x/y/z fields not found.");
    return false;
  }

  if (fields.ring < 0) {
    ROS_WARN_THROTTLE(1.0, "One-row cloud generation skipped: ring field not found in undistorted cloud.");
    return false;
  }

  const float min_range = 0.2f;
  const float min_range_sq = min_range * min_range;
  const float ground_margin = 0.18f;
  const float two_pi = static_cast<float>(2.0 * M_PI);
  const std::size_t bin_count = std::min<std::size_t>(360, point_count);
  if (bin_count == 0) {
    return true;
  }

  std::vector<SparsePoint> candidates;
  candidates.reserve(point_count);
  const uint8_t * raw = input.data.data();

  for (std::size_t idx = 0; idx < point_count; ++idx) {
    const uint8_t * point_ptr = raw + idx * input.point_step;
    uint16_t ring = 0;
    if (!readRing(point_ptr, fields, ring)) {
      ROS_WARN_THROTTLE(1.0, "One-row cloud generation skipped: unsupported ring datatype.");
      return false;
    }
    if (ring < static_cast<uint16_t>(ring_min_) || ring > static_cast<uint16_t>(ring_max_)) {
      continue;
    }

    SparsePoint point{};
    std::memcpy(&point.x, point_ptr + fields.x, sizeof(float));
    std::memcpy(&point.y, point_ptr + fields.y, sizeof(float));
    std::memcpy(&point.z, point_ptr + fields.z, sizeof(float));

    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    const float planar_sq = point.x * point.x + point.y * point.y;
    const float range_sq = planar_sq + point.z * point.z;
    if (range_sq <= min_range_sq) {
      continue;
    }

    candidates.push_back(point);
  }

  if (candidates.empty()) {
    return true;
  }

  std::vector<BinState> bins(bin_count);
  auto getBinIndex = [bin_count, two_pi](float x, float y) -> std::size_t {
    float angle = std::atan2(y, x);
    if (angle < 0.0f) {
      angle += two_pi;
    }
    const std::size_t index = static_cast<std::size_t>(angle / two_pi * static_cast<float>(bin_count));
    return (index < bin_count) ? index : (bin_count - 1);
  };

  for (const auto & point : candidates) {
    const float planar_sq = point.x * point.x + point.y * point.y;
    BinState & bin = bins[getBinIndex(point.x, point.y)];
    bin.has_valid_point = true;
    if (point.z < bin.min_z) {
      bin.min_z = point.z;
    }
    if ((point.z > bin.fallback_z) || ((point.z == bin.fallback_z) && (planar_sq > bin.fallback_planar_sq))) {
      bin.fallback_point = &point;
      bin.fallback_z = point.z;
      bin.fallback_planar_sq = planar_sq;
    }
  }

  for (const auto & point : candidates) {
    const float planar_sq = point.x * point.x + point.y * point.y;
    BinState & bin = bins[getBinIndex(point.x, point.y)];
    if (!bin.has_valid_point || point.z <= bin.min_z + ground_margin) {
      continue;
    }
    if ((planar_sq > bin.best_non_ground_planar_sq) ||
        ((planar_sq == bin.best_non_ground_planar_sq) && (point.z > bin.best_non_ground_z))) {
      bin.best_non_ground = &point;
      bin.best_non_ground_planar_sq = planar_sq;
      bin.best_non_ground_z = point.z;
    }
  }

  std::vector<const SparsePoint *> selected_points;
  selected_points.reserve(bin_count);
  for (const auto & bin : bins) {
    if (bin.best_non_ground != nullptr) {
      selected_points.push_back(bin.best_non_ground);
    } else if (bin.fallback_point != nullptr) {
      selected_points.push_back(bin.fallback_point);
    }
  }

  sensor_msgs::PointCloud2Modifier modifier(output);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(selected_points.size());
  output.header = input.header;
  output.height = 1;
  output.width = selected_points.size();
  output.is_bigendian = input.is_bigendian;
  output.is_dense = !selected_points.empty();
  output.row_step = output.width * output.point_step;

  sensor_msgs::PointCloud2Iterator<float> iter_x(output, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(output, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(output, "z");
  for (const SparsePoint * point : selected_points) {
    *iter_x = point->x;
    *iter_y = point->y;
    *iter_z = fixed_z_;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  return true;
}

}  // namespace yhs_pointcloud_preprocessor
