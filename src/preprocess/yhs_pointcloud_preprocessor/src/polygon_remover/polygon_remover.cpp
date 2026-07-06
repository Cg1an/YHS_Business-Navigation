#include "yhs_pointcloud_preprocessor/polygon_remover.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace yhs_pointcloud_preprocessor {

PolygonRemover::PolygonRemover(ros::NodeHandle & nh, ros::NodeHandle & pnh)
: nh_(nh), pnh_(pnh), tf_listener_(tf_buffer_)
{
  pnh_.param<std::string>("base_frame", base_frame_, std::string("base_link"));
  pnh_.param("min_z", min_z_, -std::numeric_limits<double>::infinity());
  pnh_.param("max_z", max_z_, std::numeric_limits<double>::infinity());
  pnh_.param("invert", invert_, false);

  loadPolygon();
}

bool PolygonRemover::filterPointCloud(const sensor_msgs::PointCloud2 & input, sensor_msgs::PointCloud2 & output)
{
  if (polygon_.size() < 3) {
    ROS_ERROR_THROTTLE(1.0, "polygon_remover polygon is invalid.");
    return false;
  }
  if (input.header.frame_id.empty()) {
    ROS_ERROR_THROTTLE(1.0, "Input pointcloud frame_id is empty, cannot transform polygon from %s.", base_frame_.c_str());
    return false;
  }

  std::vector<std::pair<double, double>> transformed_polygon;
  if (!transformPolygonToCloudFrame(input.header.frame_id, input.header.stamp, transformed_polygon)) {
    return false;
  }

  const int x_offset = findFieldOffset(input, "x");
  const int y_offset = findFieldOffset(input, "y");
  const int z_offset = findFieldOffset(input, "z");
  if (x_offset < 0 || y_offset < 0 || z_offset < 0) {
    ROS_ERROR_THROTTLE(1.0, "Input pointcloud must contain x, y, z fields.");
    return false;
  }

  output = input;
  const std::size_t point_count = static_cast<std::size_t>(output.width) * static_cast<std::size_t>(output.height);
  const std::size_t point_step = static_cast<std::size_t>(output.point_step);
  std::size_t valid_count = 0;
  std::size_t removed_count = 0;

  for (std::size_t i = 0; i < point_count; ++i) {
    uint8_t * point_ptr = output.data.data() + i * point_step;
    const float x = readField<float>(point_ptr, x_offset);
    const float y = readField<float>(point_ptr, y_offset);
    const float z = readField<float>(point_ptr, z_offset);

    bool remove = false;
    if (!std::isnan(x) && !std::isnan(y) && !std::isnan(z)) {
      const bool within_z = static_cast<double>(z) >= min_z_ && static_cast<double>(z) <= max_z_;
      const bool in_polygon = within_z && pointInPolygon(static_cast<double>(x), static_cast<double>(y), transformed_polygon);
      remove = invert_ ? !in_polygon : in_polygon;
    }

    if (remove) {
      ++removed_count;
      continue;
    }

    if (valid_count != i) {
      std::memmove(output.data.data() + valid_count * point_step, point_ptr, point_step);
    }
    ++valid_count;
  }

  output.data.resize(valid_count * point_step);
  output.width = static_cast<uint32_t>(valid_count);
  output.height = 1;
  output.row_step = output.point_step * output.width;
  output.is_dense = false;

  // ROS_INFO_STREAM_THROTTLE(1.0, "polygon_remover summary: input_points=" << point_count
  //                          << " output_points=" << valid_count
  //                          << " removed_points=" << removed_count);
  return true;
}

int PolygonRemover::findFieldOffset(const sensor_msgs::PointCloud2 & cloud, const std::string & name)
{
  for (const auto & field : cloud.fields) {
    if (field.name == name) {
      return static_cast<int>(field.offset);
    }
  }
  return -1;
}

bool PolygonRemover::pointInPolygon(double x, double y, const std::vector<std::pair<double, double>> & polygon)
{
  bool inside = false;
  const std::size_t n = polygon.size();
  for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = polygon[i].first;
    const double yi = polygon[i].second;
    const double xj = polygon[j].first;
    const double yj = polygon[j].second;
    const bool intersect = ((yi > y) != (yj > y)) &&
      (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi);
    if (intersect) {
      inside = !inside;
    }
  }
  return inside;
}

bool PolygonRemover::transformPolygonToCloudFrame(const std::string & target_frame, const ros::Time & stamp,
                                                  std::vector<std::pair<double, double>> & transformed_polygon)
{
  transformed_polygon.clear();
  transformed_polygon.reserve(polygon_.size());

  if (target_frame == base_frame_) {
    transformed_polygon = polygon_;
    return true;
  }

  try {
    const geometry_msgs::TransformStamped transform_msg =
      tf_buffer_.lookupTransform(target_frame, base_frame_, stamp, ros::Duration(0.05));
    tf2::Transform transform;
    tf2::fromMsg(transform_msg.transform, transform);

    for (const auto & vertex : polygon_) {
      const tf2::Vector3 transformed = transform * tf2::Vector3(vertex.first, vertex.second, 0.0);
      transformed_polygon.emplace_back(transformed.x(), transformed.y());
    }
    return true;
  } catch (const tf2::TransformException & ex) {
    ROS_WARN_THROTTLE(1.0, "Failed to transform polygon from %s to %s: %s",
                      base_frame_.c_str(), target_frame.c_str(), ex.what());
    return false;
  }
}

void PolygonRemover::loadPolygon()
{
  std::vector<double> vertices;
  if (!pnh_.getParam("polygon_vertices", vertices) || vertices.size() < 6 || vertices.size() % 2 != 0) {
    polygon_.clear();
    polygon_.push_back(std::make_pair(0.5, 0.3));
    polygon_.push_back(std::make_pair(0.5, -0.3));
    polygon_.push_back(std::make_pair(-0.5, -0.3));
    polygon_.push_back(std::make_pair(-0.5, 0.3));
    ROS_WARN("polygon_vertices not set or invalid, using default rectangular footprint in %s frame.", base_frame_.c_str());
    return;
  }

  polygon_.clear();
  polygon_.reserve(vertices.size() / 2);
  for (std::size_t i = 0; i < vertices.size(); i += 2) {
    polygon_.push_back(std::make_pair(vertices[i], vertices[i + 1]));
  }
}

}  // namespace yhs_pointcloud_preprocessor
