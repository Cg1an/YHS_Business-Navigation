#ifndef YHS_POINTCLOUD_PREPROCESSOR_OUTLIER_REMOVER_H
#define YHS_POINTCLOUD_PREPROCESSOR_OUTLIER_REMOVER_H

#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

namespace yhs_pointcloud_preprocessor {

class OutlierRemover {
public:
  OutlierRemover(ros::NodeHandle & nh, ros::NodeHandle & pnh);

  bool filterPointCloud(const sensor_msgs::PointCloud2 & input, sensor_msgs::PointCloud2 & output);

private:
  struct FieldOffsets {
    int x{-1};
    int y{-1};
    int z{-1};
  };

  static bool findXyzFields(const sensor_msgs::PointCloud2 & cloud, FieldOffsets & offsets);

  template <typename T>
  static inline T readField(const uint8_t * point_ptr, int offset)
  {
    T value{};
    std::memcpy(&value, point_ptr + offset, sizeof(T));
    return value;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  std::string mode_{"radius"};
  double search_radius_{0.35};
  int min_neighbors_{3};
  double grid_size_{0.35};
  int min_neighbor_grids_{1};
  int min_points_per_grid_{1};
  bool use_tbb_{true};
  int tbb_min_points_{8000};
  double min_filter_range_{0.0};
  double max_filter_range_{0.0};
  double filter_min_x_{-std::numeric_limits<double>::infinity()};
  double filter_max_x_{std::numeric_limits<double>::infinity()};
  double filter_min_y_{-std::numeric_limits<double>::infinity()};
  double filter_max_y_{std::numeric_limits<double>::infinity()};
  double filter_min_z_{-std::numeric_limits<double>::infinity()};
  double filter_max_z_{std::numeric_limits<double>::infinity()};
  bool remove_non_finite_{true};
};

}  // namespace yhs_pointcloud_preprocessor

#endif
