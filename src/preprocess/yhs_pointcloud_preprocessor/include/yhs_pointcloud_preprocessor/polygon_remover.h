#ifndef YHS_POINTCLOUD_PREPROCESSOR_POLYGON_REMOVER_H
#define YHS_POINTCLOUD_PREPROCESSOR_POLYGON_REMOVER_H

#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace yhs_pointcloud_preprocessor {

class PolygonRemover {
public:
  PolygonRemover(ros::NodeHandle & nh, ros::NodeHandle & pnh);

  bool filterPointCloud(const sensor_msgs::PointCloud2 & input, sensor_msgs::PointCloud2 & output);

private:
  static int findFieldOffset(const sensor_msgs::PointCloud2 & cloud, const std::string & name);

  template <typename T>
  static inline T readField(const uint8_t * point_ptr, int offset)
  {
    return *reinterpret_cast<const T *>(point_ptr + offset);
  }

  static bool pointInPolygon(double x, double y, const std::vector<std::pair<double, double>> & polygon);
  bool transformPolygonToCloudFrame(const std::string & target_frame, const ros::Time & stamp,
                                    std::vector<std::pair<double, double>> & transformed_polygon);
  void loadPolygon();

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  std::string base_frame_;
  double min_z_{-std::numeric_limits<double>::infinity()};
  double max_z_{std::numeric_limits<double>::infinity()};
  bool invert_{false};
  std::vector<std::pair<double, double>> polygon_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

}  // namespace yhs_pointcloud_preprocessor

#endif
