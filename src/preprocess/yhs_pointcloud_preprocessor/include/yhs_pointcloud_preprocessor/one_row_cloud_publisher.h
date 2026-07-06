#ifndef YHS_POINTCLOUD_PREPROCESSOR_ONE_ROW_CLOUD_PUBLISHER_H
#define YHS_POINTCLOUD_PREPROCESSOR_ONE_ROW_CLOUD_PUBLISHER_H

#include <cstdint>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

namespace yhs_pointcloud_preprocessor {

class OneRowCloudPublisher {
public:
  OneRowCloudPublisher(ros::NodeHandle & nh, ros::NodeHandle & pnh);

  bool publishCloud(const sensor_msgs::PointCloud2 & input);

private:
  bool buildCloud(const sensor_msgs::PointCloud2 & input, sensor_msgs::PointCloud2 & output) const;

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Publisher pub_points_;
  std::string output_topic_{"/rslidar_points_one_row"};
  int ring_min_{12};
  int ring_max_{36};
  float fixed_z_{0.2f};
};

}  // namespace yhs_pointcloud_preprocessor

#endif
