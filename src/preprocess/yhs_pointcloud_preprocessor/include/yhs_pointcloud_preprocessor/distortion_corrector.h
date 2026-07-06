#ifndef YHS_POINTCLOUD_PREPROCESSOR_DISTORTION_CORRECTOR_H
#define YHS_POINTCLOUD_PREPROCESSOR_DISTORTION_CORRECTOR_H

#include <atomic>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace yhs_pointcloud_preprocessor {

class DistortionCorrector {
public:
  struct OdomSample {
    double stamp_sec;
    float linear_x, linear_y, linear_z;
  };

  struct ImuSample {
    double stamp_sec;
    float angular_x, angular_y, angular_z;
  };

  struct FieldOffsets {
    int x, y, z, timestamp;
  };

  DistortionCorrector(ros::NodeHandle & nh, ros::NodeHandle & pnh);

  void processOdomMessage(const nav_msgs::Odometry::ConstPtr & msg);
  void processImuMessage(const sensor_msgs::Imu::ConstPtr & msg);
  bool undistortPointCloud(const sensor_msgs::PointCloud2::ConstPtr & input, sensor_msgs::PointCloud2 & output);

  const std::string & inputPointsTopic() const { return input_points_topic_; }
  const std::string & inputOdomTopic() const { return input_odom_topic_; }
  const std::string & inputImuTopic() const { return input_imu_topic_; }

private:
  struct CachedFieldLayout {
    bool valid{false};
    uint32_t point_step{0};
    FieldOffsets offsets;
  };

  bool validatePointCloud(const sensor_msgs::PointCloud2 & cloud, FieldOffsets & offsets) const;
  bool lookupTransforms(const std::string & cloud_frame_id, const ros::Time & stamp);
  void trimQueues(double latest_stamp);

  ros::NodeHandle nh_, pnh_;
  std::string base_frame_, imu_frame_, input_points_topic_, input_odom_topic_, input_imu_topic_;
  double queue_window_sec_;
  bool use_fixed_lidar_tf_cache_, timestamp_is_relative_;

  mutable std::mutex mutex_;
  std::deque<OdomSample> odom_queue_;
  std::deque<ImuSample> imu_queue_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2::Transform base_to_cloud_tf_;
  tf2::Transform imu_to_cloud_tf_;
  bool cached_pointcloud_transform_valid_{false};
  std::string cached_pointcloud_frame_id_;

  mutable CachedFieldLayout cached_layout_;
  std::vector<double> point_times_buffer_;
  std::vector<OdomSample> odom_snap_;
  std::vector<ImuSample> imu_snap_;

  ros::WallTime summary_start_time_;
  std::size_t summary_count_{0};
  double summary_total_ms_{0.0};
};

}  // namespace yhs_pointcloud_preprocessor

#endif
