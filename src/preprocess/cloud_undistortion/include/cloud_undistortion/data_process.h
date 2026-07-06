#ifndef CLOUD_UNDISTORTION_DATA_PROCESS_H
#define CLOUD_UNDISTORTION_DATA_PROCESS_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <nav_msgs/Odometry.h>

#include <fstream>
#include <cmath>
#include <time.h>
#include <vector>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>

#include "gyr_int.h"
#include "sophus/se3.hpp"
#include "outlier_removal.h"

typedef pcl::PointXYZI PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

inline double rad2deg(double radians) { return radians * 180.0 / M_PI; }
inline double deg2rad(double degrees) { return degrees * M_PI / 180.0; }

struct MeasureGroup
{
  sensor_msgs::PointCloud2ConstPtr lidar;
  std::vector<sensor_msgs::Imu::ConstPtr> imu;
};

class ImuProcess
{

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();

  void Process(const MeasureGroup &meas);
  void Reset();

  void IntegrateGyr(const std::vector<sensor_msgs::Imu::ConstPtr> &v_imu);

  void UndistortPcl(PointCloudXYZI::Ptr &pcl_in_out, double dt_be,
                    const Sophus::SE3d &Tbe);

  void UndistortPcl(const sensor_msgs::PointCloud2ConstPtr pc_msg,
                    const Sophus::SE3d &Tbe);

  void UndistortPclNaN(const sensor_msgs::PointCloud2ConstPtr pc_msg,
                       const Sophus::SE3d &Tbe);

  void set_T_i_l(Eigen::Quaterniond &q, Eigen::Vector3d &t);

  ros::NodeHandle nh;

private:
  bool b_first_frame_ = true;                   // Whether is the first frame, init for first frame
  PointCloudXYZI::Ptr cur_pcl_un_;              // undistorted pointcloud
  double dt_l_c_;                               // lidar to imu time difference
  Sophus::SE3d T_i_l;                           // Inverse transform, from lidar to imu
  sensor_msgs::PointCloud2ConstPtr last_lidar_; // Last lidar frame
  sensor_msgs::ImuConstPtr last_imu_;           // Last imu frame
  GyrInt gyr_int_;                              // Gyroscope integrator

  std::mutex mtx_buffer_;     // Mutex for thread safety in buffer access
  std::atomic<bool> b_reset_; // Atomic variable to control reset behavior

  OutlierRemoval outlier_remover_;

}; // class ImuProcess

#endif // CLOUD_UNDISTORTION_DATA_PROCESS_H
