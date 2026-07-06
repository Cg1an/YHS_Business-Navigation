#include "cloud_undistortion/data_process.h"

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>

#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>

using Sophus::SE3d;
using Sophus::SO3d;

namespace
{
  /**
   * @brief 将 SO3 的李代数向量拆成（单位轴，角度）
   */
  inline void axisAngleFromSo3(const Eigen::Vector3d &rvec, Eigen::Vector3d &axis, double &angle)
  {
    angle = rvec.norm();
    if (angle > 1e-12)
    {
      axis = rvec / angle;
    }
    else
    {
      axis.setZero();
      angle = 0.0;
    }
  }
} // namespace

ImuProcess::ImuProcess()
    : b_first_frame_(true), last_lidar_(nullptr), last_imu_(nullptr),
      cur_pcl_un_(new PointCloudXYZI()),
      dt_l_c_(0.0)
{
  Eigen::Quaterniond q(1, 0, 0, 0);
  Eigen::Vector3d t(0, 0, 0);
  T_i_l = Sophus::SE3d(q, t);
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset()
{
  ROS_WARN("Reset ImuProcess");
  b_first_frame_ = true;
  last_lidar_ = nullptr;
  last_imu_ = nullptr;

  gyr_int_.Reset(-1, nullptr);

  cur_pcl_un_.reset(new PointCloudXYZI());
  cur_pcl_un_->reserve(200000);
}

void ImuProcess::IntegrateGyr(const std::vector<sensor_msgs::Imu::ConstPtr> &v_imu)
{
  /// Reset gyr integrator
  gyr_int_.Reset(last_lidar_->header.stamp.toSec(), last_imu_);
  /// And then integrate all the imu measurements
  for (const auto &imu : v_imu)
  {
    gyr_int_.Integrate(imu);
  }
}

void ImuProcess::UndistortPcl(PointCloudXYZI::Ptr &pcl_in_out, double dt_be, const Sophus::SE3d &Tbe)
{
  // XXX(muzs): 该重载未测试
  // 该重载没用到，但也做了优化：少临时对象、不求逆、避免重复计算
  if (!pcl_in_out || pcl_in_out->empty())
    return;

  const Eigen::Vector3d tbe = Tbe.translation();
  const Eigen::Vector3d rso3_be = Tbe.so3().log();

  // 分解轴角
  Eigen::Vector3d axis_be;
  double angle_be = 0.0;
  axisAngleFromSo3(rso3_be, axis_be, angle_be);

  auto &pts = pcl_in_out->points;
  const size_t N = pts.size();

  for (size_t i = 0; i < N; ++i)
  {
    PointType &pt = pts[i];

    const int ring = static_cast<int>(pt.intensity);
    const float dt_bi = pt.intensity - static_cast<float>(ring);

    // 如果没有时间差就不做计算，避免 push 到临时 cloud 带来锁/内存问题
    if (dt_bi == 0.f)
      continue;

    const double ratio_bi = static_cast<double>(dt_bi) / dt_be;
    const double ratio_ie = 1.0 - ratio_bi;

    // r_ie = ratio_ie * r_be => angle_ie = ratio_ie * angle_be, axis 同轴
    const double angle_ie = ratio_ie * angle_be;
    const Eigen::Vector3d r_ie = (angle_ie == 0.0) ? Eigen::Vector3d::Zero().eval() : (axis_be * angle_ie);

    // R_ie.inverse() == R_ei == R_ie^T
    // 旋转矩阵正交，求逆等同于求转置，避免调用 inverse() (muzs)
    const Eigen::Matrix3d R_ie = SO3d::exp(r_ie).matrix();
    const Eigen::Matrix3d R_ei = R_ie.transpose();

    /// Transform to the 'end' frame, using only the rotation
    /// Note: Compensation direction is INVERSE of Frame's moving direction
    /// So if we want to compensate a point at timestamp-i to the frame-e
    /// P_compensate = R_ei * Pi + t_ei
    const Eigen::Vector3d t_ie = ratio_ie * tbe;

    const Eigen::Vector3d v_pt_i(pt.x, pt.y, pt.z);
    const Eigen::Vector3d v_comp = R_ei * (v_pt_i - t_ie);

    pt.x = static_cast<float>(v_comp.x());
    pt.y = static_cast<float>(v_comp.y());
    pt.z = static_cast<float>(v_comp.z());
  }
}

/**
 * @brief 该函数用于替换 UndistortPcl 函数以观察 NaN 点的分布情况
 */
void ImuProcess::UndistortPclNaN(const sensor_msgs::PointCloud2ConstPtr pc_msg, const Sophus::SE3d &Tbe)
{
  if (!pc_msg)
    return;

  cur_pcl_un_->clear();
  const size_t total_points =
      static_cast<size_t>(pc_msg->width) * static_cast<size_t>(pc_msg->height);
  if (total_points > 0)
  {
    cur_pcl_un_->reserve(total_points);
  }

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*pc_msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*pc_msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*pc_msg, "z");
  sensor_msgs::PointCloud2ConstIterator<float> iter_int(*pc_msg, "intensity");
  sensor_msgs::PointCloud2ConstIterator<uint16_t> iter_ring(*pc_msg, "ring");
  sensor_msgs::PointCloud2ConstIterator<double> iter_time(*pc_msg, "timestamp");

  if (pc_msg->fields.empty() || total_points == 0)
    return;

  int point_index = 0;
  int nan_count = 0;
  std::map<uint16_t, int> nan_per_ring;

  for (; iter_x != iter_x.end();
       ++iter_x, ++iter_y, ++iter_z, ++iter_int, ++iter_ring, ++iter_time)
  {
    const float x = *iter_x;
    const float y = *iter_y;
    const float z = *iter_z;

    if (std::isnan(x) || std::isnan(y) || std::isnan(z))
    {
      const float intensity = *iter_int;
      const uint16_t ring = *iter_ring;
      const double time = *iter_time;

      float angle = (static_cast<float>(point_index % 1800) / 1800.0f) * 2.0f * M_PI - M_PI;
      float radius = 2.0f + static_cast<float>(ring) * 0.1f;

      pcl::PointXYZI pt;
      pt.x = radius * cos(angle);
      pt.y = radius * sin(angle);
      pt.z = static_cast<float>(ring) * 0.05f;
      pt.intensity = static_cast<float>(ring * 10);

      float temp_x = pt.x;
      pt.x = -temp_x;

      cur_pcl_un_->push_back(pt);
      nan_count++;
      nan_per_ring[ring]++;
    }
    point_index++;
  }

  ROS_INFO("total NaN points: %d", nan_count);
  for (const auto &pair : nan_per_ring)
  {
    ROS_INFO("Ring %d: %d NaN points", pair.first, pair.second);
  }
}

void ImuProcess::UndistortPcl(const sensor_msgs::PointCloud2ConstPtr pc_msg, const Sophus::SE3d &Tbe)
{
  if (!pc_msg)
    return;

  // 避免反复 new/free；重置并预留容量，避免频繁 push 扩容
  cur_pcl_un_->clear();
  const size_t total_points =
      static_cast<size_t>(pc_msg->width) * static_cast<size_t>(pc_msg->height);
  if (total_points > 0)
  {
    cur_pcl_un_->reserve(total_points);
  }

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*pc_msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*pc_msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*pc_msg, "z");
  sensor_msgs::PointCloud2ConstIterator<float> iter_int(*pc_msg, "intensity");
  sensor_msgs::PointCloud2ConstIterator<uint16_t> iter_ring(*pc_msg, "ring");
  sensor_msgs::PointCloud2ConstIterator<double> iter_time(*pc_msg, "timestamp");

  if (pc_msg->fields.empty() || total_points == 0)
    return;

  // 第一个点的时间
  double start_time = *iter_time;
  for (; iter_time != iter_time.end(); ++iter_time)
  {
    const double t = *iter_time;
    if (t < start_time)
      start_time = t;
  }
  iter_time = sensor_msgs::PointCloud2ConstIterator<double>(*pc_msg, "timestamp");
  // 最后一个点的时间
  const double lastest_time = pc_msg->header.stamp.toSec();
  const double delta_time = std::max(1e-9, lastest_time - start_time); // 防止除 0

  // 预计算外参的李代数 & 轴角
  const Eigen::Vector3d tbe = Tbe.translation();
  const Eigen::Vector3d rso3_be = Tbe.so3().log();
  Eigen::Vector3d axis_be;
  double angle_be = 0.0;
  axisAngleFromSo3(rso3_be, axis_be, angle_be);

  iter_x = sensor_msgs::PointCloud2ConstIterator<float>(*pc_msg, "x");
  iter_y = sensor_msgs::PointCloud2ConstIterator<float>(*pc_msg, "y");
  iter_z = sensor_msgs::PointCloud2ConstIterator<float>(*pc_msg, "z");
  iter_int = sensor_msgs::PointCloud2ConstIterator<float>(*pc_msg, "intensity");
  iter_ring = sensor_msgs::PointCloud2ConstIterator<uint16_t>(*pc_msg, "ring");

  for (; iter_x != iter_x.end();
       ++iter_x, ++iter_y, ++iter_z, ++iter_int, ++iter_ring, ++iter_time)
  {
    const float x = *iter_x;
    const float y = *iter_y;
    const float z = *iter_z;

    // 跳过 NaN
    if (std::isnan(x) || std::isnan(y) || std::isnan(z))
      continue;

    const float intensity = *iter_int;
    const uint16_t ring = *iter_ring;
    const double time = *iter_time;

    double ratio_ie = 1.0 - (time - start_time) / delta_time;
    if (ratio_ie > 1.0)
      ratio_ie = 1.0;
    if (ratio_ie < 0.0)
      ratio_ie = 0.0;

    // r_ie = ratio_ie * r_be = axis_be * (ratio_ie * angle_be)
    const double angle_ie = ratio_ie * angle_be;
    const Eigen::Vector3d r_ie = (angle_ie == 0.0) ? Eigen::Vector3d::Zero().eval() : (axis_be * angle_ie);

    // R_ie.inverse() == R_ei == R_ie^T
    // 旋转矩阵正交，求逆等同于求转置，避免调用 inverse() (muzs)
    const Eigen::Matrix3d R_ie = SO3d::exp(r_ie).matrix();
    const Eigen::Matrix3d R_ei = R_ie.transpose();

    const Eigen::Vector3d t_ie = ratio_ie * tbe;
    const Eigen::Vector3d v_i(x, y, z);
    const Eigen::Vector3d v_e = R_ei * (v_i - t_ie);

    pcl::PointXYZI pt;
    pt.x = static_cast<float>(v_e.x());
    pt.y = static_cast<float>(v_e.y());
    pt.z = static_cast<float>(v_e.z());
    pt.intensity = static_cast<float>(ring);

    cur_pcl_un_->push_back(pt);
  }
}

void ImuProcess::Process(const MeasureGroup &meas)
{
  const auto tic = std::chrono::steady_clock::now();

  ROS_ASSERT(!meas.imu.empty());
  ROS_ASSERT(meas.lidar != nullptr);
  ROS_DEBUG("Process lidar at time: %.4f, %lu imu msgs from %.4f to %.4f",
            meas.lidar->header.stamp.toSec(), meas.imu.size(),
            meas.imu.front()->header.stamp.toSec(),
            meas.imu.back()->header.stamp.toSec());

  auto pcl_in_msg = meas.lidar;

  if (b_first_frame_)
  {
    Reset();
    last_lidar_ = pcl_in_msg;
    last_imu_ = meas.imu.back();
    ROS_WARN("The very first lidar frame");
    b_first_frame_ = false;
    return;
  }

  // 积分 IMU，得到帧间旋转（仅旋转）
  IntegrateGyr(meas.imu);

  // 由 IMU 旋转、外参得到雷达到"帧尾" T_l_be
  SE3d T_l_c(gyr_int_.GetRot(), Eigen::Vector3d::Zero());
  const Sophus::SE3d T_l_be = T_i_l.inverse() * T_l_c * T_i_l;

  // 去畸变
  UndistortPcl(pcl_in_msg, T_l_be);

  // 离群点滤波
  // {
  //   const auto filter_start = std::chrono::steady_clock::now();
  //   const size_t original_size = cur_pcl_un_->size();

  //   outlier_remover_.setGridSize(0.3);
  //   outlier_remover_.setMinNeighborGrids(1);
  //   outlier_remover_.setMinPointsPerGrid(1);

  //   PointCloudXYZI::Ptr filtered_cloud(new PointCloudXYZI());
  //   outlier_remover_.filter(cur_pcl_un_, filtered_cloud);

  //   cur_pcl_un_ = filtered_cloud;

  //   const auto filter_end = std::chrono::steady_clock::now();
  //   const double filter_time =
  //       std::chrono::duration_cast<std::chrono::microseconds>(filter_end - filter_start).count() / 1000.0;

  //   const size_t final_size = cur_pcl_un_->size();

  //   printf("[Filter]: %zu -> %zu points (%.1f%% removed, %.2f ms)\n",
  //           original_size, final_size, outlier_remover_.getRemovedPointsRatio() * 100.0, filter_time);
  // }

  // 发布
  {
    static ros::Publisher pub_UndistortPcl =
        nh.advertise<sensor_msgs::PointCloud2>("/rslidar_points", 100);
    sensor_msgs::PointCloud2 pcl_out_msg;
    pcl_out_msg.is_dense = false;
    pcl::toROSMsg(*cur_pcl_un_, pcl_out_msg);
    pcl_out_msg.header = pcl_in_msg->header;
    pcl_out_msg.header.frame_id = "laser_link";
    pub_UndistortPcl.publish(pcl_out_msg);
  }

  const auto toc = std::chrono::steady_clock::now();
  const double cost_ms =
      std::chrono::duration_cast<std::chrono::microseconds>(toc - tic).count() / 1000.0;

  // auto now = std::chrono::system_clock::now();
  // auto time_t = std::chrono::system_clock::to_time_t(now);
  // auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
  //     now.time_since_epoch()) % 1000;

  // struct tm* timeinfo = localtime(&time_t);

  // printf("[CloudUndistortion] [%02d:%02d:%02d:%03d] processing time: %.3f ms (points: %zu)\n",
  //        timeinfo->tm_hour,
  //        timeinfo->tm_min,
  //        timeinfo->tm_sec,
  //        static_cast<int>(ms.count()),
  //        cost_ms,
  //        cur_pcl_un_->size());

  /// Record last measurements
  last_lidar_ = pcl_in_msg;
  last_imu_ = meas.imu.back();
}

void ImuProcess::set_T_i_l(Eigen::Quaterniond &q, Eigen::Vector3d &t)
{
  T_i_l = Sophus::SE3d(q, t);
}
