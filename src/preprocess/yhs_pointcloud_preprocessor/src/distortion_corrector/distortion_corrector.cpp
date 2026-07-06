#include "yhs_pointcloud_preprocessor/distortion_corrector.h"

#include <algorithm>
#include <cstring>

#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#ifdef YHS_USE_TBB
#include <tbb/parallel_for.h>
#include <tbb/parallel_reduce.h>
#endif

#if defined(__x86_64__) || defined(__i386__)
#include <immintrin.h>
#endif

namespace yhs_pointcloud_preprocessor {

namespace {
inline void interpolate(const std::vector<DistortionCorrector::OdomSample>& o_q,
                        const std::vector<DistortionCorrector::ImuSample>& i_q,
                        double t, float& tx, float& ty, float& tz,
                        float& rx, float& ry, float& rz,
                        std::size_t& oh, std::size_t& ih, float dt) {
  while (oh < o_q.size() - 2 && o_q[oh + 1].stamp_sec <= t) {
    ++oh;
  }
  while (ih < i_q.size() - 2 && i_q[ih + 1].stamp_sec <= t) {
    ++ih;
  }

  const auto& o1 = o_q[oh];
  const auto& o2 = o_q[oh + 1];
  const float orat = (o2.stamp_sec > o1.stamp_sec)
                       ? static_cast<float>((t - o1.stamp_sec) / (o2.stamp_sec - o1.stamp_sec))
                       : 0.0f;
  tx = (o1.linear_x + orat * (o2.linear_x - o1.linear_x)) * dt;
  ty = (o1.linear_y + orat * (o2.linear_y - o1.linear_y)) * dt;
  tz = (o1.linear_z + orat * (o2.linear_z - o1.linear_z)) * dt;

  const auto& i1 = i_q[ih];
  const auto& i2 = i_q[ih + 1];
  const float irat = (i2.stamp_sec > i1.stamp_sec)
                       ? static_cast<float>((t - i1.stamp_sec) / (i2.stamp_sec - i1.stamp_sec))
                       : 0.0f;
  rx = (i1.angular_x + irat * (i2.angular_x - i1.angular_x)) * dt;
  ry = (i1.angular_y + irat * (i2.angular_y - i1.angular_y)) * dt;
  rz = (i1.angular_z + irat * (i2.angular_z - i1.angular_z)) * dt;
}
}

DistortionCorrector::DistortionCorrector(ros::NodeHandle & nh, ros::NodeHandle & pnh)
: nh_(nh), pnh_(pnh), tf_listener_(tf_buffer_) {
  pnh_.param("base_frame", base_frame_, std::string("base_link"));
  pnh_.param("imu_frame", imu_frame_, std::string("imu_link"));
  pnh_.param("input_odom_topic", input_odom_topic_, std::string("/odom"));
  pnh_.param("input_imu_topic", input_imu_topic_, std::string("/imu_data"));
  pnh_.param("queue_window_sec", queue_window_sec_, 1.0);
  pnh_.param("use_fixed_lidar_tf_cache", use_fixed_lidar_tf_cache_, true);
  pnh_.param("timestamp_is_relative", timestamp_is_relative_, false);
  summary_start_time_ = ros::WallTime::now();
}

bool DistortionCorrector::undistortPointCloud(const sensor_msgs::PointCloud2::ConstPtr & input, sensor_msgs::PointCloud2 & output) {
  const ros::WallTime t_start = ros::WallTime::now();
  FieldOffsets off;
  if (!validatePointCloud(*input, off)) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (odom_queue_.size() < 2 || imu_queue_.size() < 2) {
      return false;
    }
    odom_snap_.assign(odom_queue_.begin(), odom_queue_.end());
    imu_snap_.assign(imu_queue_.begin(), imu_queue_.end());
  }
  if (!lookupTransforms(input->header.frame_id, input->header.stamp)) {
    return false;
  }

  output = *input;
  const std::size_t n = static_cast<std::size_t>(output.width) * output.height;
  const std::size_t step = output.point_step;
  uint8_t* raw = output.data.data();

  point_times_buffer_.resize(n);
#ifdef YHS_USE_TBB
  double ref_t = tbb::parallel_reduce(tbb::blocked_range<std::size_t>(0, n), -1e18,
    [&](const tbb::blocked_range<std::size_t>& r, double m) {
      for (std::size_t i = r.begin(); i < r.end(); ++i) {
        double ts;
        std::memcpy(&ts, raw + i * step + off.timestamp, 8);
        const double pt = timestamp_is_relative_ ? input->header.stamp.toSec() + ts : ts;
        point_times_buffer_[i] = pt;
        if (pt > m) {
          m = pt;
        }
      }
      return m;
    }, [](double a, double b) { return std::max(a, b); });
#else
  double ref_t = -1e18;
  for (std::size_t i = 0; i < n; ++i) {
    double ts;
    std::memcpy(&ts, raw + i * step + off.timestamp, 8);
    const double pt = timestamp_is_relative_ ? input->header.stamp.toSec() + ts : ts;
    point_times_buffer_[i] = pt;
    ref_t = std::max(ref_t, pt);
  }
#endif

  const tf2::Matrix3x3 btc = base_to_cloud_tf_.getBasis();
  const tf2::Matrix3x3 itc = imu_to_cloud_tf_.getBasis();
  for (auto& s : odom_snap_) {
    tf2::Vector3 v = btc * tf2::Vector3(s.linear_x, s.linear_y, s.linear_z);
    s.linear_x = v.x();
    s.linear_y = v.y();
    s.linear_z = v.z();
  }
  for (auto& s : imu_snap_) {
    tf2::Vector3 w = itc * tf2::Vector3(s.angular_x, s.angular_y, s.angular_z);
    s.angular_x = w.x();
    s.angular_y = w.y();
    s.angular_z = w.z();
  }

#ifdef YHS_USE_TBB
  tbb::parallel_for(tbb::blocked_range<std::size_t>(0, n, 512), [&](const tbb::blocked_range<std::size_t>& r) {
    std::size_t oh = 0;
    std::size_t ih = 0;
    alignas(32) float bx[512], by[512], bz[512];
    alignas(32) float btx[512], bty[512], btz[512];
    alignas(32) float brx[512], bry[512], brz[512];

    for (std::size_t i = r.begin(); i < r.end(); i += 512) {
      const std::size_t chunk = std::min<std::size_t>(512, r.end() - i);

      for (std::size_t j = 0; j < chunk; ++j) {
        const std::size_t idx = i + j;
        std::memcpy(&bx[j], raw + idx * step + off.x, 4);
        std::memcpy(&by[j], raw + idx * step + off.y, 4);
        std::memcpy(&bz[j], raw + idx * step + off.z, 4);
        const float dt = static_cast<float>(ref_t - point_times_buffer_[idx]);
        interpolate(odom_snap_, imu_snap_, point_times_buffer_[idx], btx[j], bty[j], btz[j], brx[j], bry[j], brz[j], oh, ih, dt);
      }

#if defined(__x86_64__) || defined(__i386__)
      const std::size_t v_end = (chunk / 8) * 8;
      for (std::size_t j = 0; j < v_end; j += 8) {
        __m256 vx = _mm256_load_ps(&bx[j]), vy = _mm256_load_ps(&by[j]), vz = _mm256_load_ps(&bz[j]);
        __m256 vtx = _mm256_load_ps(&btx[j]), vty = _mm256_load_ps(&bty[j]), vtz = _mm256_load_ps(&btz[j]);
        __m256 vrx = _mm256_load_ps(&brx[j]), vry = _mm256_load_ps(&bry[j]), vrz = _mm256_load_ps(&brz[j]);

        __m256 dx = _mm256_sub_ps(vx, vtx), dy = _mm256_sub_ps(vy, vty), dz = _mm256_sub_ps(vz, vtz);
        _mm256_store_ps(&bx[j], _mm256_sub_ps(dx, _mm256_sub_ps(_mm256_mul_ps(vry, dz), _mm256_mul_ps(vrz, dy))));
        _mm256_store_ps(&by[j], _mm256_sub_ps(dy, _mm256_sub_ps(_mm256_mul_ps(vrz, dx), _mm256_mul_ps(vrx, dz))));
        _mm256_store_ps(&bz[j], _mm256_sub_ps(dz, _mm256_sub_ps(_mm256_mul_ps(vrx, dy), _mm256_mul_ps(vry, dx))));
      }
      for (std::size_t j = v_end; j < chunk; ++j) {
        const float dx = bx[j] - btx[j];
        const float dy = by[j] - bty[j];
        const float dz = bz[j] - btz[j];
        bx[j] = dx - (bry[j] * dz - brz[j] * dy);
        by[j] = dy - (brz[j] * dx - brx[j] * dz);
        bz[j] = dz - (brx[j] * dy - bry[j] * dx);
      }
#else
      for (std::size_t j = 0; j < chunk; ++j) {
        const float dx = bx[j] - btx[j];
        const float dy = by[j] - bty[j];
        const float dz = bz[j] - btz[j];
        bx[j] = dx - (bry[j] * dz - brz[j] * dy);
        by[j] = dy - (brz[j] * dx - brx[j] * dz);
        bz[j] = dz - (brx[j] * dy - bry[j] * dx);
      }
#endif

      for (std::size_t j = 0; j < chunk; ++j) {
        const std::size_t idx = i + j;
        std::memcpy(raw + idx * step + off.x, &bx[j], 4);
        std::memcpy(raw + idx * step + off.y, &by[j], 4);
        std::memcpy(raw + idx * step + off.z, &bz[j], 4);
        const double zero = 0.0;
        std::memcpy(raw + idx * step + off.timestamp, &zero, 8);
      }
    }
  });
#else
  std::size_t oh = 0;
  std::size_t ih = 0;
  alignas(32) float bx[512], by[512], bz[512];
  alignas(32) float btx[512], bty[512], btz[512];
  alignas(32) float brx[512], bry[512], brz[512];

  for (std::size_t i = 0; i < n; i += 512) {
    const std::size_t chunk = std::min<std::size_t>(512, n - i);

    for (std::size_t j = 0; j < chunk; ++j) {
      const std::size_t idx = i + j;
      std::memcpy(&bx[j], raw + idx * step + off.x, 4);
      std::memcpy(&by[j], raw + idx * step + off.y, 4);
      std::memcpy(&bz[j], raw + idx * step + off.z, 4);
      const float dt = static_cast<float>(ref_t - point_times_buffer_[idx]);
      interpolate(odom_snap_, imu_snap_, point_times_buffer_[idx], btx[j], bty[j], btz[j], brx[j], bry[j], brz[j], oh, ih, dt);
    }

#if defined(__x86_64__) || defined(__i386__)
    const std::size_t v_end = (chunk / 8) * 8;
    for (std::size_t j = 0; j < v_end; j += 8) {
      __m256 vx = _mm256_load_ps(&bx[j]), vy = _mm256_load_ps(&by[j]), vz = _mm256_load_ps(&bz[j]);
      __m256 vtx = _mm256_load_ps(&btx[j]), vty = _mm256_load_ps(&bty[j]), vtz = _mm256_load_ps(&btz[j]);
      __m256 vrx = _mm256_load_ps(&brx[j]), vry = _mm256_load_ps(&bry[j]), vrz = _mm256_load_ps(&brz[j]);

      __m256 dx = _mm256_sub_ps(vx, vtx), dy = _mm256_sub_ps(vy, vty), dz = _mm256_sub_ps(vz, vtz);
      _mm256_store_ps(&bx[j], _mm256_sub_ps(dx, _mm256_sub_ps(_mm256_mul_ps(vry, dz), _mm256_mul_ps(vrz, dy))));
      _mm256_store_ps(&by[j], _mm256_sub_ps(dy, _mm256_sub_ps(_mm256_mul_ps(vrz, dx), _mm256_mul_ps(vrx, dz))));
      _mm256_store_ps(&bz[j], _mm256_sub_ps(dz, _mm256_sub_ps(_mm256_mul_ps(vrx, dy), _mm256_mul_ps(vry, dx))));
    }
    for (std::size_t j = v_end; j < chunk; ++j) {
      const float dx = bx[j] - btx[j];
      const float dy = by[j] - bty[j];
      const float dz = bz[j] - btz[j];
      bx[j] = dx - (bry[j] * dz - brz[j] * dy);
      by[j] = dy - (brz[j] * dx - brx[j] * dz);
      bz[j] = dz - (brx[j] * dy - bry[j] * dx);
    }
#else
    for (std::size_t j = 0; j < chunk; ++j) {
      const float dx = bx[j] - btx[j];
      const float dy = by[j] - bty[j];
      const float dz = bz[j] - btz[j];
      bx[j] = dx - (bry[j] * dz - brz[j] * dy);
      by[j] = dy - (brz[j] * dx - brx[j] * dz);
      bz[j] = dz - (brx[j] * dy - bry[j] * dx);
    }
#endif

    for (std::size_t j = 0; j < chunk; ++j) {
      const std::size_t idx = i + j;
      std::memcpy(raw + idx * step + off.x, &bx[j], 4);
      std::memcpy(raw + idx * step + off.y, &by[j], 4);
      std::memcpy(raw + idx * step + off.z, &bz[j], 4);
      const double zero = 0.0;
      std::memcpy(raw + idx * step + off.timestamp, &zero, 8);
    }
  }
#endif

  const double duration = (ros::WallTime::now() - t_start).toSec() * 1000.0;
  summary_total_ms_ += duration;
  ++summary_count_;
  if ((ros::WallTime::now() - summary_start_time_).toSec() > 1.0) {
    // ROS_INFO("Distortion Correction Avg: %.2f ms", summary_total_ms_ / summary_count_);
    summary_total_ms_ = 0.0;
    summary_count_ = 0;
    summary_start_time_ = ros::WallTime::now();
  }
  return true;
}

bool DistortionCorrector::validatePointCloud(const sensor_msgs::PointCloud2 & cloud, FieldOffsets & offsets) const {
  if (cached_layout_.valid && cached_layout_.point_step == cloud.point_step) {
    offsets = cached_layout_.offsets;
    return true;
  }

  int x = -1;
  int y = -1;
  int z = -1;
  int t = -1;
  for (const auto& f : cloud.fields) {
    if (f.name == "x") {
      x = f.offset;
    } else if (f.name == "y") {
      y = f.offset;
    } else if (f.name == "z") {
      z = f.offset;
    } else if (f.name == "timestamp") {
      t = f.offset;
    }
  }
  if (x == -1 || y == -1 || z == -1 || t == -1) {
    return false;
  }

  cached_layout_.valid = true;
  cached_layout_.point_step = cloud.point_step;
  cached_layout_.offsets = {x, y, z, t};
  offsets = cached_layout_.offsets;
  return true;
}

bool DistortionCorrector::lookupTransforms(const std::string & cloud_frame_id, const ros::Time & stamp) {
  if (use_fixed_lidar_tf_cache_ && cached_pointcloud_transform_valid_ && cached_pointcloud_frame_id_ == cloud_frame_id) {
    return true;
  }

  try {
    auto base_tf = tf_buffer_.lookupTransform(base_frame_, cloud_frame_id, stamp, ros::Duration(0.05));
    tf2::fromMsg(base_tf.transform, base_to_cloud_tf_);
    base_to_cloud_tf_ = base_to_cloud_tf_.inverse();

    auto imu_tf = tf_buffer_.lookupTransform(cloud_frame_id, imu_frame_, stamp, ros::Duration(0.05));
    tf2::fromMsg(imu_tf.transform, imu_to_cloud_tf_);

    cached_pointcloud_transform_valid_ = true;
    cached_pointcloud_frame_id_ = cloud_frame_id;
    return true;
  } catch (const tf2::TransformException & ex) {
    ROS_WARN_THROTTLE(1.0, "Failed to lookup transform for distortion correction: %s", ex.what());
    return false;
  }
}

void DistortionCorrector::trimQueues(double latest) {
  while (!odom_queue_.empty() && odom_queue_.front().stamp_sec < latest - queue_window_sec_) {
    odom_queue_.pop_front();
  }
  while (!imu_queue_.empty() && imu_queue_.front().stamp_sec < latest - queue_window_sec_) {
    imu_queue_.pop_front();
  }
}

void DistortionCorrector::processOdomMessage(const nav_msgs::Odometry::ConstPtr & msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  OdomSample s;
  s.stamp_sec = msg->header.stamp.toSec();
  s.linear_x = msg->twist.twist.linear.x;
  s.linear_y = msg->twist.twist.linear.y;
  s.linear_z = msg->twist.twist.linear.z;
  odom_queue_.push_back(s);
  trimQueues(s.stamp_sec);
}

void DistortionCorrector::processImuMessage(const sensor_msgs::Imu::ConstPtr & msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  ImuSample s;
  s.stamp_sec = msg->header.stamp.toSec();
  s.angular_x = msg->angular_velocity.x;
  s.angular_y = msg->angular_velocity.y;
  s.angular_z = msg->angular_velocity.z;
  imu_queue_.push_back(s);
  trimQueues(s.stamp_sec);
}

}  // namespace yhs_pointcloud_preprocessor
