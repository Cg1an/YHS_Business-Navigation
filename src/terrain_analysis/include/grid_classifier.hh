#ifndef TERRAIN_ANALYSIS_TERRAIN_ANALYSIS_H
#define TERRAIN_ANALYSIS_TERRAIN_ANALYSIS_H

#include <ros/ros.h>
#include <geometry_msgs/PoseArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_eigen/tf2_eigen.h>

#include <Eigen/Geometry>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <boost/thread/mutex.hpp>

#include <vector>
#include <cmath>
#include <limits>
#include <string>
#include <cstdint>
#include <algorithm>
#include <chrono>
#include <climits>
#include <cstdlib>

#include "yhs_msgs/SetRegion.h"
#include "yhs_msgs/DynamicParams.h"

// 栅格统计状态
struct GridStatus {
  float min_z;
  float max_z;
  int   count;
  uint32_t stamp;

  inline void reset(uint32_t s) {
    min_z =  std::numeric_limits<float>::infinity();
    max_z = -std::numeric_limits<float>::infinity();
    count = 0;
    stamp = s;
  }
  inline void touch(uint32_t s, float z) {
    if (stamp != s) reset(s);
    if (z < min_z) min_z = z;
    if (z > max_z) max_z = z;
    ++count;
  }
  inline bool valid(uint32_t s) const { return stamp == s && count > 0; }
}; // struct GridStatus

// 边缘标记
struct EdgeCell {
  uint8_t flag;
  uint32_t stamp;
  inline void reset(uint32_t s) { flag = 0; stamp = s; }
  inline void set(uint32_t s, uint8_t f) {
    if (stamp != s) { flag = 0; stamp = s; }
    flag |= f;
  }
  inline bool has(uint32_t s, uint8_t f) const { return stamp == s && (flag & f); }
}; // struct EdgeCell

// 边界框检查 (muzs)
struct BoundingBox {
  double min_x, max_x, min_y, max_y;
  
  BoundingBox() : min_x(0), max_x(0), min_y(0), max_y(0) {}
  
  BoundingBox(const geometry_msgs::PoseArray& polygon) {
    if (polygon.poses.empty()) {
      min_x = max_x = min_y = max_y = 0.0;
      return;
    }
    
    min_x = max_x = polygon.poses[0].position.x;
    min_y = max_y = polygon.poses[0].position.y;
    
    for (const auto& pose : polygon.poses) {
      min_x = std::min(min_x, pose.position.x);
      max_x = std::max(max_x, pose.position.x);
      min_y = std::min(min_y, pose.position.y);
      max_y = std::max(max_y, pose.position.y);
    }
  }
  
  inline bool contains(double x, double y) const {
    return x >= min_x && x <= max_x && y >= min_y && y <= max_y;
  }
}; // struct BoundingBox

// 区域数据 (muzs)
struct RegionData {
  std::vector<double> edge_coeffs; // x1,y1,x2,y2 per edge
  BoundingBox bbox;
  
  RegionData(const geometry_msgs::PoseArray& polygon) : bbox(polygon) {
    const auto& poses = polygon.poses;
    edge_coeffs.reserve(poses.size() * 4);
    
    for (size_t i = 0; i < poses.size(); ++i) {
      size_t j = (i + 1) % poses.size();
      edge_coeffs.push_back(poses[i].position.x);
      edge_coeffs.push_back(poses[i].position.y);
      edge_coeffs.push_back(poses[j].position.x);
      edge_coeffs.push_back(poses[j].position.y);
    }
  }
  
  inline bool contains(double x, double y) const {
    if (!bbox.contains(x, y)) {
      return false;
    }

    bool inside = false;
    
    for (size_t i = 0; i < edge_coeffs.size(); i += 4) {
      const double x1 = edge_coeffs[i];
      const double y1 = edge_coeffs[i + 1];
      const double x2 = edge_coeffs[i + 2];
      const double y2 = edge_coeffs[i + 3];
      
      if (std::abs(y2 - y1) < 1e-10) continue;
      
      if (((y1 <= y) && (y < y2)) || ((y2 <= y) && (y < y1))) 
      {
        double intersection_x = x1 + (x2 - x1) * (y - y1) / (y2 - y1);
        if (x < intersection_x) {
          inside = !inside;
        }
      }
    }
    return inside;
  }
}; // struct RegionData

// 每个点的缓存（避免重复三角/开方，第二遍匹配顺序使用）
struct PointCache {
  int   idx;   // cell index
  int   rb;    // range bin
  float r2;    // range^2
}; // struct PointCache

// 快速 rsqrt
inline float fast_rsqrt(float x) {
  union { float f; uint32_t i; } u{ x };
  u.i = 0x5f3759df - (u.i >> 1);
  float y = u.f;
  const float xhalf = 0.5f * x;
  y = y * (1.5f - xhalf * y * y);
  return y;
}

// 快速 sqrt
inline float fast_sqrt(float x) {
  if (x <= 0.0f) return 0.0f;
  return x * fast_rsqrt(x);
}

// 快速近似 atan2
inline float fast_atan2f(float y, float x) {
  const float ONEQTR_PI = 0.78539816339f; // pi/4
  const float THRQTR_PI = 2.35619449019f; // 3*pi/4
  float abs_y = fabsf(y) + 1e-12f;        // 避免除0
  float r, angle;
  if (x < 0.0f) {
    r     = (x + abs_y) / (abs_y - x);
    angle = THRQTR_PI;
  } else {
    r     = (x - abs_y) / (x + abs_y);
    angle = ONEQTR_PI;
  }
  // 5次多项式近似 atan(r) ~ r*(a0 + a1*r^2 + a2*r^4)
  // a0、a1、a2 拟合常数
  const float a0 = 0.99997726f;
  const float a1 = -0.33262347f;
  const float a2 = 0.19354346f;
  float r2 = r * r;
  angle += (r * (a0 + a1 * r2 + a2 * r2 * r2));
  return (y < 0.0f) ? -angle : angle;
}

class GridClassifier {
public:
  GridClassifier();

private:
  // 话题
  std::string input_topic_    = "/rslidar_points";
  std::string ground_topic_   = "/ground_points";
  std::string obstacle_topic_ = "/obstacle_points";

  // 极栅格参数
  float azimuth_bin_deg_ = 0.5f;   // 方位角分辨率（度）
  float inv_az_deg_      = 2.0f;   // 1 / azimuth_bin_deg_
  float range_bin_       = 0.20f;  // 径向栅格大小（m）
  float inv_range_bin_   = 5.0f;   // 1 / range_bin_
  float range_max_       = 100.0f; // 最大半径（m）
  int   az_bins_         = 720;    // 由 azimuth_bin_deg_ 推导
  int   range_bins_      = 500;    // 由 range_max_ / range_bin_ 推导
  float rad2deg_         = 57.2957795f; // 180/pi

  // 机器人高度
  float robot_height_ = 0.56f;
  float min_rel_z_    = 0.80f;
  float max_rel_z_    = 1.0f;

  // 高度差阈值
  float range_thresh_base_  = 0.15f;
  float range_thresh_min_   = 0.05f;
  float range_thresh_slope_ = 0.003f;

  // 台阶/坡度检测
  float step_up_thresh_     = 0.10f;
  float slope_thresh_       = 0.20f;
  float step_margin_        = 0.02f;

  // 点数门限
  int   min_points_per_cell_   = 1;
  float min_points_relax_dist_ = 20.0f;

  bool  publish_ground_ = true;

  // 局部地面估计参数
  float local_ground_half_size_   = 5.0f;
  float local_ground_percentile_  = 0.10f;
  float local_ground_reclass_thresh_ = 0.10f;

  float roi_radius_ = 5.0f;

  // ROS
  ros::NodeHandle nh_;
  ros::Subscriber sub_;
  ros::Subscriber sub_set_region_;
  ros::Subscriber sub_dynamic_params_;
  ros::Publisher  pub_ground_;
  ros::Publisher  pub_obstacle_;

  // 输出点云
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ground_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_obstacle_;
  std::string last_frame_id_ = "base_link";
  std::string target_frame_ = "map";

  // 栅格缓存
  std::vector<GridStatus> grid_stats_; // 大小：az_bins_ * range_bins_
  std::vector<EdgeCell>  edge_flag_;
  uint32_t frame_counter_ = 1;

  std::vector<uint32_t> rb_touch_stamp_;

  // 每个 az 的稀疏扫描辅助（仅记录边界）
  std::vector<int>       min_rb_per_az_;
  std::vector<int>       max_rb_per_az_;
  std::vector<uint32_t>  az_stamp_; // 记录该 az 是否在本帧被触达
  std::vector<int>       used_az_;  // 本帧被触达的 az 列表

  // 每帧点缓存
  std::vector<PointCache> pc_cache_;
  std::vector<RegionData> slope_regions_;   // 斜坡区域
  std::vector<RegionData> narrow_regions_;  // 窄道区域
  yhs_msgs::DynamicParams dynamic_params_;
  bool lidar_void_obstacle_ = true;

  boost::mutex connect_mutex_;
  boost::shared_ptr<tf2_ros::Buffer> tf2_;
  boost::shared_ptr<tf2_ros::TransformListener> tf2_listener_;

  // 局部地面估计用的缓存
  std::vector<float> local_z_samples_;
  float local_ground_estimate_z_ = std::numeric_limits<float>::quiet_NaN();

  void pointCloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg);
  void setRegionCb(const yhs_msgs::SetRegionConstPtr &msg);
  void dynamicParamsCb(const yhs_msgs::DynamicParams::ConstPtr& msg);

  inline int clampAz(int a) const {
    if (a < 0) return 0;
    if (a >= az_bins_) return az_bins_-1;
    return a;
  }
  inline int clampR(int r) const {
    if (r < 0) return 0;
    if (r >= range_bins_) return range_bins_-1;
    return r;
  }
  inline int cellIndex(int az, int rb) const {
    return az * range_bins_ + rb;
  }

  float estimateLocalGroundZ(const std::vector<float>& zs, float bottom_percentile) {
    if (zs.empty()) return std::numeric_limits<float>::quiet_NaN();
    float p = std::min(std::max(bottom_percentile, 0.0f), 0.5f);
    size_t n = zs.size();
    size_t k = static_cast<size_t>(std::floor(p * n));
    if (k < 1) k = 1;
    if (k > n) k = n;

    std::vector<float> tmp = zs;
    std::nth_element(tmp.begin(), tmp.begin() + (k - 1), tmp.end());
    std::nth_element(tmp.begin(), tmp.begin() + (k / 2), tmp.begin() + k);
    float median_bottom_k = tmp[k / 2];
    return median_bottom_k;
  }
}; // class GridClassifier

#endif // TERRAIN_ANALYSIS_TERRAIN_ANALYSIS_H