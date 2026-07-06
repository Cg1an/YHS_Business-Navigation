#ifndef POINTCLOUD_TO_LASERSCAN_POINTCLOUD_TO_LASERSCAN_NODELET_H
#define POINTCLOUD_TO_LASERSCAN_POINTCLOUD_TO_LASERSCAN_NODELET_H

#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <std_msgs/Bool.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PointStamped.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/message_filter.h>
#include <message_filters/subscriber.h>

#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_ros/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/filter.h>
#include <pcl_conversions/pcl_conversions.h>

#include <vector>
#include <cmath>
#include <chrono>
#include <time.h>
#include <algorithm>
#include <unordered_set>
#include <eigen3/Eigen/Dense>
#include <boost/thread/mutex.hpp>

#include "yhs_msgs/SetRegion.h"
#include "yhs_msgs/DynamicParams.h" // dxs

namespace pointcloud_to_laserscan
{
  typedef tf2_ros::MessageFilter<sensor_msgs::PointCloud2> MessageFilter;

  // 快速角度查表 (muzs)
  struct FastAngleLookup {
    double angle_min, angle_max, angle_increment, inv_angle_increment;
    int ranges_size;
    
    void initialize(double min_angle, double max_angle, double increment, int size) {
      angle_min = min_angle;
      angle_max = max_angle;
      angle_increment = increment;
      inv_angle_increment = 1.0 / increment;
      ranges_size = size;
    }
    
    inline int getIndex(double y, double x) const {
      double angle = std::atan2(y, x);
      if (angle < angle_min || angle > angle_max) {
        return -1;
      }
      int index = static_cast<int>((angle - angle_min) * inv_angle_increment);
      return (index >= 0 && index < ranges_size) ? index : -1;
    }
  }; // struct FastAngleLookup

  // 内存池 (muzs)
  struct MemoryPool {
    std::vector<double> ranges_buffer;
    std::vector<bool> void_flags_buffer;
    
    void reserve(size_t size) {
      ranges_buffer.reserve(size);
      void_flags_buffer.reserve(size);
    }
    
    void resize(size_t size, double default_range) {
      ranges_buffer.resize(size);
      void_flags_buffer.resize(size);
      std::fill(ranges_buffer.begin(), ranges_buffer.end(), default_range);
      std::fill(void_flags_buffer.begin(), void_flags_buffer.end(), false);
    }
  }; // struct MemoryPool

  // 预计算三角函数表 (muzs)
  struct PrecomputedTrig {
    std::vector<double> cos_table;
    std::vector<double> sin_table;
    double angle_min;
    double angle_increment;
    int size;
    
    void initialize(double min_angle, double increment, int table_size) {
      angle_min = min_angle;
      angle_increment = increment;
      size = table_size;
      cos_table.reserve(table_size);
      sin_table.reserve(table_size);
      
      for (int i = 0; i < table_size; ++i) {
        double angle = min_angle + i * increment;
        cos_table.push_back(std::cos(angle));
        sin_table.push_back(std::sin(angle));
      }
    }
    
    std::pair<double, double> getCosSin(int index) const {
      if (index >= 0 && index < size) {
        return {cos_table[index], sin_table[index]};
      }
      return {0.0, 0.0};
    }
  }; // struct PrecomputedTrig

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

  class PointCloudToLaserScanNodelet : public nodelet::Nodelet
  {
  public:
    PointCloudToLaserScanNodelet();

  private:
    virtual void onInit();

    void cloudCb(const sensor_msgs::PointCloud2ConstPtr &cloud_msg);

    void failureCb(const sensor_msgs::PointCloud2ConstPtr &cloud_msg,
        tf2_ros::filter_failure_reasons::FilterFailureReason reason);
    
    void connectCb();
    
    void disconnectCb();
    
    void setRegionCb(const yhs_msgs::SetRegionConstPtr &region_msg);
    
    void imuDataCb(const sensor_msgs::Imu::ConstPtr& imu_data_msg);
    
    void dynamicParamsCb(const yhs_msgs::DynamicParams::ConstPtr& msg);
    
    void denoiseLaserScan(std::vector<float>& ranges);
    
    inline float getMedianValue(const std::vector<float>& window);
    
    bool isOutlier(const std::vector<float>& ranges, int index, float range);

    ros::NodeHandle nh_, private_nh_;
    ros::Publisher pub_;
    ros::Subscriber set_region_sub_, imu_sub_;
    ros::Subscriber in_narrow_region_sub_;
    ros::Subscriber dynamic_params_sub_; // dxs

    boost::mutex connect_mutex_;
    boost::shared_ptr<tf2_ros::Buffer> tf2_;
    boost::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
    message_filters::Subscriber<sensor_msgs::PointCloud2> sub_;
    boost::shared_ptr<MessageFilter> message_filter_;

    // ROS Parameters
    unsigned int input_queue_size_;
    std::string target_frame_;
    double tolerance_;
    double min_height_, max_height_, angle_min_, angle_max_, 
           angle_increment_, scan_time_, range_min_, range_max_;
    bool use_inf_;
    bool use_step_;
    double inf_epsilon_;

    
    double imu_roll_, imu_pitch_, imu_yaw_;   // IMU角度
    double cut_dist_;                         // cut_dist_距离外的斜坡区域，不使用点云数据
    bool use_tf_;                             // 根据激光雷达或者相机的tf来进行点云变换
    bool lidar_void_obstacle_;                // 激光雷达是否避障(窄道区域内)
    yhs_msgs::DynamicParams dynamic_params_;  // app上动态参数设置消息变量

    std::unique_ptr<PrecomputedTrig> trig_table_; // 预计算三角函数表
    std::vector<double> temp_ranges_;

    bool transform_cached_;
    double last_transform_stamp_;
    geometry_msgs::TransformStamped cached_transform_;

    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud_;
    sensor_msgs::PointCloud2::Ptr output_cloud_msg_;

    std::unique_ptr<FastAngleLookup> angle_lookup_; // 快速角度查表
    std::unique_ptr<MemoryPool> memory_pool_;       // 内存池
    std::vector<RegionData> slope_regions_;         // 斜坡区域
    std::vector<RegionData> narrow_regions_;        // 窄道区域

    mutable int processing_count_;
    double last_pitch_cache_;
    bool pitch_transform_needed_;

    double cut_dist_sq_;
    double range_min_sq_;
    double range_max_sq_;

    bool enable_denoising_;
    int median_filter_window_;
    double outlier_threshold_;
    int min_neighbors_;
    std::vector<float> temp_scan_buffer_;
    std::vector<bool> valid_flags_;

  }; // class PointCloudToLaserScanNodelet

} // namespace pointcloud_to_laserscan

#endif // POINTCLOUD_TO_LASERSCAN_POINTCLOUD_TO_LASERSCAN_NODELET_H