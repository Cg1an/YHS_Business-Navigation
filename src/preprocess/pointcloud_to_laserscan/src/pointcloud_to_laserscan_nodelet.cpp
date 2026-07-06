#include "pointcloud_to_laserscan/pointcloud_to_laserscan_nodelet.h"

#include <sensor_msgs/LaserScan.h>
#include <pluginlib/class_list_macros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>

namespace pointcloud_to_laserscan
{
  PointCloudToLaserScanNodelet::PointCloudToLaserScanNodelet() 
    : trig_table_(new PrecomputedTrig),
      transform_cached_(false),
      last_transform_stamp_(0),
      processing_count_(0),
      imu_roll_(0.0), imu_pitch_(0.0), imu_yaw_(0.0),
      lidar_void_obstacle_(true),
      last_pitch_cache_(0.0),
      pitch_transform_needed_(true),
      enable_denoising_(true),
      median_filter_window_(5),
      outlier_threshold_(0.3),
      min_neighbors_(2) {}

  void PointCloudToLaserScanNodelet::onInit()
  {
    boost::mutex::scoped_lock lock(connect_mutex_);
    private_nh_ = getPrivateNodeHandle();
    
    std::string node_name = ros::this_node::getName();
    
    private_nh_.param<std::string>(node_name + "/target_frame", target_frame_, "");
    private_nh_.param<double>(node_name + "/transform_tolerance", tolerance_, 0.01);
    private_nh_.param<double>(node_name + "/min_height", min_height_, std::numeric_limits<double>::min());
    private_nh_.param<double>(node_name + "/max_height", max_height_, std::numeric_limits<double>::max());
    private_nh_.param<double>(node_name + "/angle_min", angle_min_, - M_PI);
    private_nh_.param<double>(node_name + "/angle_max", angle_max_, M_PI);
    private_nh_.param<double>(node_name + "/angle_increment", angle_increment_, M_PI / 180.0);
    private_nh_.param<double>(node_name + "/scan_time", scan_time_, 1.0 / 30.0);
    private_nh_.param<double>(node_name + "/range_min", range_min_, 0.0);
    private_nh_.param<double>(node_name + "/range_max", range_max_, std::numeric_limits<double>::max());
    private_nh_.param<double>(node_name + "/inf_epsilon", inf_epsilon_, 1.0);
    private_nh_.param<double>(node_name +"/cut_dist", cut_dist_, 0.5);
    private_nh_.param<bool>(node_name + "/use_tf", use_tf_, false);
    private_nh_.param<bool>(node_name + "/use_step", use_step_, false);
    private_nh_.param<bool>(node_name + "/enable_denoising", enable_denoising_, false);
    private_nh_.param<int>(node_name + "/median_filter_window", median_filter_window_, 3);
    private_nh_.param<double>(node_name + "/outlier_threshold", outlier_threshold_, 0.5);
    private_nh_.param<int>(node_name + "/min_neighbors", min_neighbors_, 1);
    
    int concurrency_level;
    private_nh_.param<int>(node_name + "/concurrency_level", concurrency_level, 1);
    private_nh_.param<bool>(node_name + "/use_inf", use_inf_, true);

    private_nh_.param("/yhs_robot_params/avoid_obstacle/lidar_void_obstacle", lidar_void_obstacle_, true);
    dynamic_params_.lidar_void_obstacle = lidar_void_obstacle_;

    cut_dist_sq_ = cut_dist_ * cut_dist_;
    range_min_sq_ = range_min_ * range_min_;
    range_max_sq_ = range_max_ * range_max_;

    // Check if explicitly single threaded, otherwise, let nodelet manager dictate thread pool size
    if (concurrency_level == 1) {
      nh_ = getNodeHandle();
    } else {
      nh_ = getMTNodeHandle();
    }

    // Only queue one pointcloud per running thread
    if (concurrency_level > 0) {
      input_queue_size_ = concurrency_level;
    } else {
      input_queue_size_ = boost::thread::hardware_concurrency();
    }

    uint32_t ranges_size = std::ceil((angle_max_ - angle_min_) / angle_increment_);
    
    trig_table_->initialize(angle_min_, angle_increment_, ranges_size);
    temp_ranges_.resize(ranges_size);
    
    angle_lookup_.reset(new FastAngleLookup);
    angle_lookup_->initialize(angle_min_, angle_max_, angle_increment_, ranges_size);
    
    memory_pool_.reset(new MemoryPool);
    memory_pool_->reserve(ranges_size);
    
    slope_regions_.reserve(10);
    narrow_regions_.reserve(10);

    if (enable_denoising_) {
      temp_scan_buffer_.reserve(ranges_size);
      valid_flags_.reserve(ranges_size);
    }

    // if pointcloud target frame specified, we need to filter by transform availability
    if (!target_frame_.empty()) {
      tf2_.reset(new tf2_ros::Buffer());
      tf2_listener_.reset(new tf2_ros::TransformListener(*tf2_));
      message_filter_.reset(new MessageFilter(sub_, *tf2_, target_frame_, input_queue_size_, nh_));
      message_filter_->registerCallback(boost::bind(&PointCloudToLaserScanNodelet::cloudCb, this, _1));
      message_filter_->registerFailureCallback(boost::bind(&PointCloudToLaserScanNodelet::failureCb, this, _1, _2));
    } else {  // otherwise setup direct subscription
      sub_.registerCallback(boost::bind(&PointCloudToLaserScanNodelet::cloudCb, this, _1));
    }

    if (!tf2_) {
      tf2_.reset(new tf2_ros::Buffer());
      tf2_listener_.reset(new tf2_ros::TransformListener(*tf2_));
    }

    imu_sub_ =  nh_.subscribe<sensor_msgs::Imu>("imu_data", 1, 
        &PointCloudToLaserScanNodelet::imuDataCb, this);

    set_region_sub_ = nh_.subscribe("set_region", 1,
        &PointCloudToLaserScanNodelet::setRegionCb, this);
    
    // app上参数订阅 dxs
    dynamic_params_sub_ = nh_.subscribe<yhs_msgs::DynamicParams>("dynamic_params", 10, 
        &PointCloudToLaserScanNodelet::dynamicParamsCb, this);

    pub_ = nh_.advertise<sensor_msgs::LaserScan>
           ("scan", 10, boost::bind(&PointCloudToLaserScanNodelet::connectCb, this),
                        boost::bind(&PointCloudToLaserScanNodelet::disconnectCb, this));

    if (!use_tf_) {
      imu_sub_.shutdown();
    }
  }

  void PointCloudToLaserScanNodelet::imuDataCb(const sensor_msgs::Imu::ConstPtr& imu_data_msg)
  {
    boost::mutex::scoped_lock lock(connect_mutex_);

    tf2::Quaternion quaternion;
    tf2::fromMsg(imu_data_msg->orientation, quaternion);
    tf2::Matrix3x3(quaternion).getRPY(imu_roll_, imu_pitch_, imu_yaw_);
    // 检查是否需要重新变换
    if (std::abs(imu_pitch_ - last_pitch_cache_) > 0.0175) { // 约1度阈值
      pitch_transform_needed_ = true;
    }
  }

  // app上动态参数回调函数 dxs
  void PointCloudToLaserScanNodelet::dynamicParamsCb(const yhs_msgs::DynamicParams::ConstPtr &msg) {
    boost::mutex::scoped_lock lock(connect_mutex_);
    dynamic_params_ = *msg;
  }

  // 斜坡和窄道区域回调函数
  void PointCloudToLaserScanNodelet::setRegionCb(const yhs_msgs::SetRegionConstPtr &region_msg)
  {
    boost::mutex::scoped_lock lock(connect_mutex_);
  
    slope_regions_.clear();
    narrow_regions_.clear();
    slope_regions_.reserve(region_msg->slope_area.size());
    narrow_regions_.reserve(region_msg->narrow_area.size());
    
    for (const auto& slope : region_msg->slope_area) {
      slope_regions_.emplace_back(slope);
    }
    for (const auto& narrow : region_msg->narrow_area) {
      narrow_regions_.emplace_back(narrow);
    }
  }

  void PointCloudToLaserScanNodelet::connectCb()
  {
    boost::mutex::scoped_lock lock(connect_mutex_);
    if (pub_.getNumSubscribers() > 0 
        && sub_.getSubscriber().getNumPublishers() == 0) {
      NODELET_INFO("Got a subscriber to scan, starting subscriber to pointcloud");
      sub_.subscribe(nh_, "cloud_in", input_queue_size_);
    }
  }

  void PointCloudToLaserScanNodelet::disconnectCb()
  {
    boost::mutex::scoped_lock lock(connect_mutex_);
    if (pub_.getNumSubscribers() == 0)
    {
      NODELET_INFO("No subscibers to scan, shutting down subscriber to pointcloud");
      sub_.unsubscribe();
    }
  }

  void PointCloudToLaserScanNodelet::failureCb(const sensor_msgs::PointCloud2ConstPtr &cloud_msg,
                                               tf2_ros::filter_failure_reasons::FilterFailureReason reason)
  {
    NODELET_WARN_STREAM_THROTTLE(1.0, "Can't transform pointcloud from frame " << cloud_msg->header.frame_id << " to "
        << message_filter_->getTargetFramesString() << " at time " << cloud_msg->header.stamp << ", reason: " << reason);
  }

  inline float PointCloudToLaserScanNodelet::getMedianValue(const std::vector<float>& window) {
    if (window.empty()) return std::numeric_limits<float>::infinity();
    
    std::vector<float> sorted_window = window;
    std::nth_element(sorted_window.begin(), 
                     sorted_window.begin() + sorted_window.size()/2, 
                     sorted_window.end());
    return sorted_window[sorted_window.size()/2];
  }

  bool PointCloudToLaserScanNodelet::isOutlier(const std::vector<float>& ranges, int index, float range) {
    if (!std::isfinite(range)) return true;
    
    int valid_neighbors = 0;
    const int half_window = std::max(1, min_neighbors_ / 2);
    
    for (int i = std::max(0, index - half_window); 
         i <= std::min((int)ranges.size() - 1, index + half_window); ++i) {
      if (i != index && std::isfinite(ranges[i])) {
        float diff = std::abs(ranges[i] - range);
        if (diff < outlier_threshold_) {
          valid_neighbors++;
        }
      }
    }
    
    return valid_neighbors < min_neighbors_;
  }

  void PointCloudToLaserScanNodelet::denoiseLaserScan(std::vector<float>& ranges)
  {
    if (!enable_denoising_ || ranges.empty()) return;
    
    const int n = ranges.size();
    const int half_window = std::max(1, median_filter_window_ / 2);
    
    temp_scan_buffer_.resize(n);
    valid_flags_.resize(n);
    
    for (int i = 0; i < n; ++i) {
      std::vector<float> window;
      window.reserve(median_filter_window_);
      
      for (int j = i - half_window; j <= i + half_window; ++j) {
        int idx = j;
        if (idx < 0) idx = -idx;
        if (idx >= n) idx = 2 * n - idx - 2;
        
        if (idx >= 0 && idx < n && std::isfinite(ranges[idx])) {
          window.push_back(ranges[idx]);
        }
      }
      
      if (window.size() >= 3) {
        temp_scan_buffer_[i] = getMedianValue(window);
        valid_flags_[i] = true;
      } else {
        temp_scan_buffer_[i] = ranges[i];
        valid_flags_[i] = std::isfinite(ranges[i]);
      }
    }

    for (int i = 0; i < n; ++i) {
      if (valid_flags_[i] && isOutlier(temp_scan_buffer_, i, temp_scan_buffer_[i])) {
        temp_scan_buffer_[i] = std::numeric_limits<float>::infinity();
      }
    }
    
    ranges = temp_scan_buffer_;
  }

  void PointCloudToLaserScanNodelet::cloudCb(const sensor_msgs::PointCloud2ConstPtr &cloud_msg)
  {
    const auto tic = std::chrono::steady_clock::now();
    
    sensor_msgs::PointCloud2ConstPtr cloud_to_process = cloud_msg;
    
    // IMU变换，只在pitch变化时才变换
    if (use_tf_ && pitch_transform_needed_) {
      if (!pcl_cloud_) {
        pcl_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);
        pcl_cloud_->reserve(100000);
      }
      
      pcl::fromROSMsg(*cloud_msg, *pcl_cloud_);
      
      const float cos_pitch = std::cos(imu_pitch_);
      const float sin_pitch = std::sin(imu_pitch_);
      
      for (auto& point : pcl_cloud_->points) {
        float x = point.x;
        float z = point.z;
        point.x = cos_pitch * x + sin_pitch * z;
        point.z = -sin_pitch * x + cos_pitch * z;
      }
      
      if (!output_cloud_msg_) {
        output_cloud_msg_.reset(new sensor_msgs::PointCloud2);
      }
      pcl::toROSMsg(*pcl_cloud_, *output_cloud_msg_);
      output_cloud_msg_->header = cloud_msg->header;
      cloud_to_process = output_cloud_msg_;
      
      last_pitch_cache_ = imu_pitch_;
      pitch_transform_needed_ = false;
    }

    sensor_msgs::LaserScan output;
    output.header = cloud_to_process->header;
    if (!target_frame_.empty()) {
      output.header.frame_id = target_frame_;
    }

    output.angle_min = angle_min_;
    output.angle_max = angle_max_;
    output.angle_increment = angle_increment_;
    output.time_increment = 0.0;
    output.scan_time = scan_time_;
    output.range_min = range_min_;
    output.range_max = range_max_;

    const uint32_t ranges_size = angle_lookup_->ranges_size;
    
    const double default_range = use_inf_ ? 
        std::numeric_limits<double>::infinity() : output.range_max + inf_epsilon_;
    memory_pool_->resize(ranges_size, default_range);
    auto& ranges = memory_pool_->ranges_buffer;
    auto& void_flags = memory_pool_->void_flags_buffer;

    sensor_msgs::PointCloud2ConstPtr cloud_out;
    sensor_msgs::PointCloud2Ptr cloud;

    // Transform cloud if necessary
    if (!(output.header.frame_id == cloud_to_process->header.frame_id)) {
      try {
        cloud.reset(new sensor_msgs::PointCloud2);
        tf2_->transform(*cloud_to_process, *cloud, target_frame_, ros::Duration(tolerance_));
        cloud_out = cloud;
      }
      catch (tf2::TransformException &ex) {
        NODELET_ERROR_STREAM("Transform failure: " << ex.what());
        return;
      }
    } else {
      cloud_out = cloud_to_process;
    }

    const bool has_regions = (!slope_regions_.empty() || !narrow_regions_.empty());

    if (!use_step_)
    {
      for(sensor_msgs::PointCloud2ConstIterator<float> 
        iter_x(*cloud_out, "x"), iter_y(*cloud_out, "y"), iter_z(*cloud_out, "z");
        iter_x != iter_x.end();
        ++iter_x, ++iter_y, ++iter_z)
      {
        if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y) || !std::isfinite(*iter_z)) {
          continue;
        }

        if (*iter_z > max_height_ || *iter_z < min_height_) {
          continue;
        }

        const double range_sq = (*iter_x) * (*iter_x) + (*iter_y) * (*iter_y);
        if (range_sq > range_max_sq_ || range_sq < range_min_sq_) {
          continue;
        }

        const int index = angle_lookup_->getIndex(*iter_y, *iter_x);
        if (index < 0) continue;

        const double range = std::sqrt(range_sq);

        if (range < ranges[index]) {
          ranges[index] = range;
        }

        // 区域检查
        if (has_regions && range_sq > cut_dist_sq_ && !void_flags[index]) {
          
          geometry_msgs::PointStamped laser_point;
          laser_point.header.frame_id = cloud_to_process->header.frame_id;
          laser_point.header.stamp = ros::Time(0);
          laser_point.point.x = ranges[index] * cos(output.angle_min + index * output.angle_increment);
          laser_point.point.y = ranges[index] * sin(output.angle_min + index * output.angle_increment);
          laser_point.point.z = 0.0;

          geometry_msgs::PointStamped map_point;
          try {
            tf2_->transform(laser_point, map_point, "map");
          }
          catch (tf2::TransformException& ex) {
            continue;
          }

          bool in_void_region = false;
          
          // 检查斜坡区域
          for(int i = 0; i < slope_regions_.size(); i++) {
            bool inside = slope_regions_[i].contains(map_point.point.x, map_point.point.y);
            if(inside) {
              in_void_region = true;
              break;
            }
          }
          
          // 检查窄道区域
          if (!in_void_region) {
            for(int i = 0; i < narrow_regions_.size(); i++) {
              bool inside = narrow_regions_[i].contains(map_point.point.x, map_point.point.y);
              if(inside && !dynamic_params_.lidar_void_obstacle) {
                in_void_region = true;
                break;
              }
            }
          }
          
          void_flags[index] = in_void_region;
        }
      }
    }
    else 
    {
      int count = 0;
      size_t step = 1;
      size_t total_points = cloud_out->width * cloud_out->height;
      
      for(sensor_msgs::PointCloud2ConstIterator<float> 
        iter_x(*cloud_out, "x"), iter_y(*cloud_out, "y"), iter_z(*cloud_out, "z");
        count < total_points;
        iter_x = iter_x + step, iter_y = iter_y + step, iter_z = iter_z + step, count += step)
      {
        if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y) || !std::isfinite(*iter_z)) {
          continue;
        }

        if (*iter_z > max_height_ || *iter_z < min_height_) {
          continue;
        }

        const double range_sq = (*iter_x) * (*iter_x) + (*iter_y) * (*iter_y);
        if (range_sq > range_max_sq_ || range_sq < range_min_sq_) {
          continue;
        }

        const int index = angle_lookup_->getIndex(*iter_y, *iter_x);
        if (index < 0) continue;

        const double range = std::sqrt(range_sq);

        if (range < ranges[index]) {
          ranges[index] = range;
        }

        // 区域检查
        if (has_regions && range_sq > cut_dist_sq_ && !void_flags[index]) {
          
          geometry_msgs::PointStamped laser_point;
          laser_point.header.frame_id = cloud_to_process->header.frame_id;
          laser_point.header.stamp = ros::Time(0);
          laser_point.point.x = ranges[index] * cos(output.angle_min + index * output.angle_increment);
          laser_point.point.y = ranges[index] * sin(output.angle_min + index * output.angle_increment);
          laser_point.point.z = 0.0;

          geometry_msgs::PointStamped map_point;
          try {
            tf2_->transform(laser_point, map_point, "map");
          }
          catch (tf2::TransformException& ex) {
            continue;
          }

          bool in_void_region = false;
          
          // 检查斜坡区域
          for(int i = 0; i < slope_regions_.size(); i++) {
            bool inside = slope_regions_[i].contains(map_point.point.x, map_point.point.y);
            if(inside) {
              in_void_region = true;
              break;
            }
          }
          
          // 检查窄道区域
          if (!in_void_region) {
            for(int i = 0; i < narrow_regions_.size(); i++) {
              bool inside = narrow_regions_[i].contains(map_point.point.x, map_point.point.y);
              if(inside && !dynamic_params_.lidar_void_obstacle) {
                in_void_region = true;
                break;
              }
            }
          }
          
          void_flags[index] = in_void_region;
        }
      }
    }
    

    output.ranges.resize(ranges_size);
    for (uint32_t i = 0; i < ranges_size; ++i) {
      output.ranges[i] = void_flags[i] ? std::numeric_limits<double>::infinity() : ranges[i];
    }

    int valid_points_before = 0;
    for (uint32_t i = 0; i < ranges_size; ++i) {
      if (std::isfinite(output.ranges[i]) && output.ranges[i] < output.range_max) {
        valid_points_before++;
      }
    }
    
    // 去噪处理
    if (enable_denoising_) {
      denoiseLaserScan(output.ranges);
      
      int valid_points_after = 0;
      for (uint32_t i = 0; i < ranges_size; ++i) {
        if (std::isfinite(output.ranges[i]) && output.ranges[i] < output.range_max) {
          valid_points_after++;
        }
      }
    }
    
    pub_.publish(output);
    
    const auto toc = std::chrono::steady_clock::now();
    const double cost_ms = std::chrono::duration_cast<std::chrono::microseconds>(toc - tic).count() * 1e-3;
    
    // printf("[PointCloudToLaserScan] processing time: %.3f ms (scan points: %d)\n",
    //        cost_ms, valid_points_before);
  }

} // namespace pointcloud_to_laserscan

PLUGINLIB_EXPORT_CLASS(pointcloud_to_laserscan::PointCloudToLaserScanNodelet, nodelet::Nodelet)