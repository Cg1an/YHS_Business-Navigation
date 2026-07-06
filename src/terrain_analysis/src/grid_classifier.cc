#include "grid_classifier.hh"

GridClassifier::GridClassifier()
{
  nh_.param<std::string>("/grid_classifier/input_topic",  input_topic_,  input_topic_);
  nh_.param<std::string>("/grid_classifier/ground_topic", ground_topic_, ground_topic_);
  nh_.param<std::string>("/grid_classifier/obstacle_topic", obstacle_topic_, obstacle_topic_);

  nh_.param<float>("/grid_classifier/azimuth_bin_deg", azimuth_bin_deg_, azimuth_bin_deg_);
  nh_.param<float>("/grid_classifier/range_bin",       range_bin_,       range_bin_);
  nh_.param<float>("/grid_classifier/range_max",       range_max_,       range_max_);

  nh_.param<float>("/grid_classifier/robot_height", robot_height_, robot_height_);
  nh_.param<float>("/grid_classifier/min_rel_z",    min_rel_z_,    min_rel_z_);
  nh_.param<float>("/grid_classifier/max_rel_z",    max_rel_z_,    max_rel_z_);

  nh_.param<float>("/grid_classifier/range_thresh_base",  range_thresh_base_,  range_thresh_base_);
  nh_.param<float>("/grid_classifier/range_thresh_min",   range_thresh_min_,   range_thresh_min_);
  nh_.param<float>("/grid_classifier/range_thresh_slope", range_thresh_slope_, range_thresh_slope_);

  nh_.param<float>("/grid_classifier/step_up_thresh", step_up_thresh_, step_up_thresh_);
  nh_.param<float>("/grid_classifier/slope_thresh",   slope_thresh_,   slope_thresh_);
  nh_.param<float>("/grid_classifier/step_margin",    step_margin_,    step_margin_);

  nh_.param<int>("/grid_classifier/min_points_per_cell",     min_points_per_cell_,     min_points_per_cell_);
  nh_.param<float>("/grid_classifier/min_points_relax_dist", min_points_relax_dist_,   min_points_relax_dist_);

  nh_.param<bool>("/grid_classifier/publish_ground", publish_ground_, publish_ground_);

  nh_.param<float>("/grid_classifier/local_ground_half_size",      local_ground_half_size_,      local_ground_half_size_);
  nh_.param<float>("/grid_classifier/local_ground_percentile",     local_ground_percentile_,     local_ground_percentile_);
  nh_.param<float>("/grid_classifier/local_ground_reclass_thresh", local_ground_reclass_thresh_, local_ground_reclass_thresh_);

  nh_.param<float>("/grid_classifier/roi_radius", roi_radius_, roi_radius_);
  nh_.param<std::string>("/grid_classifier/target_frame", target_frame_, target_frame_);

  roi_radius_ = std::max(0.0f, roi_radius_);

  azimuth_bin_deg_ = std::max(0.01f, azimuth_bin_deg_);
  range_bin_       = std::max(1e-3f, range_bin_);
  range_max_       = std::max(range_bin_ * 4.0f, range_max_);

  inv_az_deg_    = 1.0f / azimuth_bin_deg_;
  inv_range_bin_ = 1.0f / range_bin_;

  az_bins_    = std::max(1,   static_cast<int>(std::ceil(360.0f * inv_az_deg_)));
  range_bins_ = std::max(4,   static_cast<int>(std::ceil(range_max_ * inv_range_bin_)));

  range_thresh_base_   = std::max(0.0f, range_thresh_base_);
  range_thresh_min_    = std::max(0.0f, range_thresh_min_);
  range_thresh_slope_  = std::max(0.0f, range_thresh_slope_);
  min_rel_z_           = std::max(0.0f, min_rel_z_);
  max_rel_z_           = std::max(0.0f, max_rel_z_);
  step_up_thresh_      = std::max(0.0f, step_up_thresh_);
  slope_thresh_        = std::max(0.0f, slope_thresh_);
  step_margin_         = std::max(0.0f, step_margin_);

  local_ground_half_size_      = std::max(0.1f, local_ground_half_size_);
  local_ground_percentile_     = std::min(std::max(local_ground_percentile_, 0.0f), 0.5f);
  local_ground_reclass_thresh_ = std::max(0.0f, local_ground_reclass_thresh_);

  sub_ = nh_.subscribe(input_topic_, 5, &GridClassifier::pointCloudCb, this);
  sub_set_region_ = nh_.subscribe("set_region", 1, &GridClassifier::setRegionCb, this);
  sub_dynamic_params_ = nh_.subscribe<yhs_msgs::DynamicParams>("dynamic_params", 10, 
                                      &GridClassifier::dynamicParamsCb, this);
  if (publish_ground_) {
    pub_ground_ = nh_.advertise<sensor_msgs::PointCloud2>(ground_topic_, 5);
  }
  pub_obstacle_ = nh_.advertise<sensor_msgs::PointCloud2>(obstacle_topic_, 5);

  nh_.param("/yhs_robot_params/avoid_obstacle/lidar_void_obstacle", lidar_void_obstacle_, true);
  dynamic_params_.lidar_void_obstacle = lidar_void_obstacle_;

  if (!target_frame_.empty()) {
    tf2_.reset(new tf2_ros::Buffer());
    tf2_listener_.reset(new tf2_ros::TransformListener(*tf2_));
  }

  cloud_ground_.reset(new pcl::PointCloud<pcl::PointXYZI>());
  cloud_obstacle_.reset(new pcl::PointCloud<pcl::PointXYZI>());

  grid_stats_.assign(az_bins_ * range_bins_, GridStatus{});
  edge_flag_.assign(az_bins_ * range_bins_, EdgeCell{});
  rb_touch_stamp_.assign(az_bins_ * range_bins_, 0);

  min_rb_per_az_.assign(az_bins_, INT_MAX);
  max_rb_per_az_.assign(az_bins_, -1);
  az_stamp_.assign(az_bins_, 0);
  used_az_.reserve(az_bins_);

  pc_cache_.reserve(120000);
  local_z_samples_.reserve(24000);
}

void GridClassifier::dynamicParamsCb(const yhs_msgs::DynamicParams::ConstPtr &msg)
{
  boost::mutex::scoped_lock lock(connect_mutex_);
  dynamic_params_ = *msg;
}

void GridClassifier::setRegionCb(const yhs_msgs::SetRegionConstPtr &msg)
{
  boost::mutex::scoped_lock lock(connect_mutex_);

  slope_regions_.clear();
  narrow_regions_.clear();
  slope_regions_.reserve(msg->slope_area.size());
  narrow_regions_.reserve(msg->narrow_area.size());
  
  for (const auto& slope : msg->slope_area) {
    slope_regions_.emplace_back(slope);
  }
  for (const auto& narrow : msg->narrow_area) {
    narrow_regions_.emplace_back(narrow);
  }
}

void GridClassifier::pointCloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
  boost::mutex::scoped_lock lock(connect_mutex_);
  const auto tic = std::chrono::steady_clock::now();
  ++frame_counter_;
  if (frame_counter_ == 0) frame_counter_ = 1;

  last_frame_id_ = msg->header.frame_id.empty() ? std::string("base_link") : msg->header.frame_id;

  cloud_ground_->points.clear();
  cloud_obstacle_->points.clear();
  local_z_samples_.clear();
  local_ground_estimate_z_ = std::numeric_limits<float>::quiet_NaN();
  used_az_.clear();

  const float lower_band = robot_height_ - min_rel_z_;
  const float upper_band = robot_height_ + max_rel_z_;
  const float half_robot_h = 0.5f * robot_height_;
  const float slope_limit = slope_thresh_;
  const float step_thresh = step_up_thresh_;
  const float step_margin = step_margin_;
  const float relax_dist2 = min_points_relax_dist_ * min_points_relax_dist_;
  const float rmax = range_max_;
  const float rmax2 = rmax * rmax;
  const float inv_az = inv_az_deg_;
  const float inv_dr = inv_range_bin_;
  const float deg_per_rad = rad2deg_;
  const float half_win = local_ground_half_size_;
  const float roi_r = roi_radius_;
  const float roi_r2 = roi_r * roi_r;

  // 统计 + 触达标记 + 收集局部 z
  sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

  pc_cache_.clear();
  pc_cache_.reserve(static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height));

  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
    const float x = *it_x, y = *it_y, z = *it_z;

    const float r2 = x * x + y * y;
    if (r2 > roi_r2) continue;

    if (fabsf(x) <= half_win && fabsf(y) <= half_win) {
      local_z_samples_.push_back(z);
    }

    float ang = fast_atan2f(y, x);
    if (ang < 0.0f) ang += 6.28318530718f; // 2*pi
    int az = static_cast<int>((ang * deg_per_rad) * inv_az);
    int rb = static_cast<int>(fast_sqrt(r2) * inv_dr);
    az = clampAz(az);
    rb = clampR(rb);

    const int idx = cellIndex(az, rb);
    grid_stats_[idx].touch(frame_counter_, z);

    rb_touch_stamp_[idx] = frame_counter_;

    if (az_stamp_[az] != frame_counter_) {
      az_stamp_[az] = frame_counter_;
      min_rb_per_az_[az] = rb;
      max_rb_per_az_[az] = rb;
      used_az_.push_back(az);
    } else {
      if (rb < min_rb_per_az_[az]) min_rb_per_az_[az] = rb;
      if (rb > max_rb_per_az_[az]) max_rb_per_az_[az] = rb;
    }

    pc_cache_.push_back(PointCache{ idx, rb, r2 });
  }

  // 无有效点
  if (pc_cache_.empty()) {
    sensor_msgs::PointCloud2 out_obs;
    pcl::toROSMsg(*cloud_obstacle_, out_obs);
    out_obs.header = msg->header;
    pub_obstacle_.publish(out_obs);

    if (publish_ground_) {
      sensor_msgs::PointCloud2 out_gnd;
      pcl::toROSMsg(*cloud_ground_, out_gnd);
      out_gnd.header = msg->header;
      pub_ground_.publish(out_gnd);
    }
    return;
  }

  // 局部地面估计
  if (!local_z_samples_.empty()) {
    local_ground_estimate_z_ = estimateLocalGroundZ(local_z_samples_, local_ground_percentile_);
  } else {
    local_ground_estimate_z_ = std::numeric_limits<float>::quiet_NaN();
  }

  // 径向相邻对检测
  for (int az : used_az_) {
    const int base = az * range_bins_;
    int rb_min = min_rb_per_az_[az];
    int rb_max = max_rb_per_az_[az];
    if (rb_max - rb_min < 1) continue;

    uint32_t stamp = frame_counter_;
    int prev_rb = rb_min;

    for (; prev_rb <= rb_max; ++prev_rb) {
      if (rb_touch_stamp_[base + prev_rb] == stamp) break;
    }
    if (prev_rb > rb_max) continue;

    for (int rb = prev_rb + 1; rb <= rb_max; ++rb) {
      int idx_curr = base + rb;
      if (rb_touch_stamp_[idx_curr] != stamp) continue;

      int idx_prev = base + (rb - 1);
      if (rb_touch_stamp_[idx_prev] != stamp) {
        prev_rb = rb;
        continue;
      }

      const GridStatus& gs_prev = grid_stats_[idx_prev];
      const GridStatus& gs_curr = grid_stats_[idx_curr];
      if (!gs_prev.valid(stamp) || !gs_curr.valid(stamp)) {
        prev_rb = rb;
        continue;
      }

      const float dz_min = gs_curr.min_z - gs_prev.min_z;
      const float dz_max = gs_curr.max_z - gs_prev.max_z;
      const float slope1 = dz_min * inv_dr;
      const float slope2 = dz_max * inv_dr;

      if ((dz_min > step_thresh) || (dz_max > step_thresh) ||
          (slope1 > slope_limit) || (slope2 > slope_limit)) {
        edge_flag_[idx_curr].set(stamp, 0x01);
      }
      prev_rb = rb;
    }
  }

  // 逐点分类
  cloud_obstacle_->points.reserve(pc_cache_.size() / 2);
  if (publish_ground_) cloud_ground_->points.reserve(pc_cache_.size() / 2);

  sensor_msgs::PointCloud2ConstIterator<float> it2_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it2_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it2_z(*msg, "z");

  size_t cache_i = 0;
  for (; it2_x != it2_x.end(); ++it2_x, ++it2_y, ++it2_z) {
    const float x = *it2_x, y = *it2_y, z = *it2_z;
    const float r2 = x * x + y * y;
    if (r2 > roi_r2) continue;

    const PointCache& pc = pc_cache_[cache_i++];
    const int idx = pc.idx;
    const int rb = pc.rb;
    const GridStatus& gs = grid_stats_[idx];

    const int min_pts_eff = (pc.r2 >= relax_dist2) ? 1 : std::max(1, min_points_per_cell_);
    if (gs.count < min_pts_eff) {
      if (publish_ground_) {
        pcl::PointXYZI q; q.x = x; q.y = y; q.z = z; q.intensity = 0.0f;
        cloud_ground_->points.push_back(q);
      }
      continue;
    }

    const float r = fast_sqrt(pc.r2);
    const float range_thresh_eff = std::max(range_thresh_min_, range_thresh_base_ - range_thresh_slope_ * r);
    const float range_in_cell = gs.max_z - gs.min_z;

    bool is_obstacle = false;

    if (range_in_cell > range_thresh_eff) {
      if (z > lower_band && z < upper_band) {
        is_obstacle = true;
      }
    } else {
      if (gs.min_z > half_robot_h) {
        if (z < upper_band) {
          is_obstacle = true;
        }
      }
    }

    if (!is_obstacle && edge_flag_[idx].has(frame_counter_, 0x01)) {
      if (rb > 0) {
        const GridStatus& gs_prev = grid_stats_[idx - 1];
        if (gs_prev.valid(frame_counter_) && (z > gs_prev.min_z + step_margin)) {
          is_obstacle = true;
        }
      } else {
        is_obstacle = true;
      }
    }

    if (is_obstacle) {
      pcl::PointXYZI q; q.x = x; q.y = y; q.z = z;
      q.intensity = std::max(0.0f, range_in_cell);
      cloud_obstacle_->points.push_back(q);
    } else if (publish_ground_) {
      pcl::PointXYZI q; q.x = x; q.y = y; q.z = z;
      q.intensity = z - gs.min_z;
      cloud_ground_->points.push_back(q);
    }
  }

  // 区域剔除
  const bool has_regions = (!slope_regions_.empty() || !narrow_regions_.empty());
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_obstacle_tf(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ground_tf(new pcl::PointCloud<pcl::PointXYZI>());

  if (has_regions) {
    bool use_tf = false;
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    std::string src_frame = msg->header.frame_id.empty() ? std::string("base_link") : msg->header.frame_id;
    std::string dst_frame = target_frame_;

    if (!dst_frame.empty() && tf2_) {
      try {
        geometry_msgs::TransformStamped tf_msg =
            tf2_->lookupTransform(dst_frame, src_frame, msg->header.stamp, ros::Duration(0.05));
        T = tf2::transformToEigen(tf_msg.transform);
        use_tf = true;
      } catch (const std::exception& e) {
        ROS_WARN_STREAM_THROTTLE(1.0, "[GridClassifier] TF lookup (" <<
            src_frame << " -> " << dst_frame << ") failed: " << e.what() <<
            " | publish in original frame.");
      }
    }

    if (use_tf) {
      Eigen::Matrix4f Tf = T.matrix().cast<float>();
      pcl::transformPointCloud(*cloud_obstacle_, *cloud_obstacle_tf, Tf);
      if (publish_ground_) pcl::transformPointCloud(*cloud_ground_, *cloud_ground_tf, Tf);
    } else {
      *cloud_obstacle_tf = *cloud_obstacle_;
      if (publish_ground_) *cloud_ground_tf = *cloud_ground_;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>());
    filtered->points.reserve(cloud_obstacle_tf->points.size());

    for (const auto& p : cloud_obstacle_tf->points) {
      bool in_void_region = false;

      for (size_t i = 0; i < slope_regions_.size(); ++i) {
        if (slope_regions_[i].contains(p.x, p.y)) { in_void_region = true; break; }
      }

      if (!in_void_region) {
        for (size_t i = 0; i < narrow_regions_.size(); ++i) {
          if (narrow_regions_[i].contains(p.x, p.y) && !dynamic_params_.lidar_void_obstacle) {
            in_void_region = true; break;
          }
        }
      }

      if (!in_void_region) filtered->points.push_back(p);
    }

    filtered->width = static_cast<uint32_t>(filtered->points.size());
    filtered->height = 1;
    cloud_obstacle_tf.swap(filtered);

    if (use_tf) {
      Eigen::Matrix4f Tf = T.matrix().cast<float>();
      pcl::transformPointCloud(*cloud_obstacle_tf, *cloud_obstacle_, Tf.inverse());
    } else {
      *cloud_obstacle_ = *cloud_obstacle_tf;
    }
  }

  // 发布障碍物点云和地面点云
  sensor_msgs::PointCloud2 out_obs;
  pcl::toROSMsg(*cloud_obstacle_, out_obs);
  out_obs.header.stamp = msg->header.stamp;
  out_obs.header.frame_id = msg->header.frame_id;
  pub_obstacle_.publish(out_obs);

  if (publish_ground_) {
      sensor_msgs::PointCloud2 out_gnd;
      pcl::toROSMsg(*cloud_ground_, out_gnd);
      out_gnd.header.stamp = msg->header.stamp;
      out_gnd.header.frame_id = msg->header.frame_id;
      pub_ground_.publish(out_gnd);
  }

  const auto toc = std::chrono::steady_clock::now();
  const double duration_ms =
      std::chrono::duration_cast<std::chrono::microseconds>(toc - tic).count() * 1e-3;

  // printf("[GridClassifier] In=%zu, Obs=%zu, Gnd=%zu, Time=%.1f ms, Local_z=%.3f\n",
  //         static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height),
  //         static_cast<size_t>(cloud_obstacle_->points.size()),
  //         static_cast<size_t>(cloud_ground_->points.size()),
  //         duration_ms,
  //         std::isnan(local_ground_estimate_z_) ? NAN : local_ground_estimate_z_);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "grid_classifier");
  GridClassifier node;
  ros::spin();
  return 0;
}
