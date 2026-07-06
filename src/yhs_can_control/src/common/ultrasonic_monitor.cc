#include "yhs_can_control/common/ultrasonic_monitor.h"

#include <iostream>
#include <limits>
#include <algorithm>

namespace can_control {

UltrasonicMonitor::UltrasonicMonitor(ros::NodeHandle& nh) 
  : in_narrow_region_(false), 
    data_updated_(false),
    log_debug_(false) {
  
  std::fill(std::begin(ultra_data_), std::end(ultra_data_), 0);

  nh.param("/yhs_can_control/log_ultra", log_debug_, false);

  ultrasonic_pub_ = nh.advertise<yhs_msgs::Ultrasonic>("ultrasonic", 5);
  scan_pub_ = nh.advertise<sensor_msgs::LaserScan>("scan3", 5);

  LoadParams(nh);
}

void UltrasonicMonitor::LoadParams(ros::NodeHandle& nh) {
  ul_pose_.clear();
  XmlRpc::XmlRpcValue ul_param;
  
  if (nh.getParam("/ultrasonic", ul_param)) {
    if (ul_param.getType() == XmlRpc::XmlRpcValue::TypeStruct) {
      for (auto it = ul_param.begin(); it != ul_param.end(); ++it) {
        UlPoseParams pose;
        XmlRpc::XmlRpcValue &values = it->second;
        
        // 校验参数格式 (必须是包含8个数值的数组)
        if (values.size() != 8 || values.getType() != XmlRpc::XmlRpcValue::TypeArray) {
          ROS_WARN_STREAM("Invalid value for key " << it->first << ", skipping...");
          continue;
        }

        // 提取参数：x, y, z, d_index(方位索引), p_index(探头索引), yaw(预留), min(最小距), max(最大距)
        pose.x = static_cast<double>(values[0]);
        pose.y = static_cast<double>(values[1]);
        pose.z = static_cast<double>(values[2]);
        pose.d_index = static_cast<double>(values[3]);
        pose.p_index = static_cast<double>(values[4]);
        // values[5] 是原始yaw，但下面的逻辑会重新计算覆盖它
        pose.min = static_cast<double>(values[6]);
        pose.max = static_cast<double>(values[7]);
        
        ul_pose_.push_back(pose);
      }

      // 计算每个探头的 Yaw 角
      for (auto &pose : ul_pose_) {
        pose.yaw = std::atan2(pose.y, pose.x) * 180 / M_PI;

        int d_idx = static_cast<int>(pose.d_index);
        if (d_idx == 0 || d_idx == 7)
          pose.yaw = 180 - pose.yaw;
        else if (d_idx == 1 || d_idx == 2)
          pose.yaw = 180 + pose.yaw;
        else if (d_idx == 3 || d_idx == 4)
          pose.yaw = 360 - pose.yaw;
      }
      
      ROS_INFO("UltrasonicMonitor: Loaded %lu sensor configurations.", ul_pose_.size());
    } else {
      ROS_ERROR("Parameter '/ultrasonic' is not of type 'Struct'");
    }
  } else {
    ROS_WARN("Failed to retrieve parameter '/ultrasonic'. Ultrasonic monitor will handle raw data but not scan/pose.");
  }
}

void UltrasonicMonitor::SetNarrowRegionState(bool is_narrow) {
  in_narrow_region_ = is_narrow;
}

bool UltrasonicMonitor::ProcessFrame(const can_frame& frame) {
  // 过滤 CAN ID，只处理超声波相关的两帧
  if (frame.can_id != ULTRASONIC_FB_ID1 && 
      frame.can_id != ULTRASONIC_FB_ID2) {
    return false;
  }

  // 计算偏移量：0x98C4E8EF 对应前4个数据(0-3)，0x98C4E9EF 对应后4个数据(4-7)
  int offset = (frame.can_id == ULTRASONIC_FB_ID2) ? 4 : 0;

  // 解析 CAN 数据
  ultra_data_[0 + offset] = (unsigned short)((frame.data[1] & 0x0f) << 8 | frame.data[0]);
  ultra_data_[1 + offset] = (unsigned short)(frame.data[2] << 4 | ((frame.data[1] & 0xf0) >> 4));
  
  ultra_data_[2 + offset] = (unsigned short)((frame.data[4] & 0x0f) << 8 | frame.data[3]);
  ultra_data_[3 + offset] = (unsigned short)(frame.data[5] << 4 | ((frame.data[4] & 0xf0) >> 4));

  if (log_debug_ && offset == 4) {
    std::cout << "--------------------------" << std::endl;
    for (int i = 0; i < 8; ++i) {
      std::cout << "ultra_data[" << i << "]: " << ultra_data_[i] << std::endl;
    }
    std::cout << "--------------------------" << std::endl;
  }

  if (offset == 4) {
    PublishMessages();
  }

  return true;
}

void UltrasonicMonitor::PublishMessages() {
  yhs_msgs::Ultrasonic ultra_msg;

  sensor_msgs::LaserScan scan;
  scan.header.stamp = ros::Time::now();
  scan.header.frame_id = "ul_link";
  scan.angle_min = -3.14;
  scan.angle_max = 3.14;
  scan.angle_increment = 0.175; // 约 10 度
  scan.scan_time = 0.1;         // 10Hz
  scan.time_increment = scan.scan_time / 36.0;
  scan.range_min = 0.0;
  scan.range_max = 5.0;

  // 预设 36 个点 (360度 / 10度)
  scan.ranges.assign(36, std::numeric_limits<float>::infinity());
  scan.intensities.assign(36, 0.0);

  // 遍历配置的探头，填充 Ultrasonic 消息并计算 Scan
  for (size_t i = 0; i < ul_pose_.size(); ++i) {
    // 计算该探头在 Scan 中的索引
    // yaw / 360 * 36 -> 归一化到 0-35 的索引
    unsigned int yaw_index = static_cast<unsigned int>(ul_pose_[i].yaw / 360.0 * 36.0);
    if (yaw_index >= 36) yaw_index = 0;

    int d_index = static_cast<int>(ul_pose_[i].d_index); // 方位
    int p_index = static_cast<int>(ul_pose_[i].p_index); // 数据源索引

    if (p_index < 0 || p_index >= 8) continue;

    // 获取距离值 (单位：米)
    float raw_dist = (float)ultra_data_[p_index] / 1000.0f;
    
    // 计算 range
    // 几何关系：安装位置的模长 + 测量距离
    float sensor_origin_dist = std::hypot(ul_pose_[i].x, ul_pose_[i].y);
    float calculated_range = sensor_origin_dist + raw_dist;

    // 过滤无效数据
    float max_limit = ul_pose_[i].max + sensor_origin_dist;
    float min_limit = ul_pose_[i].min + sensor_origin_dist;

    if (calculated_range > max_limit || calculated_range < min_limit) {
      calculated_range = std::numeric_limits<float>::infinity();
    }

    scan.ranges[yaw_index] = calculated_range;

    switch (d_index) {
      case 0: ultra_msg.front_right = ultra_data_[p_index]; break;
      case 1: ultra_msg.front_left  = ultra_data_[p_index]; break;
      case 2: ultra_msg.left_front  = ultra_data_[p_index]; break;
      case 3: ultra_msg.left_rear   = ultra_data_[p_index]; break;
      case 4: ultra_msg.rear_left   = ultra_data_[p_index]; break;
      case 5: ultra_msg.rear_right  = ultra_data_[p_index]; break;
      case 6: ultra_msg.right_rear  = ultra_data_[p_index]; break;
      case 7: ultra_msg.right_front = ultra_data_[p_index]; break;
      default: break;
    }
  }

  ultrasonic_pub_.publish(ultra_msg);

  if (!in_narrow_region_) {
    scan_pub_.publish(scan);
  }
}

} // namespace can_control