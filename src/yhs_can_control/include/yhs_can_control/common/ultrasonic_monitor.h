#ifndef __YHS_CAN_CONTROL__ULTRASONIC_MONITOR_H__
#define __YHS_CAN_CONTROL__ULTRASONIC_MONITOR_H__

#include <ros/ros.h>
#include <linux/can.h>
#include <vector>
#include <cmath>
#include <XmlRpcValue.h>
#include <sensor_msgs/LaserScan.h>

#include "yhs_msgs/Ultrasonic.h"
#include "yhs_can_control/common/can_id.h"

namespace can_control {

struct UlPoseParams {
  float x, y, z;
  float d_index; // 数据索引
  float p_index; // 物理位置索引
  float yaw;
  float min, max;
};

class UltrasonicMonitor {
public:
  explicit UltrasonicMonitor(ros::NodeHandle& nh);
  ~UltrasonicMonitor() = default;

  /**
   * @brief 处理并发布超声波数据
   * @param frame 输入的 CAN 帧
   * @return 如果该帧是超声波数据帧则返回 true，否则返回 false
   */
  bool ProcessFrame(const can_frame& frame);

  /**
   * @brief 设置是否处于狭窄区域状态
   */
  void SetNarrowRegionState(bool is_narrow);

private:
  void LoadParams(ros::NodeHandle& nh);
  void PublishMessages();

  ros::Publisher ultrasonic_pub_;
  ros::Publisher scan_pub_;

  std::vector<UlPoseParams> ul_pose_;
  unsigned short ultra_data_[8];
  bool data_updated_;
  bool in_narrow_region_;
  bool log_debug_;

}; // class UltrasonicMonitor

} // namespace can_control

#endif