#ifndef __YHS_CAN_CONTROL__CAN_CONCTROL_H__
#define __YHS_CAN_CONTROL__CAN_CONCTROL_H__

#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>
#include <cstring>
#include <string>
#include <vector>
#include <mutex>
#include <thread>
#include <memory>
#include <cmath>
#include <boost/filesystem.hpp>

#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/TwistStamped.h>
#include <tf/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "yhs_can_control/common/can_id.h"
#include "yhs_can_control/common/ultrasonic_monitor.h"

namespace can_control {

class CanControl {
public:
  CanControl();
  virtual ~CanControl();

  /**
   * @brief 启动 CAN 控制器
   * @return 启动成功返回 true，否则返回 false
   */
  bool Run();
  
  /**
   * @brief 停止 CAN 控制器
   */
  void Stop();

protected:
  /**
   * @brief 处理接收到的 CAN 帧
   *        纯虚函数：由派生类实现具体的协议解析逻辑
   * @param frame 输入的 CAN 帧
   */
  virtual void ProcessCanFrame(const can_frame& frame) = 0;
  
  /**
   * @brief 发送 CAN 帧
   * @param frame 要发送的 CAN 帧
   */
  bool SendData(const can_frame& frame);

  /**
   * @brief 发布里程计信息
   * @param vx 线速度 x 分量 (m/s)
   * @param vy 线速度 y 分量 (m/s)
   * @param vth 角速度 (rad/s)
   * @param dt 时间间隔 (s)
   */
  void PublishOdometry(double vx, double vy, double vth, double dt);

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::mutex mutex_;
  
  double imu_yaw_;          // 来自 IMU 的偏航角
  bool in_narrow_region_;   // 窄道标志

  double odom_x_;
  double odom_y_;
  double odom_th_;
  ros::Time last_odom_time_;

  std::string odom_frame_;
  std::string base_link_frame_;
  bool tf_used_;

private:
  bool InitSocket();
  void RecvLoop();
  bool WaitForCanFrame();

  void IsInNarrowRegionCallback(const std_msgs::Bool::ConstPtr& msg);
  void ImuCallback(const sensor_msgs::Imu::ConstPtr& msg);

  int can_socket_;
  std::string if_name_;
  bool is_running_;
  
  std::thread recv_thread_;
  std::thread cleanup_thread_;

  ros::Publisher odom_pub_;
  ros::Subscriber in_narrow_region_sub_;
  ros::Subscriber imu_sub_;

  std::unique_ptr<UltrasonicMonitor> ultrasonic_monitor_;

}; // class CanControl

} // namespace can_control

#endif