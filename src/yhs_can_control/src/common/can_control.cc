#include "yhs_can_control/common/can_control.h"

#include <algorithm>

namespace can_control {

CanControl::CanControl() 
  : private_nh_("~"), 
    can_socket_(-1), 
    is_running_(false),
    imu_yaw_(88.0), // 88.0 默认无效值
    in_narrow_region_(false),
    odom_x_(0.0), odom_y_(0.0), odom_th_(0.0)
{
  private_nh_.param("odom_frame", odom_frame_, std::string("odom"));
  private_nh_.param("base_link_frame", base_link_frame_, std::string("base_link"));
  private_nh_.param("tfUsed", tf_used_, false);
  private_nh_.param("if_name", if_name_, std::string("can0"));

  // 超声波模块 (如果有配置参数则启用)
  if (private_nh_.hasParam("/ultrasonic")) {
    ultrasonic_monitor_ = std::unique_ptr<UltrasonicMonitor>(new UltrasonicMonitor(nh_));
  }

  odom_pub_ = nh_.advertise<nav_msgs::Odometry>("odom", 5);
  
  in_narrow_region_sub_ = nh_.subscribe<std_msgs::Bool>(
      "is_in_narrow_region", 1, &CanControl::IsInNarrowRegionCallback, this);
  
  imu_sub_ = nh_.subscribe<sensor_msgs::Imu>(
      "imu_data", 5, &CanControl::ImuCallback, this);

  last_odom_time_ = ros::Time::now();
}

CanControl::~CanControl()
{
  Stop();
}

bool CanControl::Run()
{
  if (!InitSocket()) return false;

  is_running_ = true;

  recv_thread_ = std::thread(&CanControl::RecvLoop, this);

  return true;
}

void CanControl::Stop()
{
  is_running_ = false;

  if (can_socket_ >= 0) {
    close(can_socket_);
    can_socket_ = -1;
  }

  if (recv_thread_.joinable()) recv_thread_.join();
}

bool CanControl::InitSocket()
{
  can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (can_socket_ < 0) {
    ROS_ERROR("Socket create failed: %s", std::strerror(errno));
    return false;
  }

  struct ifreq ifr;
  strncpy(ifr.ifr_name, if_name_.c_str(), IFNAMSIZ - 1);
  if (ioctl(can_socket_, SIOCGIFINDEX, &ifr) < 0) {
    ROS_ERROR("Interface %s not found: %s", if_name_.c_str(), std::strerror(errno));
    return false;
  }

  struct sockaddr_can addr;
  memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(can_socket_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    ROS_ERROR("Socket bind failed: %s", std::strerror(errno));
    return false;
  }
  return true;
}

bool CanControl::WaitForCanFrame()
{
  struct timeval tv = {0, 50000}; // 50ms timeout
  fd_set rdfs;
  FD_ZERO(&rdfs);
  FD_SET(can_socket_, &rdfs);

  int ret = select(can_socket_ + 1, &rdfs, NULL, NULL, &tv);
  if (ret == -1) {
    ROS_ERROR("Select error: %s", std::strerror(errno));
    return false;
  } else if (ret == 0) {
    ROS_WARN_THROTTLE(2.0, "Wait CAN timeout. Check connection/power.");
    return false;
  }
  return true;
}

bool CanControl::SendData(const can_frame& frame)
{
  int ret = write(can_socket_, &frame, sizeof(frame));
  if (ret <= 0) {
    ROS_ERROR_THROTTLE(1.0, "Send message failed: %s", std::strerror(errno));
    return false;
  }
  return true;
}

void CanControl::RecvLoop()
{
  struct can_frame frame;
  while (is_running_ && ros::ok()) {
    if (!WaitForCanFrame()) continue;

    if (read(can_socket_, &frame, sizeof(frame)) >= 0) {
      bool handled = false;
      if (ultrasonic_monitor_) {
        handled = ultrasonic_monitor_->ProcessFrame(frame);
      }

      if (!handled) {
        ProcessCanFrame(frame);
      }
    }
  }
}

void CanControl::PublishOdometry(double vx, double vy, double vth, double dt)
{
  double delta_x = (vx * cos(odom_th_) - vy * sin(odom_th_)) * dt;
  double delta_y = (vx * sin(odom_th_) + vy * cos(odom_th_)) * dt;
  double delta_th = vth * dt;

  odom_x_ += delta_x;
  odom_y_ += delta_y;

  if (std::abs(imu_yaw_ - 88.0) > 0.1) {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_th_ = imu_yaw_;
  } else {
    odom_th_ += delta_th;
  }

  ros::Time current_time = ros::Time::now();
  geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(odom_th_);

  if (tf_used_) {
    static tf::TransformBroadcaster odom_broadcaster;
    geometry_msgs::TransformStamped odom_trans;
    odom_trans.header.stamp = current_time;
    odom_trans.header.frame_id = odom_frame_;
    odom_trans.child_frame_id = base_link_frame_;
    odom_trans.transform.translation.x = odom_x_;
    odom_trans.transform.translation.y = odom_y_;
    odom_trans.transform.translation.z = 0.0;
    odom_trans.transform.rotation = odom_quat;
    odom_broadcaster.sendTransform(odom_trans);
  }

  nav_msgs::Odometry odom;
  odom.header.stamp = current_time;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_link_frame_;
  
  odom.pose.pose.position.x = odom_x_;
  odom.pose.pose.position.y = odom_y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = odom_quat;

  odom.twist.twist.linear.x = vx;
  odom.twist.twist.linear.y = vy;
  odom.twist.twist.angular.z = vth;
  
  odom.pose.covariance[0] = 0.1; 
  odom.pose.covariance[7] = 0.1; 
  odom.pose.covariance[35] = 0.2;
  odom.pose.covariance[14] = 1e10; 
  odom.pose.covariance[21] = 1e10; 
  odom.pose.covariance[28] = 1e10;

  odom_pub_.publish(odom);
}

void CanControl::IsInNarrowRegionCallback(const std_msgs::Bool::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  in_narrow_region_ = msg->data;
  
  if (ultrasonic_monitor_) {
    ultrasonic_monitor_->SetNarrowRegionState(in_narrow_region_);
  }
}

void CanControl::ImuCallback(const sensor_msgs::Imu::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  tf2::Quaternion q;
  tf2::fromMsg(msg->orientation, q);
  double roll, pitch;
  tf2::Matrix3x3(q).getRPY(roll, pitch, imu_yaw_);
}

} // namespace can_control