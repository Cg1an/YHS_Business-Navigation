#ifndef __YHS_CAN_CONTROL__FR_CAN_CONTROL_H__
#define __YHS_CAN_CONTROL__FR_CAN_CONTROL_H__

#include "yhs_can_control/common/can_control.h"
#include "yhs_msgs/FrCtrlCmd.h"
#include "yhs_msgs/FrIoCmd.h"
#include "yhs_msgs/FrAutoTorqueCtrlCmd.h"
#include "yhs_msgs/FrRemoteTorqueCtrlCmd.h"
#include "yhs_msgs/FrChassisInfoFb.h"
#include "yhs_msgs/FrEboxStateFb.h"
#include <std_msgs/Float32.h>

namespace can_control {

class FRCanControl : public CanControl {
public:
  FRCanControl();
  ~FRCanControl() override = default;

protected:
  void ProcessCanFrame(const can_frame& frame) override;

private:
  void CtrlCmdCallback(const yhs_msgs::FrCtrlCmd::ConstPtr& msg);
  void IoCmdCallback(const yhs_msgs::FrIoCmd::ConstPtr& msg);
  void CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg);
  void BrakePercentCallback(const std_msgs::Float32::ConstPtr& msg);
  void AutoTorqueCtrlCmdCallback(const yhs_msgs::FrAutoTorqueCtrlCmd::ConstPtr& msg);
  void RemoteTorqueCtrlCmdCallback(const yhs_msgs::FrRemoteTorqueCtrlCmd::ConstPtr& msg);

  double wheel_base_;

  ros::Subscriber cmd_sub_;
  ros::Subscriber ctrl_cmd_sub_;
  ros::Subscriber io_cmd_sub_;
  ros::Subscriber brake_percent_sub_;
  ros::Subscriber auto_torque_ctrl_cmd_sub_;
  ros::Subscriber remote_torque_ctrl_cmd_sub_;

  ros::Publisher chassis_info_fb_pub_;

  yhs_msgs::FrChassisInfoFb chassis_info_msg_;
  yhs_msgs::FrEboxStateFb ebox_state_msg_;
  unsigned char brake_percent_;

}; // class FRCanControl

} // namespace can_control

#endif