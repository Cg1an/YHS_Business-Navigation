#ifndef __YHS_CAN_CONTROL__MK_CAN_CONTROL_H__
#define __YHS_CAN_CONTROL__MK_CAN_CONTROL_H__

#include "yhs_can_control/common/can_control.h"
#include "yhs_msgs/MkCtrlCmd.h"
#include "yhs_msgs/MkIoCmd.h"
#include "yhs_msgs/MkChassisInfoFb.h"

namespace can_control {

class MKCanControl : public CanControl {
public:
  MKCanControl();
  ~MKCanControl() override = default;

protected:
  void ProcessCanFrame(const can_frame& frame) override;

private:
  void CtrlCmdCallback(const yhs_msgs::MkCtrlCmd::ConstPtr& msg);
  void IoCmdCallback(const yhs_msgs::MkIoCmd::ConstPtr& msg);
  void CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg);

  double wheel_base_;

  ros::Subscriber ctrl_cmd_sub_;
  ros::Subscriber io_cmd_sub_;
  ros::Subscriber cmd_sub_;

  ros::Publisher chassis_info_fb_pub_;

  yhs_msgs::MkChassisInfoFb chassis_info_msg_;

}; // class MKCanControl

} // namespace can_control

#endif