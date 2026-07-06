#ifndef __YHS_CAN_CONTROL__DT_CAN_CONTROL_H__
#define __YHS_CAN_CONTROL__DT_CAN_CONTROL_H__

#include "yhs_can_control/common/can_control.h"
#include "yhs_msgs/DgtCtrlCmd.h"
#include "yhs_msgs/DgtIoCmd.h"
#include "yhs_msgs/DgtChassisInfoFb.h"
#include "yhs_msgs/DgtBmsFb.h"
#include "yhs_msgs/DgtBmsFlagFb.h"

namespace can_control {

class DTCanControl : public CanControl {
public:
  DTCanControl();
  ~DTCanControl() override = default;

protected:
  void ProcessCanFrame(const can_frame& frame) override;

private:
  void CtrlCmdCallback(const yhs_msgs::DgtCtrlCmd::ConstPtr& msg);
  void IoCmdCallback(const yhs_msgs::DgtIoCmd::ConstPtr& msg);
  void CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg);
  
  ros::Subscriber ctrl_cmd_sub_;
  ros::Subscriber io_cmd_sub_;
  ros::Subscriber cmd_sub_;

  ros::Publisher chassis_info_fb_pub_;

  yhs_msgs::DgtChassisInfoFb chassis_info_msg_;

}; // class DTCanControl

} // namespace can_control

#endif