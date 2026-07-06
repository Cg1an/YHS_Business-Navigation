#ifndef __YHS_CAN_CONTROL__FW_CAN_CONTROL_H__
#define __YHS_CAN_CONTROL__FW_CAN_CONTROL_H__

#include "yhs_can_control/common/can_control.h"
#include "yhs_msgs/FwCtrlCmd.h"
#include "yhs_msgs/FwMotorCmd.h"
#include "yhs_msgs/FwSteeringCtrlCmd.h"
#include "yhs_msgs/FwIoCmd.h"
#include "yhs_msgs/FwChassisInfoFb.h"
#include "std_msgs/Float32.h"

namespace can_control {

class FWCanControl : public CanControl {
public:
  FWCanControl();
  ~FWCanControl() override = default;

protected:
  void ProcessCanFrame(const can_frame& frame) override;

private:
  void CtrlCmdCallback(const yhs_msgs::FwCtrlCmd::ConstPtr& msg);
  void IoCmdCallback(const yhs_msgs::FwIoCmd::ConstPtr& msg);
  void CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg);
  void MotorCmdCallback(const yhs_msgs::FwMotorCmd::ConstPtr& msg);
  void SteeringCtrlCmdCallback(const yhs_msgs::FwSteeringCtrlCmd::ConstPtr& msg);

  int CalculatePulseDiff(int current_pulse, int last_pulse);
  bool AllWheelsInitialized();
  void UpdateRevolutions();
  
  ros::Subscriber cmd_sub_;
  ros::Subscriber ctrl_cmd_sub_;
  ros::Subscriber motor_cmd_sub_;
  ros::Subscriber steering_ctrl_cmd_sub_;
  ros::Subscriber io_cmd_sub_;

  ros::Publisher chassis_info_fb_pub_;
  ros::Publisher angular_pub_;
  ros::Publisher linear_pub_;

  yhs_msgs::FwChassisInfoFb chassis_info_msg_;

  std::vector<int> current_pulses_;
  std::vector<int> last_pulses_;
  std::vector<bool> updated_;
  std::vector<float> steering_angles_;
  bool all_initialized_;

}; // class FWCanControl

} // namespace can_control

#endif