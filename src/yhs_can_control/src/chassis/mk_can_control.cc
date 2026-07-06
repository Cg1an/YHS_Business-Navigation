#include "yhs_can_control/chassis/mk_can_control.h"

namespace can_control {

MKCanControl::MKCanControl() : CanControl()
{
  private_nh_.param("wheel_base", wheel_base_, 0.6);

  ctrl_cmd_sub_ = nh_.subscribe<yhs_msgs::MkCtrlCmd>(
      "ctrl_cmd", 5, &MKCanControl::CtrlCmdCallback, this);
  
  io_cmd_sub_ = nh_.subscribe<yhs_msgs::MkIoCmd>(
      "io_cmd", 5, &MKCanControl::IoCmdCallback, this);

  cmd_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>(
      "smoother_cmd_vel", 5, &MKCanControl::CmdCallback, this);

  chassis_info_fb_pub_ = nh_.advertise<yhs_msgs::MkChassisInfoFb>("chassis_info_fb", 5);
}

void MKCanControl::ProcessCanFrame(const can_frame& frame)
{
  switch (frame.can_id)
  {
    // 控制反馈
    case MK_CTRL_FB_ID:
    {
      yhs_msgs::MkCtrlFb msg;

      msg.ctrl_fb_gear = 0x0f & frame.data[0];
      msg.ctrl_fb_velocity = static_cast<float>(static_cast<unsigned int>(
          (frame.data[2] & 0x0f) << 12 | frame.data[1] << 4 | (frame.data[0] & 0xf0) >> 4
        )) / 1000;
      msg.ctrl_fb_steering = static_cast<float>(static_cast<short>(
          (frame.data[4] & 0x0f) << 12 | frame.data[3] << 4 | (frame.data[2] & 0xf0) >> 4
        )) / 100;
      msg.ctrl_fb_Brake = (frame.data[4] & 0xf0) >> 4 | (frame.data[5] & 0x0f) << 4;
      msg.ctrl_fb_mode =  (frame.data[5] & 0x30) >> 4;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];

      if (crc == frame.data[7])
      {
        chassis_info_msg_.header.stamp = ros::Time::now();
        chassis_info_msg_.ctrl_fb = msg;
        chassis_info_fb_pub_.publish(chassis_info_msg_);

        // 处理倒档情况 (Gear 2)
        double v = msg.ctrl_fb_velocity;
        if (msg.ctrl_fb_gear == 2) v = -v;

        double steering_rad = msg.ctrl_fb_steering / 180.0 * M_PI;
        double vth = v * std::tan(steering_rad) / wheel_base_;

        ros::Time now = ros::Time::now();
        double dt = (now - last_odom_time_).toSec();
        last_odom_time_ = now;

        PublishOdometry(v, 0.0, vth, dt);
      }
      break;
    }

    // IO 反馈
    case MK_IO_FB_ID:
    {
      yhs_msgs::MkIoFb msg;

      msg.io_fb_enable = (frame.data[0] & 0x01);
      msg.io_fb_upper_beam_headlamp = (frame.data[1] & 0x02);
      msg.io_fb_turn_lamp =    (frame.data[1] & 0x0c) >> 2;
      msg.io_fb_braking_lamp = (frame.data[1] & 0x10);
      msg.io_fb_speaker =      (frame.data[2] & 0x01);
      msg.io_fb_fm_impact_sensor = (frame.data[3] & 0x02);
      msg.io_fb_rm_impact_sensor = (frame.data[3] & 0x10);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.io_fb = msg;
      }
      break;
    }

    // BMS 反馈
    case MK_BMS_INFO_FB_ID:
    {
      yhs_msgs::MkBmsInfoFb msg;
      msg.bms_info_voltage = static_cast<float>(static_cast<short>(frame.data[1] << 8 | frame.data[0])) / 100;
      msg.bms_info_current = static_cast<float>(static_cast<short>(frame.data[3] << 8 | frame.data[2])) / 100;
      msg.bms_info_remaining_capacity = static_cast<float>(static_cast<unsigned short>(frame.data[5] << 8 | frame.data[4])) / 100;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.bms_info_fb = msg;
      }
      break;
    }

    // BMS 标志位
    case MK_BMS_FLAG_INFO_FB_ID:
    {
      yhs_msgs::MkBmsFlagInfoFb msg;
      msg.bms_flag_info_soc = frame.data[0];
      
      msg.bms_flag_info_single_ov = (frame.data[1] & 0x01);
      msg.bms_flag_info_single_uv = (frame.data[1] & 0x02);
      msg.bms_flag_info_ov = (frame.data[1] & 0x04);
      msg.bms_flag_info_uv = (frame.data[1] & 0x08);
      msg.bms_flag_info_charge_ot = (frame.data[1] & 0x10);
      msg.bms_flag_info_charge_ut = (frame.data[1] & 0x20);
      msg.bms_flag_info_discharge_ot = (frame.data[1] & 0x40);
      msg.bms_flag_info_discharge_ut = (frame.data[1] & 0x80);

      msg.bms_flag_info_charge_oc =    (frame.data[2] & 0x01);
      msg.bms_flag_info_discharge_oc = (frame.data[2] & 0x02);
      msg.bms_flag_info_short =       (frame.data[2] & 0x04);
      msg.bms_flag_info_ic_error =    (frame.data[2] & 0x08);
      msg.bms_flag_info_lock_mos =    (frame.data[2] & 0x10);
      msg.bms_flag_info_charge_flag = (frame.data[2] & 0x20);

      msg.bms_flag_info_hight_temperature = static_cast<float>(static_cast<short>(frame.data[4] << 4 | frame.data[3] >> 4)) / 10;
      msg.bms_flag_info_low_temperature = static_cast<float>(static_cast<short>((frame.data[6] & 0x0f) << 8 | frame.data[5])) / 10;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.bms_flag_info_fb = msg;
      }
      break;
    }

    // 车辆诊断
    case MK_VEH_DIAG_FB_ID:
    {
      yhs_msgs::MkVehDiagFb msg;
      msg.veh_fb_fault_level = 0x0f & frame.data[0];
      msg.veh_fb_auto_can_ctrl_cmd = (frame.data[0] & 0x10);
      msg.veh_fb_auto_io_can_cmd =   (frame.data[0] & 0x20);
      
      msg.veh_fb_eps_dis_on_line =  (frame.data[1] & 0x01);
      msg.veh_fb_eps_fault =        (frame.data[1] & 0x02);
      msg.veh_fb_eps_mosf_et_ot =   (frame.data[1] & 0x04);
      msg.veh_fb_eps_warning =      (frame.data[1] & 0x08);
      msg.veh_fb_eps_dis_work =     (frame.data[1] & 0x10);
      msg.veh_fb_eps_over_current = (frame.data[1] & 0x20);

      msg.veh_fb_ehb_ecu_fault =        (frame.data[2] & 0x10);
      msg.veh_fb_ehb_dis_on_line =      (frame.data[2] & 0x20);
      msg.veh_fb_ehb_work_model_fault = (frame.data[2] & 0x40);
      msg.veh_fb_ehb_dis_en =           (frame.data[2] & 0x80);
      msg.veh_fb_ehb_anguler_fault =    (frame.data[3] & 0x01);
      msg.veh_fb_ehb_ot =             (frame.data[3] & 0x02);
      msg.veh_fb_ehb_power_fault =    (frame.data[3] & 0x04);
      msg.veh_fb_ehb_sensor_abnomal = (frame.data[3] & 0x08);
      msg.veh_fb_ehb_motor_fault =    (frame.data[3] & 0x10);
      msg.veh_fb_ehb_oil_press_sensor_fault = (frame.data[3] & 0x20);
      msg.veh_fb_ehb_oil_fault =      (frame.data[3] & 0x40);

      msg.veh_fb_drv_mcu_dis_on_line = (frame.data[4] & 0x01);
      msg.veh_fb_drv_mcu_ot = (frame.data[4] & 0x02);
      msg.veh_fb_drv_mcu_ov = (frame.data[4] & 0x04);
      msg.veh_fb_drv_mcu_uv = (frame.data[4] & 0x08);
      msg.veh_fb_drv_mcu_short =   (frame.data[4] & 0x10);
      msg.veh_fb_drv_mcu_scram =   (frame.data[4] & 0x20);
      msg.veh_fb_drv_mcu_hall =    (frame.data[4] & 0x40);
      msg.veh_fb_drv_mcu_mosf_ef = (frame.data[4] & 0x80);

      msg.veh_fb_aux_bms_dis_on_line = (frame.data[5] & 0x10);
      msg.veh_fb_aux_scram = frame.data[5] & 0x20;
      msg.veh_fb_aux_remote_close = frame.data[5] & 0x40;
      msg.veh_fb_aux_remote_dis_on_line = frame.data[5] & 0x80;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.veh_diag_fb = msg;
      }
      break;
    }

    default:
      break;
  }
}

void MKCanControl::IoCmdCallback(const yhs_msgs::MkIoCmd::ConstPtr& msg)
{
  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] = msg->io_cmd_enable;

  if (msg->io_cmd_upper_beam_headlamp) sendDataTemp[1] |= 0x20;
  if (msg->io_cmd_turn_lamp == 1) sendDataTemp[1] |= 0x04;
  if (msg->io_cmd_turn_lamp == 2) sendDataTemp[1] |= 0x08;

  sendDataTemp[2] = msg->io_cmd_speaker;

  count++;
  if (count > 15) count = 0;

  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = MK_IO_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void MKCanControl::CtrlCmdCallback(const yhs_msgs::MkCtrlCmd::ConstPtr& msg)
{
  const unsigned short vel = msg->ctrl_cmd_velocity * 1000;
  const short angular = msg->ctrl_cmd_steering * 100;
  const unsigned char gear = msg->ctrl_cmd_gear;
  const unsigned char brake = msg->ctrl_cmd_Brake;

  if (msg->ctrl_cmd_velocity < 0) return;

  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] = sendDataTemp[0] | (0x0f & gear);
  sendDataTemp[0] = sendDataTemp[0] | (0xf0 & ((vel & 0x0f) << 4));
  sendDataTemp[1] = (vel >> 4) & 0xff;
  sendDataTemp[2] = sendDataTemp[2] | (0x0f & (vel >> 12));
  sendDataTemp[2] = sendDataTemp[2] | (0xf0 & ((angular & 0x0f) << 4));
  sendDataTemp[3] = (angular >> 4) & 0xff;
  sendDataTemp[4] = sendDataTemp[4] | (0xf0 & ((brake & 0x0f) << 4));
  sendDataTemp[4] = sendDataTemp[4] | (0x0f & (angular >> 12));
  sendDataTemp[5] = (brake >> 4) & 0x0f;

  count++;
  if (count > 15) count = 0;

  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = MK_CTRL_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void MKCanControl::CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
  auto ctrl_cmd_msg = boost::make_shared<yhs_msgs::MkCtrlCmd>();
  
  ctrl_cmd_msg->ctrl_cmd_velocity = std::fabs(msg->twist.linear.x);
  ctrl_cmd_msg->ctrl_cmd_steering = msg->twist.angular.z / 3.14 * 180; // rad -> deg
  // 后退为 2，前进为 4
  ctrl_cmd_msg->ctrl_cmd_gear = (msg->twist.linear.x < 0) ? 2 : 4;

  CtrlCmdCallback(ctrl_cmd_msg);
}

} // namespace can_control