#include "yhs_can_control/chassis/dt_can_control.h"

namespace can_control {

DTCanControl::DTCanControl() : CanControl()
{
  ctrl_cmd_sub_ = nh_.subscribe<yhs_msgs::DgtCtrlCmd>(
      "ctrl_cmd", 5, &DTCanControl::CtrlCmdCallback, this);
  
  io_cmd_sub_ = nh_.subscribe<yhs_msgs::DgtIoCmd>(
      "io_cmd", 5, &DTCanControl::IoCmdCallback, this);

  cmd_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>(
      "smoother_cmd_vel", 5, &DTCanControl::CmdCallback, this);

  chassis_info_fb_pub_ = nh_.advertise<yhs_msgs::DgtChassisInfoFb>("chassis_info_fb", 5);
}

void DTCanControl::ProcessCanFrame(const can_frame& frame)
{
  switch (frame.can_id)
  {
    // 控制反馈
    case DT_CTRL_FB_ID:
    {
      yhs_msgs::DgtCtrlFb msg;

      msg.ctrl_fb_target_gear = frame.data[0] & 0x0f;
      msg.ctrl_fb_linear = static_cast<float>(static_cast<short>(
          (frame.data[2] & 0x0f) << 12) | (frame.data[1] << 4) | ((frame.data[0] & 0xf0) >> 4
        )) / 1000.0;
      msg.ctrl_fb_angular = static_cast<float>(static_cast<short>(
          (frame.data[4] & 0x0f) << 12) | (frame.data[3] << 4) | ((frame.data[2] & 0xf0) >> 4
        )) / 100.0;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];

      if (crc == frame.data[7])
      {
        chassis_info_msg_.header.stamp = ros::Time::now();
        chassis_info_msg_.ctrl_fb = msg;
        chassis_info_fb_pub_.publish(chassis_info_msg_);

        double v = msg.ctrl_fb_linear;
        double vth = msg.ctrl_fb_angular / 180.0 * M_PI;

        ros::Time now = ros::Time::now();
        double dt = (now - last_odom_time_).toSec();
        last_odom_time_ = now;

        PublishOdometry(v, 0.0, vth, dt);
      }
      break;
    }

    // IO 反馈
    case DT_IO_FB_ID:
    {
      yhs_msgs::DgtIoFb msg;

      msg.io_fb_lamp_ctrl = (frame.data[0] & 0x01);
      msg.io_fb_unlock =    (frame.data[1] & 0x02);
      msg.io_fb_lower_beam_headlamp = (frame.data[1] & 0x01);
      msg.io_fb_upper_beam_headlamp = (frame.data[1] & 0x02);
      msg.io_fb_turn_lamp =      (frame.data[1] & 0xc0) >> 2;
      msg.io_fb_braking_lamp =   (frame.data[1] & 0x10);
      msg.io_fb_clearance_lamp = (frame.data[1] & 0x20);
      msg.io_fb_fog_lamp =       (frame.data[1] & 0x40);

      msg.io_fb_speaker = (frame.data[2] & 0x01);
    
      msg.io_fb_fl_impact_sensor = (frame.data[3] & 0x01);
      msg.io_fb_fm_impact_sensor = (frame.data[3] & 0x02);
      msg.io_fb_fr_impact_sensor = (frame.data[3] & 0x04);
      msg.io_fb_rl_impact_sensor = (frame.data[3] & 0x08);
      msg.io_fb_rm_impact_sensor = (frame.data[3] & 0x10);
      msg.io_fb_rr_impact_sensor = (frame.data[3] & 0x20);
      
      msg.io_fb_fl_drop_sensor = (frame.data[4] & 0x01);
      msg.io_fb_fm_drop_sensor = (frame.data[4] & 0x02);
      msg.io_fb_fr_drop_sensor = (frame.data[4] & 0x04);
      msg.io_fb_rl_drop_sensor = (frame.data[4] & 0x08);
      msg.io_fb_rm_drop_sensor = (frame.data[4] & 0x10);
      msg.io_fb_rr_drop_sensor = (frame.data[4] & 0x20);
      
      msg.io_fb_estop =        (frame.data[5] & 0x01);
      msg.io_fb_joypad_ctrl =  (frame.data[5] & 0x02);
      msg.io_fb_charge_state = (frame.data[5] & 0x04);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.io_fb = msg;
      }
      break;
    }

    // BMS 反馈
    case DT_BMS_FB_ID:
    {
      yhs_msgs::DgtBmsFb msg;

      msg.bms_fb_voltage = static_cast<float>(static_cast<unsigned short>((frame.data[1] << 8) | frame.data[0])) / 100.0;
      msg.bms_fb_current = static_cast<float>(static_cast<short>((frame.data[3] << 8) | frame.data[2])) / 100.0;
      msg.bms_fb_remaining_capacity = static_cast<float>(static_cast<unsigned short>((frame.data[5] << 8) | frame.data[4])) / 100.0;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
          chassis_info_msg_.bms_fb = msg;
      }
      break;
    }

    // BMS 标志位
    case DT_BMS_FLAG_FB_ID:
    {
      yhs_msgs::DgtBmsFlagFb msg;

      msg.bms_flag_fb_soc = frame.data[0];
      msg.bms_flag_fb_single_ov = (frame.data[1] & 0x01);
      msg.bms_flag_fb_single_uv = (frame.data[1] & 0x02);
      msg.bms_flag_fb_ov = (frame.data[1] & 0x04);
      msg.bms_flag_fb_uv = (frame.data[1] & 0x08);
      msg.bms_flag_fb_charge_ot = (frame.data[1] & 0x10);
      msg.bms_flag_fb_charge_ut = (frame.data[1] & 0x20);
      msg.bms_flag_fb_discharge_ot = (frame.data[1] & 0x40);
      msg.bms_flag_fb_discharge_ut = (frame.data[1] & 0x80);
      
      msg.bms_flag_fb_charge_oc =    (frame.data[2] & 0x01);
      msg.bms_flag_fb_discharge_oc = (frame.data[2] & 0x02);
      msg.bms_flag_fb_short =       (frame.data[2] & 0x04);
      msg.bms_flag_fb_ic_error =    (frame.data[2] & 0x08);
      msg.bms_flag_fb_lock_mos =    (frame.data[2] & 0x10);
      msg.bms_flag_fb_charge_flag = (frame.data[2] & 0x20);

      const float kTemperatureConversionFactor = 0.1;
      msg.bms_flag_fb_hight_temperature = static_cast<float>(static_cast<short>(
          frame.data[4] << 4 | frame.data[3] >> 4
        )) * kTemperatureConversionFactor;
      msg.bms_flag_fb_low_temperature = static_cast<float>(static_cast<short>(
          (frame.data[6] & 0x0f) << 8 | frame.data[5]
        )) * kTemperatureConversionFactor;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];

      if (crc == frame.data[7])
      {
        chassis_info_msg_.bms_flag_fb = msg;
      }
      break;
    }

    default:
      break;
  }
}

void DTCanControl::IoCmdCallback(const yhs_msgs::DgtIoCmd::ConstPtr& msg)
{
  static unsigned char count = 0;

  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  if (msg->io_cmd_lamp_ctrl) sendDataTemp[0] |= 0x01;
  if (msg->io_cmd_unlock)    sendDataTemp[0] |= 0x02;
  if (msg->io_cmd_lower_beam_headlamp) sendDataTemp[1] |= 0x01;
  if (msg->io_cmd_upper_beam_headlamp) sendDataTemp[1] |= 0x02;
  if (msg->io_cmd_turn_lamp == 1) sendDataTemp[1] |= 0x04;
  if (msg->io_cmd_turn_lamp == 2) sendDataTemp[1] |= 0x08;
  if (msg->io_cmd_braking_lamp)   sendDataTemp[1] |= 0x10;
  if (msg->io_cmd_clearance_lamp) sendDataTemp[1] |= 0x20;
  if (msg->io_cmd_fog_lamp)       sendDataTemp[1] |= 0x40;

  sendDataTemp[2] = msg->io_cmd_speaker;

  count++;
  if (count > 15) count = 0;

  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = DT_IO_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void DTCanControl::CtrlCmdCallback(const yhs_msgs::DgtCtrlCmd::ConstPtr& msg)
{
  const short linear = msg->ctrl_cmd_linear * 1000;
  const short angular = msg->ctrl_cmd_angular * 100;
  const unsigned char gear = msg->ctrl_cmd_gear;

  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);
  
  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] = sendDataTemp[0] | (0x0f & gear);
  sendDataTemp[0] = sendDataTemp[0] | (0xf0 & ((linear & 0x0f) << 4));
  sendDataTemp[1] = (linear >> 4) & 0xff;
  sendDataTemp[2] = sendDataTemp[2] | (0x0f & (linear >> 12));
  sendDataTemp[2] = sendDataTemp[2] | (0xf0 & ((angular & 0x0f) << 4));
  sendDataTemp[3] = (angular >> 4) & 0xff;
  sendDataTemp[4] = sendDataTemp[4] | (0x0f & (angular >> 12));

  count++;
  if (count > 15) count = 0;

  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = DT_CTRL_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void DTCanControl::CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
  auto ctrl_cmd_msg = boost::make_shared<yhs_msgs::DgtCtrlCmd>();
  ctrl_cmd_msg->ctrl_cmd_linear = msg->twist.linear.x;
  ctrl_cmd_msg->ctrl_cmd_angular = msg->twist.angular.z / 3.14 * 180; // rad -> deg
  ctrl_cmd_msg->ctrl_cmd_gear = 3;

  CtrlCmdCallback(ctrl_cmd_msg);
}

} // namespace can_control