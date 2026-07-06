#include "yhs_can_control/chassis/fr_can_control.h"

namespace can_control {

FRCanControl::FRCanControl() : CanControl(), brake_percent_(0)
{
  private_nh_.param("wheel_base", wheel_base_, 0.6);

  ctrl_cmd_sub_ = nh_.subscribe<yhs_msgs::FrCtrlCmd>(
      "ctrl_cmd", 5, &FRCanControl::CtrlCmdCallback, this);
  
  io_cmd_sub_ = nh_.subscribe<yhs_msgs::FrIoCmd>(
      "fr_io_cmd", 5, &FRCanControl::IoCmdCallback, this);

  cmd_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>(
      "smoother_cmd_vel", 5, &FRCanControl::CmdCallback, this);

  brake_percent_sub_ = nh_.subscribe<std_msgs::Float32>(
      "brake_percent", 5, &FRCanControl::BrakePercentCallback, this);

  auto_torque_ctrl_cmd_sub_ = nh_.subscribe<yhs_msgs::FrAutoTorqueCtrlCmd>(
      "auto_Torque_ctrl_cmd", 5, &FRCanControl::AutoTorqueCtrlCmdCallback, this);

  remote_torque_ctrl_cmd_sub_ = nh_.subscribe<yhs_msgs::FrRemoteTorqueCtrlCmd>(
      "remote_Torque_ctrl_cmd", 5, &FRCanControl::RemoteTorqueCtrlCmdCallback, this);

  chassis_info_fb_pub_ = nh_.advertise<yhs_msgs::FrChassisInfoFb>("chassis_info_fb", 5);
}

void FRCanControl::ProcessCanFrame(const can_frame& frame)
{
  switch (frame.can_id)
  {
    // 控制反馈
    case FR_CTRL_FB_ID:
    {
      yhs_msgs::FrCtrlFb msg;

      msg.ctrl_fb_gear = frame.data[0] & 0x0f;
      msg.ctrl_fb_velocity = static_cast<float>(static_cast<unsigned int>(
          (frame.data[2] & 0x0f) << 12 | frame.data[1] << 4 | (frame.data[0] & 0xf0) >> 4
        )) / 1000;
      msg.ctrl_fb_steering = static_cast<float>(static_cast<short>(
          (frame.data[4] & 0x0f) << 12 | frame.data[3] << 4 | (frame.data[2] & 0xf0) >> 4
        )) / 100;
      msg.ctrl_fb_brake = (frame.data[4] & 0xf0) >> 4 | (frame.data[5] & 0x0f) << 4;
      msg.ctrl_fb_mode =  (frame.data[5] & 0x30) >> 4;
      msg.ctrl_fb_acc_running_mode =      frame.data[6] & 0x30;
      msg.ctrl_fb_energy_recovery_mode = (frame.data[6] & 0x0c) >> 2;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];

      if (crc == frame.data[7])
      {
        chassis_info_msg_.header.stamp = ros::Time::now();
        chassis_info_msg_.ctrl_fb = msg;
        chassis_info_fb_pub_.publish(chassis_info_msg_);

        // 如果档位是 R (Gear 2)，速度取反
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

    // 左后轮反馈
    case FR_WHEEL_LR_FB_ID:
    {
      yhs_msgs::FrLrWheelFb msg;
      msg.lr_wheel_fb_velocity = static_cast<float>(static_cast<float>(frame.data[1] << 8 | frame.data[0])) / 1000;
      msg.lr_wheel_fb_pulse = static_cast<int>(frame.data[5] << 24 | frame.data[4] << 16 | frame.data[3] << 8 | frame.data[2]);
      
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.lr_wheel_fb = msg;
      }
      break;
    }

    // 右后轮反馈
    case FR_WHEEL_RR_FB_ID:
    {
      yhs_msgs::FrRrWheelFb msg;
      msg.rr_wheel_fb_velocity = static_cast<float>(static_cast<short>(frame.data[1] << 8 | frame.data[0])) / 1000;
      msg.rr_wheel_fb_pulse = static_cast<int>(frame.data[5] << 24 | frame.data[4] << 16 | frame.data[3] << 8 | frame.data[2]);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.rr_wheel_fb = msg;
      }
      break;
    }

    // IO 反馈
    case FR_IO_FB_ID:
    {
      yhs_msgs::FrIoFb msg;
      msg.io_fb_enable = (frame.data[0] & 0x01);
      msg.io_fb_lower_beam_headlamp = (frame.data[1] & 0x01);
      msg.io_fb_upper_beam_headlamp = (frame.data[1] & 0x02);
      msg.io_fb_turn_lamp =      (frame.data[1] & 0x0c) >> 2;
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

      msg.io_fb_charge_dis = (frame.data[5] & 0x01);
      msg.io_fb_charge_en =  (frame.data[5] & 0x02);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.io_fb = msg;
      }
      break;
    }

    // 驱动电机 MCU 反馈
    case FR_DRIVE_MCU_FB_ID:
    {
      yhs_msgs::FrDriveMcuFb msg;
      msg.drive_mcu_ecode = static_cast<int>(frame.data[3] << 24 | frame.data[2] << 16 | frame.data[1] << 8 | frame.data[0]);
      msg.drive_mcu_torque = static_cast<int>(frame.data[5] << 8 | frame.data[4]);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.drive_mcu_fb = msg;
      }
      break;
    }

    // MCU 里程计反馈
    case FR_ODO_FB_ID:
    {
      yhs_msgs::FrOdoFb msg;
      msg.odo_fb_accumulative_mileage = static_cast<float>(static_cast<int>(
          frame.data[3] << 24 | frame.data[2] << 16 | frame.data[1] << 8 | frame.data[0]
        )) / 1000;
      msg.odo_fb_accumulative_angular = static_cast<float>(static_cast<int>(
          frame.data[7] << 24 | frame.data[6] << 16 | frame.data[5] << 8 | frame.data[4]
        )) / 1000;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.odo_fb = msg;
      }
      break;
    }

    // BMS 基本信息
    case FR_BMS_INFO_FB_ID:
    {
      yhs_msgs::FrBmsInfoFb msg;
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
    case FR_BMS_FLAG_INFO_FB_ID:
    {
      yhs_msgs::FrBmsFlagInfoFb msg;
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
      msg.bms_flag_info_short =    (frame.data[2] & 0x04);
      msg.bms_flag_info_ic_error = (frame.data[2] & 0x08);
      msg.bms_flag_info_lock_mos = (frame.data[2] & 0x10);

      msg.bms_flag_info_charge_state = (frame.data[2] & 0x60) >> 5;

      msg.reserved = (frame.data[2] & 0x80) >> 7 | (frame.data[3] & 0x0f) << 1;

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
    case FR_VEH_DIAG_FB_ID:
    {
      yhs_msgs::FrVehDiagFb msg;
      msg.veh_fb_fault_level = (frame.data[0] & 0x0f);
      msg.veh_fb_auto_spd_can_ctrl_cmd =   (frame.data[0] & 0x10);
      msg.veh_fb_auto_io_can_cmd =         (frame.data[0] & 0x20);
      msg.veh_fb_remote_trq_can_ctrl_cmd = (frame.data[0] & 0x40);
      msg.veh_fb_auto_trq_can_ctrl_cmd =   (frame.data[0] & 0x80);

      msg.veh_fb_eps_dis_online =   (frame.data[1] & 0x01);
      msg.veh_fb_eps_fault =        (frame.data[1] & 0x02);
      msg.veh_fb_eps_mosfet_ot =    (frame.data[1] & 0x04);
      msg.veh_fb_eps_warning =      (frame.data[1] & 0x08);
      msg.veh_fb_eps_dis_work =     (frame.data[1] & 0x10);
      msg.veh_fb_eps_over_current = (frame.data[1] & 0x20);

      msg.veh_fb_ehb_mcu_fault_fb = (frame.data[3] << 4) | ((frame.data[2] & 0xf0) >> 4);

      msg.veh_fb_drv_mcu_fault_fb = ((frame.data[5] & 0x0f) << 8) | (frame.data[4]);

      msg.veh_fb_aux_bms_dis_online =    (frame.data[5] & 0x10);
      msg.veh_fb_aux_scram =             (frame.data[5] & 0x20);
      msg.veh_fb_aux_remote_close =      (frame.data[5] & 0x40);
      msg.veh_fb_aux_remote_dis_online = (frame.data[5] & 0x80);
      msg.veh_fb_aux_reserve = frame.data[6] & 0x0f;
      
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.veh_diag_fb = msg;
      }
      break;
    }

    // EBOX 状态反馈
    case FR_EBOX_STATE_FB_ID1:
    {
      ebox_state_msg_.diag_ebox_chg_mos_h_tem_limt =   (frame.data[0] & 0x01);
      ebox_state_msg_.diag_ebox_chg_mos_h_tem_close =  (frame.data[0] & 0x02);
      ebox_state_msg_.diag_ebox_ebox_mos_h_tem_limt =  (frame.data[0] & 0x04);
      ebox_state_msg_.diag_ebox_ebox_mos_h_tem_close = (frame.data[0] & 0x08);

      ebox_state_msg_.diag_ebox_h_light_fault = (frame.data[1] & 0x01);
      ebox_state_msg_.diag_ebox_b_light_fault = (frame.data[1] & 0x02);
      ebox_state_msg_.diag_ebox_l_light_fault = (frame.data[1] & 0x04);
      ebox_state_msg_.diag_ebox_r_light_fault = (frame.data[1] & 0x08);
      break;
    }
    case FR_EBOX_STATE_FB_ID2:
    {
      ebox_state_msg_.mcu_48v_voltage = static_cast<float>(static_cast<unsigned short>(frame.data[1] << 8 | frame.data[0])) * 0.1;
      ebox_state_msg_.mcu_current =  static_cast<float>(static_cast<short>(frame.data[3] << 8 | frame.data[2])) * 0.1;
      ebox_state_msg_.ebox_current = static_cast<float>(static_cast<short>(frame.data[5] << 8 | frame.data[4])) * 0.1;
      ebox_state_msg_.cus_48v_voltage = static_cast<float>(static_cast<unsigned short>(frame.data[7] << 8 | frame.data[6])) * 0.1;
      break;
    }
    case FR_EBOX_STATE_FB_ID3:
    {
      ebox_state_msg_.cus_24v_voltage = static_cast<float>(static_cast<unsigned short>(frame.data[1] << 8 | frame.data[0])) * 0.1;
      ebox_state_msg_.cus_12v_voltage = static_cast<float>(static_cast<unsigned short>(frame.data[3] << 8 | frame.data[2])) * 0.1;
      ebox_state_msg_.bat_48v_voltage = static_cast<float>(static_cast<unsigned short>(frame.data[5] << 8 | frame.data[4])) * 0.1;
      ebox_state_msg_.ebox_mos_tem = static_cast<float>(static_cast<int>(frame.data[6]) - 50);
      ebox_state_msg_.chg_mos_tem =  static_cast<float>(static_cast<int>(frame.data[7]) - 50);

      chassis_info_msg_.ebox_state_fb = ebox_state_msg_;
    }

    default:
      break;
  }
}

void FRCanControl::BrakePercentCallback(const std_msgs::Float32::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(mutex_);

  float brake_percent = msg->data;
  if (brake_percent < 0.0f) {
    brake_percent = 0.0f;
  } else if (brake_percent > 100.0f) {
    brake_percent = 100.0f;
  }

  brake_percent_ = static_cast<unsigned char>(brake_percent + 0.5f);
}

void FRCanControl::IoCmdCallback(const yhs_msgs::FrIoCmd::ConstPtr& msg)
{
  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] = msg->io_cmd_enable;

  if (msg->io_cmd_lower_beam_headlamp) sendDataTemp[1] |= 0x01;
  if (msg->io_cmd_upper_beam_headlamp) sendDataTemp[1] |= 0x02;

  sendDataTemp[1] |= (msg->io_cmd_turn_lamp << 2);

  if (msg->io_cmd_braking_lamp)   sendDataTemp[1] |= 0x10;
  if (msg->io_cmd_clearance_lamp) sendDataTemp[1] |= 0x20;
  if (msg->io_cmd_fog_lamp)       sendDataTemp[1] |= 0x40;

  sendDataTemp[2] = msg->io_cmd_speaker;
  sendDataTemp[5] = msg->io_cmd_dis_charge;

  count++;
  if (count == 16) count = 0;
  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FR_IO_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void FRCanControl::CtrlCmdCallback(const yhs_msgs::FrCtrlCmd::ConstPtr& msg)
{
  const short angular = msg->ctrl_cmd_steering * 100;
  const unsigned short vel = msg->ctrl_cmd_velocity * 1000;
  const unsigned char gear = msg->ctrl_cmd_gear;
  const unsigned char brake = msg->ctrl_cmd_brake;

  // 速度负值保护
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
  if (count == 16) count = 0;
  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FR_CTRL_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void FRCanControl::CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
  auto ctrl_cmd_msg = boost::make_shared<yhs_msgs::FrCtrlCmd>();
  unsigned char brake_percent = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    brake_percent = brake_percent_;
  }

  ctrl_cmd_msg->ctrl_cmd_velocity = std::fabs(msg->twist.linear.x);
  ctrl_cmd_msg->ctrl_cmd_steering = msg->twist.angular.z / 3.14 * 180;
  // 前进档(4) 或 后退档(2)
  ctrl_cmd_msg->ctrl_cmd_gear = (msg->twist.linear.x > 0) ? 4 : 2;
  ctrl_cmd_msg->ctrl_cmd_brake = brake_percent;

  CtrlCmdCallback(ctrl_cmd_msg);
}

void FRCanControl::AutoTorqueCtrlCmdCallback(const yhs_msgs::FrAutoTorqueCtrlCmd::ConstPtr& msg)
{
  const short angular = msg->ctrl_cmd_steering * 100;
  const unsigned char gear = msg->ctrl_cmd_gear;
  const unsigned char acc_running_mode = msg->ctrl_cmd_acc_running_mode;
  const unsigned char energy_recovery_mode = msg->ctrl_cmd_energy_recovery_mode;
  const unsigned char acc_pedal_opening = msg->ctrl_cmd_acc_pedal_opening;
  const unsigned char brake = msg->ctrl_cmd_brake;

  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] |= (0x0f & gear);
  sendDataTemp[0] |= ((0x03 & acc_running_mode) << 4);
  sendDataTemp[0] |= ((0x03 & energy_recovery_mode) << 6);
  sendDataTemp[1] = acc_pedal_opening;
  sendDataTemp[2] = angular & 0xff;
  sendDataTemp[3] = (angular >> 8) & 0xff;
  sendDataTemp[4] = brake;

  count++;
  if (count == 16) count = 0;
  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FR_AUTO_TORQUE_CTRL_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void FRCanControl::RemoteTorqueCtrlCmdCallback(const yhs_msgs::FrRemoteTorqueCtrlCmd::ConstPtr& msg)
{
  const short angular = msg->ctrl_cmd_steering * 100;
  const unsigned char gear = msg->ctrl_cmd_gear;
  const unsigned char acc_running_mode = msg->ctrl_cmd_acc_running_mode;
  const unsigned char energy_recovery_mode = msg->ctrl_cmd_energy_recovery_mode;
  const unsigned char acc_pedal_opening = msg->ctrl_cmd_acc_pedal_opening;
  const unsigned char brake = msg->ctrl_cmd_brake;
  
  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] |= (0x0f & gear);
  sendDataTemp[0] |= ((0x03 & acc_running_mode) << 4);
  sendDataTemp[0] |= ((0x03 & energy_recovery_mode) << 6);
  sendDataTemp[1] = acc_pedal_opening;
  sendDataTemp[2] = angular & 0xff;
  sendDataTemp[3] = (angular >> 8) & 0xff;
  sendDataTemp[4] = brake;
  
  count++;
  if (count == 16) count = 0;
  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FR_REMOTE_TORQUE_CTRL_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

} // namespace can_control