#include "yhs_can_control/chassis/fw_can_control.h"

namespace can_control {

FWCanControl::FWCanControl() 
    : CanControl(),
      all_initialized_(false)
{
  ctrl_cmd_sub_ = nh_.subscribe<yhs_msgs::FwCtrlCmd>(
      "ctrl_cmd", 5, &FWCanControl::CtrlCmdCallback, this);

  motor_cmd_sub_ = nh_.subscribe<yhs_msgs::FwMotorCmd>(
      "motor_cmd", 5, &FWCanControl::MotorCmdCallback, this);
  
  steering_ctrl_cmd_sub_ = nh_.subscribe<yhs_msgs::FwSteeringCtrlCmd>(
      "fw_steering_ctrl_cmd", 5, &FWCanControl::SteeringCtrlCmdCallback, this);
  
  io_cmd_sub_ = nh_.subscribe<yhs_msgs::FwIoCmd>(
      "io_cmd", 5, &FWCanControl::IoCmdCallback, this);

  cmd_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>(
      "smoother_cmd_vel", 5, &FWCanControl::CmdCallback, this);

  chassis_info_fb_pub_ = nh_.advertise<yhs_msgs::FwChassisInfoFb>("chassis_info_fb", 5);
  angular_pub_ = nh_.advertise<std_msgs::Float32>("angular", 5);
  linear_pub_ = nh_.advertise<std_msgs::Float32>("linear", 5);

  current_pulses_.resize(4, 0);
  last_pulses_.resize(4, -1);
  steering_angles_.resize(4, 0);
  updated_.resize(4, false);
}

void FWCanControl::ProcessCanFrame(const can_frame& frame)
{
  switch (frame.can_id)
  {
    // 控制反馈 (Gear 6)
    case FW_CTRL_FB_ID:
    {
      yhs_msgs::FwCtrlFb msg;
      msg.ctrl_fb_gear = 0x0f & frame.data[0];
      msg.ctrl_fb_x_linear = static_cast<float>(static_cast<short>(
          (frame.data[2] & 0x0f) << 12 | frame.data[1] << 4 | (frame.data[0] & 0xf0) >> 4
        )) / 1000;
      msg.ctrl_fb_z_angular = static_cast<float>(static_cast<short>(
          (frame.data[4] & 0x0f) << 12 | frame.data[3] << 4 | (frame.data[2] & 0xf0) >> 4
        )) / 100;
      msg.ctrl_fb_y_linear = static_cast<float>(static_cast<short>(
          (frame.data[6] & 0x0f) << 12 | frame.data[5] << 4 | (frame.data[4] & 0xf0) >> 4
        )) / 1000;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];

      if (crc == frame.data[7])
      {
        chassis_info_msg_.header.stamp = ros::Time::now();
        chassis_info_msg_.ctrl_fb = msg;
        chassis_info_fb_pub_.publish(chassis_info_msg_);

        double linear_x = msg.ctrl_fb_x_linear;
        double linear_y = 0.0;
        double angular_z = msg.ctrl_fb_z_angular / 180.0 * M_PI;

        // Gear 7 (横移模式)
        if (msg.ctrl_fb_gear == 7 || msg.ctrl_fb_gear == 8) {
          double v_total = chassis_info_msg_.steering_ctrl_fb.steering_ctrl_fb_velocity;
          double slip_angle = chassis_info_msg_.steering_ctrl_fb.steering_ctrl_fb_steering / 180.0 * M_PI;
          
          // 分解速度向量到车体坐标系
          // slip angle 是速度方向与车头的夹角
          linear_x = v_total * cos(slip_angle);
          linear_y = v_total * sin(slip_angle);
        } 

        ros::Time now = ros::Time::now();
        double dt = (now - last_odom_time_).toSec();
        last_odom_time_ = now;

        PublishOdometry(linear_x, linear_y, angular_z, dt);

        std_msgs::Float32 linear_msg;
        linear_msg.data = msg.ctrl_fb_x_linear;
        linear_pub_.publish(linear_msg);
      }
      break;
    }

    // 转向控制反馈 (Gear 7)
    case FW_STEERING_CTRL_FB_ID:
    {
      yhs_msgs::FwSteeringCtrlFb msg;
      msg.steering_ctrl_fb_gear = 0x0f & frame.data[0];
      msg.steering_ctrl_fb_velocity = static_cast<float>(static_cast<short>(
          (frame.data[2] & 0x0f) << 12 | frame.data[1] << 4 | (frame.data[0] & 0xf0) >> 4
        )) / 1000;
      msg.steering_ctrl_fb_steering = static_cast<float>(static_cast<short>(
          (frame.data[4] & 0x0f) << 12 | frame.data[3] << 4 | (frame.data[2] & 0xf0) >> 4
        )) / 100;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];

      if (crc == frame.data[7]) {
        chassis_info_msg_.steering_ctrl_fb = msg;
      }
      break;
    }

    // 轮子脉冲反馈 (Left Front)
    case FW_WHEEL_LF_PULSE_FB_ID:
    {
      int pulse = (int)(frame.data[5] << 24 | frame.data[4] << 16 | frame.data[3] << 8 | frame.data[2]);
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        current_pulses_[0] = pulse;
        updated_[0] = true;
        UpdateRevolutions();
      }
      break;
    }

    // 轮子脉冲反馈 (Left Rear)
    case FW_WHEEL_LR_PULSE_FB_ID:
    {
      int pulse = (int)(frame.data[5] << 24 | frame.data[4] << 16 | frame.data[3] << 8 | frame.data[2]);
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        current_pulses_[1] = pulse;
        updated_[1] = true;
        UpdateRevolutions();
      }
      break;
    }

    // 轮子脉冲反馈 (Right Rear)
    case FW_WHEEL_RR_PULSE_FB_ID:
    {
      int pulse = (int)(frame.data[5] << 24 | frame.data[4] << 16 | frame.data[3] << 8 | frame.data[2]);
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        current_pulses_[2] = pulse;
        updated_[2] = true;
        UpdateRevolutions();
      }
      break;
    }

    // 轮子脉冲反馈 (Right Front)
    case FW_WHEEL_RF_PULSE_FB_ID:
    {
      int pulse = (int)(frame.data[5] << 24 | frame.data[4] << 16 | frame.data[3] << 8 | frame.data[2]);
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        current_pulses_[3] = pulse;
        updated_[3] = true;
        UpdateRevolutions();
      }
      break;
    }

    // IO 反馈
    case FW_IO_FB_ID:
    {
      yhs_msgs::FwIoFb msg;
      msg.io_fb_lamp_ctrl =        (frame.data[0] & 0x01);
      msg.io_fb_unlock =           (frame.data[0] & 0x02);
      msg.io_fb_low_power_enable = (frame.data[0] & 0x04);
      msg.io_fb_low_power_state =  (frame.data[0] & 0x08);

      msg.io_fb_lower_beam_headlamp = (frame.data[1] & 0x01);
      msg.io_fb_upper_beam_headlamp = (frame.data[1] & 0x02);
      msg.io_fb_turn_lamp =      (frame.data[1] & 0x0c) >> 2;
      msg.io_fb_braking_lamp =   (frame.data[1] & 0x10);
      msg.io_fb_clearance_lamp = (frame.data[1] & 0x20);
      msg.io_fb_fog_lamp =       (frame.data[1] & 0x40);
      msg.io_fb_speaker =        (frame.data[1] & 0x80);
      
      msg.io_fb_low_power_ratio = frame.data[2];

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

      msg.io_fb_estop =         (frame.data[5] & 0x01);
      msg.io_fb_joypad_ctrl =   (frame.data[5] & 0x02);
      msg.io_fb_charge_state =  (frame.data[5] & 0x04);
      msg.io_fb_charger_sign =  (frame.data[5] & 0x08);
      msg.io_fb_joypad_first =  (frame.data[5] & 0x10);
      msg.io_fb_joypad_online = (frame.data[5] & 0x20);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.io_fb = msg;
      }
      break;
    }

    // 电机使能反馈
    case FW_MOTOR_FB_ID:
    {
      yhs_msgs::FwMotorFb msg;
      msg.motor_cmd_drive_enable_lf = (frame.data[0] & 0x01);
      msg.motor_cmd_drive_enable_lr = (frame.data[0] & 0x02);
      msg.motor_cmd_drive_enable_rf = (frame.data[0] & 0x04);
      msg.motor_cmd_drive_enable_rr = (frame.data[0] & 0x08);
      msg.motor_cmd_steering_enable_lf = (frame.data[0] & 0x10);
      msg.motor_cmd_steering_enable_lr = (frame.data[0] & 0x20);
      msg.motor_cmd_steering_enable_rf = (frame.data[0] & 0x40);
      msg.motor_cmd_steering_enable_rr = (frame.data[0] & 0x80);
      msg.motor_cmd_power_restart = (frame.data[1] & 0x01);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];

      if (crc == frame.data[7]) {
        chassis_info_msg_.motor_fb = msg;
      }
      break;
    }

    // 前轮角度反馈
    case FW_FRONT_ANGLE_FB_ID:
    {
      yhs_msgs::FwFrontAngleFb msg;
      msg.front_angle_fb_l = static_cast<float>(static_cast<short>(frame.data[1] << 8 | frame.data[0])) / 100;
      msg.front_angle_fb_r = static_cast<float>(static_cast<short>(frame.data[3] << 8 | frame.data[2])) / 100;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.front_angle_fb = msg;
        std_msgs::Float32 angular_msg;
        angular_msg.data = msg.front_angle_fb_l;
        angular_pub_.publish(angular_msg);

        steering_angles_[0] = msg.front_angle_fb_l / 180 * M_PI; // LF
        steering_angles_[1] = msg.front_angle_fb_r / 180 * M_PI; // RF
      }
      break;
    }

    // 后轮角度反馈
    case FW_REAR_ANGLE_FB_ID:
    {
      float rear_angle_fb_l = (float)((short)(frame.data[1] << 8 | frame.data[0])) / 100;
      float rear_angle_fb_r = (float)((short)(frame.data[3] << 8 | frame.data[2])) / 100;

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        steering_angles_[2] = rear_angle_fb_l / 180 * M_PI; // LR
        steering_angles_[3] = rear_angle_fb_r / 180 * M_PI; // RR
      }
      break;
    }

    // BMS 反馈
    case FW_BMS_FB_ID:
    {
      yhs_msgs::FwBmsFb msg;
      msg.bms_fb_voltage = static_cast<float>(static_cast<short>(frame.data[1] << 8 | frame.data[0])) / 100;
      msg.bms_fb_current = static_cast<float>(static_cast<short>(frame.data[3] << 8 | frame.data[2])) / 100;
      msg.bms_fb_remaining_capacity = static_cast<float>(
          static_cast<unsigned short>(frame.data[5] << 8 | frame.data[4])) / 100;
      
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.bms_fb = msg;
      }
      break;
    }

    // BMS Flag 反馈
    case FW_BMS_FLAG_FB_ID:
    {
      yhs_msgs::FwBmsFlagFb msg;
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
      msg.bms_flag_fb_short =    (frame.data[2] & 0x04);
      msg.bms_flag_fb_ic_error = (frame.data[2] & 0x08);
      msg.bms_flag_fb_lock_mos = (frame.data[2] & 0x10);
      msg.bms_flag_fb_charge_flag =  (frame.data[2] & 0x20);
      msg.bms_flag_fb_heating_flag = (frame.data[2] & 0x40);
      
      msg.bms_flag_fb_hight_temperature = static_cast<float>(static_cast<short>(
          frame.data[4] << 4 | frame.data[3] >> 4
        )) / 10;
      msg.bms_flag_fb_low_temperature = static_cast<float>(static_cast<short>(
          (frame.data[6] & 0x0f) << 8 | frame.data[5]
        )) / 10;
      
      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.bms_flag_fb = msg;
      }
      break;
    }

    // 驱动电机电流反馈
    case FW_DRIVE_MOTOR_CUR_FB_ID:
    {
      yhs_msgs::FwDriveMotorCurFb msg;
      msg.drive_motor_current_fb_lf = static_cast<float>(static_cast<short>(
          ((frame.data[1] & 0x0f) << 8 | frame.data[0]) << 4) >> 4) / 10;
      msg.drive_motor_current_fb_lr = static_cast<float>(static_cast<short>(
          (frame.data[2] << 4 | (frame.data[1] >> 4)) << 4) >> 4) / 10;
      msg.drive_motor_current_fb_rf = static_cast<float>(static_cast<short>(
          ((frame.data[4] & 0x0f) << 8 | frame.data[3]) << 4) >> 4) / 10;
      msg.drive_motor_current_fb_rr = static_cast<float>(static_cast<short>(
          (frame.data[5] << 4 | (frame.data[4] >> 4)) << 4) >> 4) / 10;

      msg.drive_motor_oc_flag_fb_lf = (frame.data[6] & 0x01);
      msg.drive_motor_oc_flag_fb_lr = (frame.data[6] & 0x02);
      msg.drive_motor_oc_flag_fb_rf = (frame.data[6] & 0x04);
      msg.drive_motor_oc_flag_fb_rr = (frame.data[6] & 0x08);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.drive_motor_cur_fb = msg;
      }
      break;
    }

    // 转向电机电流反馈
    case FW_STEERING_MOTOR_CUR_FB_ID:
    {
      yhs_msgs::FwSteeringMotorCurFb msg;
      msg.steering_motor_current_fb_lf = static_cast<float>(static_cast<short>(
          ((frame.data[1] & 0x0f) << 8 | frame.data[0]) << 4) >> 4
        ) / 10;
      msg.steering_motor_current_fb_lr = static_cast<float>(static_cast<short>(
          (frame.data[2] << 4 | (frame.data[1] >> 4)) << 4) >> 4
        ) / 10;
      msg.steering_motor_current_fb_rf = static_cast<float>(static_cast<short>(
          ((frame.data[4] & 0x0f) << 8 | frame.data[3]) << 4) >> 4
        ) / 10;
      msg.steering_motor_current_fb_rr = static_cast<float>(static_cast<short>(
          (frame.data[5] << 4 | (frame.data[4] >> 4)) << 4) >> 4
        ) / 10;

      msg.steering_motor_oc_flag_fb_lf = (frame.data[6] & 0x01);
      msg.steering_motor_oc_flag_fb_lr = (frame.data[6] & 0x02);
      msg.steering_motor_oc_flag_fb_rf = (frame.data[6] & 0x04);
      msg.steering_motor_oc_flag_fb_rr = (frame.data[6] & 0x08);

      unsigned char crc = frame.data[0] ^ frame.data[1] ^ frame.data[2] ^ frame.data[3] ^ 
                          frame.data[4] ^ frame.data[5] ^ frame.data[6];
      if (crc == frame.data[7]) {
        chassis_info_msg_.steering_motor_cur_fb = msg;
      }
      break;
    }

    default:
      break;
  }
}

void FWCanControl::CmdCallback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
  // 如果 y 轴速度为 0，使用普通模式 (Gear 6)
  if (msg->twist.linear.y == 0)
  {
    auto ctrl_cmd_msg = boost::make_shared<yhs_msgs::FwCtrlCmd>();
    ctrl_cmd_msg->ctrl_cmd_x_linear = msg->twist.linear.x;
    ctrl_cmd_msg->ctrl_cmd_y_linear = 0;
    ctrl_cmd_msg->ctrl_cmd_z_angular = msg->twist.angular.z / 3.14 * 180;
    ctrl_cmd_msg->ctrl_cmd_gear = 6;
    CtrlCmdCallback(ctrl_cmd_msg);
  }
  else // 否则使用横移模式 (Gear 7)
  {
    auto steering_ctrl_cmd_msg = boost::make_shared<yhs_msgs::FwSteeringCtrlCmd>();
    steering_ctrl_cmd_msg->steering_ctrl_cmd_velocity = msg->twist.linear.x;
    steering_ctrl_cmd_msg->steering_ctrl_cmd_steering = msg->twist.linear.y / 3.14 * 180;
    steering_ctrl_cmd_msg->ctrl_cmd_gear = 7;
    SteeringCtrlCmdCallback(steering_ctrl_cmd_msg);
  }
}

void FWCanControl::CtrlCmdCallback(const yhs_msgs::FwCtrlCmd::ConstPtr& msg)
{
  const unsigned char gear = msg->ctrl_cmd_gear;
  const short ctrl_cmd_x_linear = msg->ctrl_cmd_x_linear * 1000;
  const short ctrl_cmd_z_angular = msg->ctrl_cmd_z_angular * 100;
  const short ctrl_cmd_y_linear = msg->ctrl_cmd_y_linear * 1000;

  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] = sendDataTemp[0] | (0x0f & gear);
  sendDataTemp[0] = sendDataTemp[0] | (0xf0 & ((ctrl_cmd_x_linear & 0x0f) << 4));
  sendDataTemp[1] = (ctrl_cmd_x_linear >> 4) & 0xff;
  sendDataTemp[2] = sendDataTemp[2] | (0x0f & (ctrl_cmd_x_linear >> 12));
  sendDataTemp[2] = sendDataTemp[2] | (0xf0 & ((ctrl_cmd_z_angular & 0x0f) << 4));
  sendDataTemp[3] = (ctrl_cmd_z_angular >> 4) & 0xff;
  sendDataTemp[4] = sendDataTemp[4] | (0x0f & (ctrl_cmd_z_angular >> 12));
  sendDataTemp[4] = sendDataTemp[4] | (0xf0 & ((ctrl_cmd_y_linear & 0x0f) << 4));
  sendDataTemp[5] = (ctrl_cmd_y_linear >> 4) & 0xff;
  sendDataTemp[6] = sendDataTemp[6] | (0x0f & (ctrl_cmd_y_linear >> 12));

  count++;
  if (count == 16) count = 0;
  sendDataTemp[6] = sendDataTemp[6] | (count << 4);
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FW_CTRL_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void FWCanControl::SteeringCtrlCmdCallback(const yhs_msgs::FwSteeringCtrlCmd::ConstPtr& msg)
{
  const unsigned char gear = msg->ctrl_cmd_gear;
  const short velocity = msg->steering_ctrl_cmd_velocity * 1000;
  const short steering = msg->steering_ctrl_cmd_steering * 100;

  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  sendDataTemp[0] = sendDataTemp[0] | (0x0f & gear);
  sendDataTemp[0] = sendDataTemp[0] | (0xf0 & ((velocity & 0x0f) << 4));
  sendDataTemp[1] = (velocity >> 4) & 0xff;
  sendDataTemp[2] = sendDataTemp[2] | (0x0f & (velocity >> 12));
  sendDataTemp[2] = sendDataTemp[2] | (0xf0 & ((steering & 0x0f) << 4));
  sendDataTemp[3] = (steering >> 4) & 0xff;
  sendDataTemp[4] = sendDataTemp[4] | (0x0f & (steering >> 12));

  count++;
  if (count == 16) count = 0;
  sendDataTemp[6] = count << 4;
  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FW_STEERING_CTRL_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void FWCanControl::IoCmdCallback(const yhs_msgs::FwIoCmd::ConstPtr& msg)
{
  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  if (msg->io_cmd_lamp_ctrl) sendDataTemp[0] |= 0x01;
  if (msg->io_cmd_unlock)    sendDataTemp[0] |= 0x02;
  if (msg->io_cmd_low_power_enable) sendDataTemp[0] |= 0x04;

  if (msg->io_cmd_lower_beam_headlamp) sendDataTemp[1] |= 0x01;
  if (msg->io_cmd_upper_beam_headlamp) sendDataTemp[1] |= 0x02;

  if (msg->io_cmd_turn_lamp == 1) sendDataTemp[1] |= 0x04; // L
  if (msg->io_cmd_turn_lamp == 2) sendDataTemp[1] |= 0x08; // R
  if (msg->io_cmd_turn_lamp == 3) sendDataTemp[1] |= 0x0c; // L+R

  if (msg->io_cmd_braking_lamp)   sendDataTemp[1] |= 0x10;
  if (msg->io_cmd_clearance_lamp) sendDataTemp[1] |= 0x20;
  if (msg->io_cmd_fog_lamp)       sendDataTemp[1] |= 0x40;
  if (msg->io_cmd_speaker)        sendDataTemp[1] |= 0x80;

  sendDataTemp[2] = msg->io_cmd_low_power_ratio;

  count++;
  if (count == 16) count = 0;
  sendDataTemp[6] = count << 4;

  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FW_IO_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

void FWCanControl::MotorCmdCallback(const yhs_msgs::FwMotorCmd::ConstPtr& msg)
{
  static unsigned char count = 0;
  std::lock_guard<std::mutex> lock(mutex_);

  unsigned char sendDataTemp[8] = {0};

  if (msg->motor_cmd_drive_enable_lf) sendDataTemp[0] |= 0x01;
  if (msg->motor_cmd_drive_enable_lr) sendDataTemp[0] |= 0x02;
  if (msg->motor_cmd_drive_enable_rf) sendDataTemp[0] |= 0x04;
  if (msg->motor_cmd_drive_enable_rr) sendDataTemp[0] |= 0x08;

  if (msg->motor_cmd_steering_enable_lf) sendDataTemp[0] |= 0x10;
  if (msg->motor_cmd_steering_enable_lr) sendDataTemp[0] |= 0x20;
  if (msg->motor_cmd_steering_enable_rf) sendDataTemp[0] |= 0x40;
  if (msg->motor_cmd_steering_enable_rr) sendDataTemp[0] |= 0x80;

  if (msg->motor_cmd_power_restart) sendDataTemp[1] |= 0x01;

  count++;
  if (count == 16) count = 0;
  sendDataTemp[6] = count << 4;

  sendDataTemp[7] = sendDataTemp[0] ^ sendDataTemp[1] ^ sendDataTemp[2] ^ sendDataTemp[3] ^ 
                    sendDataTemp[4] ^ sendDataTemp[5] ^ sendDataTemp[6];

  can_frame send_frame;
  send_frame.can_id = FW_MOTOR_CMD_ID;
  send_frame.can_dlc = 8;
  memcpy(send_frame.data, sendDataTemp, 8);

  SendData(send_frame);
}

int FWCanControl::CalculatePulseDiff(int current_pulse, int last_pulse)
{
  if (current_pulse < last_pulse) {
    // 当前值小于上次值，可能发生了正向溢出
    // 如果差值很大，说明是溢出而不是倒转
    if (last_pulse - current_pulse > INT_MAX / 2)
      // 溢出处理：当前值 + (INT_MAX + 1 - 上次值)
      return (INT_MAX - last_pulse) + current_pulse + 1;
    else
      return current_pulse - last_pulse;
  }
  return current_pulse - last_pulse;
}

bool FWCanControl::AllWheelsInitialized()
{
  for (int i = 0; i < 4; ++i) {
    if (last_pulses_[i] == -1) { 
      return false;
    }
  }
  return true;
}

void FWCanControl::UpdateRevolutions()
{
  // 判断是否所有轮子的数据都已更新
  if (!std::all_of(updated_.begin(), updated_.end(), [](bool v){ return v; })) {
      return;
  }

  if (!all_initialized_) {
      all_initialized_ = AllWheelsInitialized();
  }

  double total_dx = 0.0, total_dy = 0.0;

  for (int i = 0; i < 4; ++i) {
    if (last_pulses_[i] == -1) {
      // 首次获取该轮子的脉冲值，仅记录不计算
      last_pulses_[i] = current_pulses_[i];
    } else if (all_initialized_) {
      int pulse_diff = CalculatePulseDiff(current_pulses_[i], last_pulses_[i]);
      // 524288 是编码器分辨率，0.25 是轮径
      float delta_s = (float)pulse_diff / 524288 * 0.25 * M_PI;

      last_pulses_[i] = current_pulses_[i];

      // 计算全局位移分量的总和
      double global_angle = imu_yaw_ + steering_angles_[i]; 
      total_dx += delta_s * std::cos(global_angle);
      total_dy += delta_s * std::sin(global_angle);
    }
  }

  // odom_x_ += total_dx / 4.0;
  // odom_y_ += total_dy / 4.0;

  // geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(imu_yaw_);
  // ros::Time current_time = ros::Time::now();

  // geometry_msgs::TransformStamped odom_trans;
  // odom_trans.header.stamp = current_time;
  // odom_trans.header.frame_id = "odom";
  // odom_trans.child_frame_id = "base_link";
  // odom_trans.transform.translation.x = odom_x;
  // odom_trans.transform.translation.y = odom_y;
  // odom_trans.transform.translation.z = 0.0;
  // odom_trans.transform.rotation = odom_quat;

  // if (tfUsed_)
  //   odom_broadcaster1.sendTransform(odom_trans);

  // nav_msgs::Odometry odom;
  // odom.header.stamp = current_time;
  // odom.header.frame_id = "odom";
  // odom.child_frame_id = "base_link";

  // odom.pose.pose.position.x = odom_x;
  // odom.pose.pose.position.y = odom_y;
  // odom.pose.pose.position.z = 0.0;
  // odom.pose.pose.orientation = odom_quat;
  // odom.twist.twist.linear.x = 0.0;
  // odom.twist.twist.linear.y = 0.0;
  // odom.twist.twist.angular.z = 0.0;

  // odom.pose.covariance[0] = 0.1;
  // odom.pose.covariance[7] = 0.1;
  // odom.pose.covariance[35] = 0.2;
  // odom.pose.covariance[14] = 1e10;
  // odom.pose.covariance[21] = 1e10;
  // odom.pose.covariance[28] = 1e10;

  // odom_pub1_.publish(odom);

  std::fill(updated_.begin(), updated_.end(), false);
}

} // namespace can_control