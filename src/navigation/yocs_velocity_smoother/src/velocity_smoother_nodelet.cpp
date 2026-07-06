#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>

#include <dynamic_reconfigure/server.h>
#include <yocs_velocity_smoother/paramsConfig.h>

#include <ecl/threads/thread.hpp>

#include "yocs_velocity_smoother/velocity_smoother_nodelet.hpp"

/*****************************************************************************
 ** Preprocessing
 *****************************************************************************/

#define PERIOD_RECORD_SIZE 5
#define ZERO_VEL_COMMAND geometry_msgs::Twist();
#define IS_ZERO_VEOCITY(a) ((a.linear.x == 0.0) && (a.angular.z == 0.0))

/*****************************************************************************
** Namespaces
*****************************************************************************/

namespace yocs_velocity_smoother
{

  /*********************
  ** Implementation
  **********************/

  VelocitySmoother::VelocitySmoother(const std::string &name)
      : name(name), quiet(false), shutdown_req(false), input_active(false), pr_next(0), dynamic_reconfigure_server(NULL), is_joy_control(true), pub_zero_cmd(true), cancel_(false)
  {
    // 初始化 stop_cmd
    stop_cmd.linear.x = 0;
    stop_cmd.linear.y = 0;
    stop_cmd.angular.z = 0;

    // 初始化 stop_cmd_stamped
    stop_cmd_stamped.twist = stop_cmd;
  };

  void VelocitySmoother::reconfigCB(yocs_velocity_smoother::paramsConfig &config, uint32_t level)
  {
    ROS_INFO("Reconfigure request : %f %f %f %f %f",
             config.speed_lim_v, config.speed_lim_w, config.accel_lim_v, config.accel_lim_w, config.decel_factor);

    locker.lock();
    speed_lim_v = config.speed_lim_v;
    speed_lim_w = config.speed_lim_w;
    accel_lim_v = config.accel_lim_v;
    accel_lim_w = config.accel_lim_w;
    decel_factor = config.decel_factor;
    decel_lim_v = decel_factor * accel_lim_v;
    decel_lim_w = decel_factor * accel_lim_w;
    locker.unlock();
  }

  void VelocitySmoother::velocityCB(const geometry_msgs::TwistStamped::ConstPtr &msg)
  {
    // Estimate commands frequency; we do continuously as it can be very different depending on the
    // publisher type, and we don't want to impose extra constraints to keep this package flexible
    if (period_record.size() < PERIOD_RECORD_SIZE)
    {
      period_record.push_back((ros::Time::now() - last_cb_time).toSec());
    }
    else
    {
      period_record[pr_next] = (ros::Time::now() - last_cb_time).toSec();
    }

    pr_next++;
    pr_next %= period_record.size();
    last_cb_time = ros::Time::now();

    if (period_record.size() <= PERIOD_RECORD_SIZE / 2)
    {
      // wait until we have some values; make a reasonable assumption (10 Hz) meanwhile
      cb_avg_time = 0.1;
    }
    else
    {
      // enough; recalculate with the latest input
      cb_avg_time = median(period_record);
    }

    input_active = true;

    // Bound speed with the maximum values
    locker.lock();
    target_vel.linear.x =
        msg->twist.linear.x > 0.0 ? std::min(msg->twist.linear.x, speed_lim_v) : std::max(msg->twist.linear.x, -speed_lim_v);

    target_vel.linear.y = msg->twist.linear.y;

    target_vel.angular.z =
        msg->twist.angular.z > 0.0 ? std::min(msg->twist.angular.z, speed_lim_w) : std::max(msg->twist.angular.z, -speed_lim_w);
    locker.unlock();
  }

  void VelocitySmoother::odometryCB(const nav_msgs::Odometry::ConstPtr &msg)
  {
    if (robot_feedback == ODOMETRY)
      current_vel = msg->twist.twist;

    // ignore otherwise
  }

  void VelocitySmoother::robotVelCB(const geometry_msgs::Twist::ConstPtr &msg)
  {
    if (robot_feedback == COMMANDS)
      current_vel = *msg;

    // ignore otherwise
  }

  // DGT
  void VelocitySmoother::DgtChassisCB(const yhs_msgs::DgtChassisInfoFb::ConstPtr &msg)
  {
    is_joy_control = msg->io_fb.io_fb_joypad_ctrl;
  }

  // FW
  void VelocitySmoother::FwChassisCB(const yhs_msgs::FwChassisInfoFb::ConstPtr &msg)
  {
    is_joy_control = msg->io_fb.io_fb_joypad_ctrl;
  }

  void VelocitySmoother::FwCtrlCmdCB(const yhs_msgs::FwCtrlCmd::ConstPtr &msg)
  {
    ctrl_cmd_last_cb_time = ros::Time::now();
  }

  void VelocitySmoother::SteeringCtrlCmdCB(const yhs_msgs::FwSteeringCtrlCmd::ConstPtr &msg)
  {
    ctrl_cmd_last_cb_time = ros::Time::now();
  }

  // MK
  void VelocitySmoother::MkChassisCB(const yhs_msgs::MkChassisInfoFb::ConstPtr &msg)
  {
    is_joy_control = msg->ctrl_fb.ctrl_fb_mode;
  }

  // FR
  void VelocitySmoother::FrChassisCB(const yhs_msgs::FrChassisInfoFb::ConstPtr &msg)
  {
    is_joy_control = !(msg->ctrl_fb.ctrl_fb_mode);
  }

  void VelocitySmoother::publishStopCommand()
  {
    stop_cmd_stamped.header.stamp = ros::Time::now();
    smooth_vel_pub.publish(stop_cmd_stamped);
  }

  void VelocitySmoother::moveCancelCallback(const std_msgs::Bool::ConstPtr &msg)
  {
    std::lock_guard<std::mutex> lock(cancel_mutex);
    cancel_ = msg->data;
  }

  // DXS ADD: 定距离、定角度控制服务
  bool VelocitySmoother::moveWithParamsCallback(yhs_msgs::MoveWithParams::Request &req, yhs_msgs::MoveWithParams::Response &res)
  {
    pub_zero_cmd = false;
    cancel_ = false;

    // 初始化TF监听器
    tf::TransformListener tf_listener;

    // 获取初始位姿
    tf::StampedTransform init_transform;
    try
    {
      tf_listener.waitForTransform("map", "base_link",
                                   ros::Time(0), ros::Duration(3.0));
      tf_listener.lookupTransform("map", "base_link",
                                  ros::Time(0), init_transform);
    }
    catch (tf::TransformException &ex)
    {
      ROS_ERROR("[VelocitySmoother]: TF update failed: %s", ex.what());
      res.success = false;
      res.message = "Unable to get initial pose";
      return true;
    }

    // 初始化移动指令
    geometry_msgs::Twist move_cmd;
    switch (req.mode)
    {
    case 1:
    {
      // 定距离模式
      move_cmd.linear.x = clamp(static_cast<float>(req.linear_velocity), -0.5f, 0.5f);
      move_cmd.linear.y = clamp(static_cast<float>(req.slip_angle), -2.14f, 2.14f);

      float target_distance = req.target_distance;
      if (target_distance < 0.0)
        target_distance = -target_distance; // 确保距离为正值

      float moved_distance = 0.0;

      ros::Rate rate(10);
      while (ros::ok())
      {
        // 取消
        if (cancel_)
        {
          res.success = false;
          res.message = "Movement cancelled";
          cancel_ = false;
          publishStopCommand(); // 确保发送停止命令
          pub_zero_cmd = true;  // 恢复零速度发布
          return true;          // 必须返回true表示服务调用完成
        }

        // 获取当前位姿
        tf::StampedTransform current_transform;
        try
        {
          tf_listener.lookupTransform("map", "base_link",
                                      ros::Time(0), current_transform);
        }
        catch (tf::TransformException &ex)
        {
          ROS_WARN("[VelocitySmoother]: TF update failed: %s", ex.what());
          continue;
        }

        // 计算移动距离（欧氏距离）
        float dx = current_transform.getOrigin().x() - init_transform.getOrigin().x();
        float dy = current_transform.getOrigin().y() - init_transform.getOrigin().y();
        moved_distance = sqrt(dx * dx + dy * dy);

        if (moved_distance >= target_distance)
          break;

        // 发布速度指令
        geometry_msgs::TwistStamped cmd_vel_stamped;
        cmd_vel_stamped.header.stamp = ros::Time::now();
        cmd_vel_stamped.twist = move_cmd;
        smooth_vel_pub.publish(cmd_vel_stamped);

        ros::spinOnce(); // 单线程非阻塞, 需手动控制调用频率，配合 ros::Rate
        rate.sleep();
      }
      publishStopCommand();

      res.success = true;
      res.message = "Fixed distance movement completed";
      pub_zero_cmd = true;
      break;
    }
    case 2:
    {
      // 定角度模式
      move_cmd.angular.z = clamp(static_cast<float>(req.angular_velocity), -0.5f, 0.5f);

      float target_angle = req.target_angle;
      if (target_angle < 0.0)
        target_angle = -target_angle; // 确保角度为正值
      if (target_angle > M_PI)
        target_angle = M_PI;

      float moved_angle = 0.0;

      ros::Rate rate(10);
      while (ros::ok())
      {
        // 取消
        if (cancel_)
        {
          res.success = false;
          res.message = "Movement cancelled";
          cancel_ = false;
          publishStopCommand(); // 确保发送停止命令
          pub_zero_cmd = true;  // 恢复零速度发布
          return true;          // 必须返回true表示服务调用完成
        }

        // 获取当前位姿
        tf::StampedTransform current_transform;
        try
        {
          tf_listener.lookupTransform("map", "base_link",
                                      ros::Time(0), current_transform);
        }
        catch (tf::TransformException &ex)
        {
          ROS_WARN("[VelocitySmoother]: TF update failed: %s", ex.what());
          continue;
        }

        // 计算移动角度（弧度）
        double init_yaw, current_yaw, init_pitch, init_roll, current_pitch, current_roll;
        init_transform.getBasis().getRPY(init_roll, init_pitch, init_yaw);
        current_transform.getBasis().getRPY(current_roll, current_pitch, current_yaw);

        // 计算当前帧的角度差（考虑方向，但取绝对值）
        double delta_angle = fabs(current_yaw - init_yaw);
        // 处理角度差超过π的情况（取最短路径）
        if (delta_angle > M_PI)
        {
          delta_angle = 2 * M_PI - delta_angle;
        }

        // 累加旋转角度
        moved_angle += delta_angle;

        // 更新初始角度，以便下一帧计算
        init_yaw = current_yaw;
        init_transform = current_transform;

        // 检查是否达到目标角度
        if (moved_angle >= target_angle)
          break;

        // 发布速度指令
        geometry_msgs::TwistStamped cmd_vel_stamped;
        cmd_vel_stamped.header.stamp = ros::Time::now();
        cmd_vel_stamped.twist = move_cmd;
        smooth_vel_pub.publish(cmd_vel_stamped);

        ros::spinOnce();
        rate.sleep();
      }
      publishStopCommand();

      res.success = true;
      res.message = "Fixed angle movement completed";
      pub_zero_cmd = true;
      break;
    }
    default:
      res.success = false;
      res.message = "Invalid Mode";
      break;
    }
    return true;
  }

  void VelocitySmoother::spin()
  {
    double period = 1.0 / frequency;
    ros::Rate spin_rate(frequency);

    while (!shutdown_req && ros::ok())
    {
      locker.lock();
      double accel_lim_v_(accel_lim_v);
      double accel_lim_w_(accel_lim_w);
      double decel_factor(decel_factor);
      double decel_lim_v_(decel_lim_v);
      double decel_lim_w_(decel_lim_w);
      locker.unlock();

      // 没有接收到速度，发布0
      if (((ros::Time::now() - last_cb_time).toSec() > 0.2 && (ros::Time::now() - ctrl_cmd_last_cb_time).toSec() > 0.2) && pub_zero_cmd)
      {
        input_active = false;
        geometry_msgs::TwistStamped cmd_vel_pub;
        cmd_vel_pub.header.stamp = ros::Time::now();
        cmd_vel_pub.twist = ZERO_VEL_COMMAND;
        smooth_vel_pub.publish(cmd_vel_pub);
        spin_rate.sleep();
        continue;
      }

      else if ((ros::Time::now() - last_cb_time).toSec() > 0.2)
      {
        input_active = false;
        spin_rate.sleep();
        continue;
      }

      geometry_msgs::TwistPtr cmd_vel;

      // by add
      if (is_joy_control)
      {
        last_cmd_vel.linear.x = 0;
        last_cmd_vel.linear.y = 0;
        last_cmd_vel.angular.z = 0;
      }

      cmd_vel.reset(new geometry_msgs::Twist(last_cmd_vel));

      if (((target_vel.linear.x != last_cmd_vel.linear.x) ||
           (target_vel.angular.z != last_cmd_vel.angular.z) ||
           (target_vel.linear.y != last_cmd_vel.linear.y)) &&
          !is_joy_control)
      {
        double decel_lim_v_temp = decel_lim_v_;

        // 减速度设置，当下发的速度 <= 0 时，速度要快速降下来
        {
          double inc = sign(target_vel.linear.x * last_cmd_vel.linear.x);
          if (inc <= 0 || target_vel.linear.x == 0)
          {
            decel_lim_v_temp = decel_lim_v_ * 20;
          }
        }

        // ROS_INFO("last_cmd_vel.linear.x : %.3f  decel_lim_v_temp : %.3f   ",last_cmd_vel.linear.x,decel_lim_v_temp);

        // Try to reach target velocity ensuring that we don't exceed the acceleration limits
        cmd_vel.reset(new geometry_msgs::Twist(target_vel));

        double v_inc, w_inc, max_v_inc, max_w_inc;

        v_inc = target_vel.linear.x - last_cmd_vel.linear.x;

        double v_inc_sign = target_vel.linear.x * last_cmd_vel.linear.x;

        double v_inc_delta = fabs(target_vel.linear.x) - fabs(last_cmd_vel.linear.x);

        if ((robot_feedback == ODOMETRY) && (current_vel.linear.x * target_vel.linear.x < 0.0))
        {
          // countermarch (on robots with significant inertia; requires odometry feedback to be detected)
          max_v_inc = decel_lim_v_temp * period;
        }
        else
        {
          //        max_v_inc = ((v_inc*target_vel.linear.x > 0.0)?accel_lim_v:decel_lim_v_temp)*period;
          //        max_v_inc = (v_inc_sign > 0.0 ? accel_lim_v : decel_lim_v_temp) * period;

          // 速度由正变负或者由负变正
          if (v_inc_sign <= 0.0)
          {
            max_v_inc = decel_lim_v_temp * period;
          }

          // 加速
          else if (v_inc_delta > 0.0)
          {
            max_v_inc = accel_lim_v * period;
          }

          // 减速
          else if (v_inc_delta < 0.0)
          {
            max_v_inc = decel_lim_v_temp * period;
          }
        }

        w_inc = target_vel.angular.z - last_cmd_vel.angular.z;
        if ((robot_feedback == ODOMETRY) && (current_vel.angular.z * target_vel.angular.z < 0.0))
        {
          // countermarch (on robots with significant inertia; requires odometry feedback to be detected)
          max_w_inc = decel_lim_w_ * period;
        }
        else
        {
          max_w_inc = ((w_inc * target_vel.angular.z > 0.0) ? accel_lim_w_ : decel_lim_w_) * period;
        }

        // Calculate and normalise vectors A (desired velocity increment) and B (maximum velocity increment),
        // where v acts as coordinate x and w as coordinate y; the sign of the angle from A to B determines
        // which velocity (v or w) must be overconstrained to keep the direction provided as command
        double MA = sqrt(v_inc * v_inc + w_inc * w_inc);
        double MB = sqrt(max_v_inc * max_v_inc + max_w_inc * max_w_inc);

        double Av = std::abs(v_inc) / MA;
        double Aw = std::abs(w_inc) / MA;
        double Bv = max_v_inc / MB;
        double Bw = max_w_inc / MB;
        double theta = atan2(Bw, Bv) - atan2(Aw, Av);

        if (theta < 0)
        {
          // overconstrain linear velocity
          max_v_inc = (max_w_inc * std::abs(v_inc)) / std::abs(w_inc);
        }
        else
        {
          // overconstrain angular velocity
          max_w_inc = (max_v_inc * std::abs(w_inc)) / std::abs(v_inc);
        }

        if (std::abs(v_inc) > max_v_inc)
        {
          // we must limit linear velocity
          cmd_vel->linear.x = last_cmd_vel.linear.x + sign(v_inc) * max_v_inc;
        }

        if (std::abs(w_inc) > max_w_inc)
        {
          // we must limit angular velocity
          cmd_vel->angular.z = last_cmd_vel.angular.z + sign(w_inc) * max_w_inc;
        }

        // 阿克曼底盘回充立即响应
        if (target_vel.angular.y != 0 && (chassis_type == "FR" || chassis_type == "MK"))
        {
          cmd_vel->linear.x = target_vel.linear.x;
          cmd_vel->angular.z = target_vel.angular.z;
        }

        // FW底盘横移模式，立即响应角度
        if (target_vel.linear.y != 0 && chassis_type == "FW")
        {
          cmd_vel->linear.y = target_vel.linear.y;
        }

        cmd_vel->angular.z = target_vel.angular.z;
        geometry_msgs::TwistStamped cmd_vel_pub;
        cmd_vel_pub.header.stamp = ros::Time::now();
        cmd_vel_pub.twist = *cmd_vel;
        smooth_vel_pub.publish(cmd_vel_pub);
        last_cmd_vel = *cmd_vel;
      }
      else if (input_active == true)
      {
        // We already reached target velocity; just keep resending last command while input is active
        cmd_vel.reset(new geometry_msgs::Twist(last_cmd_vel));
        geometry_msgs::TwistStamped cmd_vel_pub;
        cmd_vel_pub.header.stamp = ros::Time::now();
        cmd_vel_pub.twist = *cmd_vel;
        smooth_vel_pub.publish(cmd_vel_pub);
      }

      //    smooth_vel_pub.publish(cmd_vel);
      spin_rate.sleep();
    }
  }

  /**
   * Initialise from a nodelet's private nodehandle.
   * @param nh : private nodehandle
   * @return bool : success or failure
   */
  bool VelocitySmoother::init(ros::NodeHandle &nh)
  {
    // Optional parameters
    int feedback;
    nh.param("/velocity_smoother/frequency", frequency, 50.0);
    nh.param("/velocity_smoother/quiet", quiet, quiet);
    nh.param("/velocity_smoother/decel_factor", decel_factor, 1.0);
    nh.param("/velocity_smoother/robot_feedback", feedback, (int)NONE);

    if ((int(feedback) < NONE) || (int(feedback) > COMMANDS))
    {
      ROS_WARN("Invalid robot feedback type (%d). Valid options are 0 (NONE, default), 1 (ODOMETRY) and 2 (COMMANDS)",
               feedback);
      feedback = NONE;
    }

    robot_feedback = static_cast<RobotFeedbackType>(feedback);

    // Mandatory parameters
    if ((nh.getParam("/velocity_smoother/speed_lim_v", speed_lim_v) == false) ||
        (nh.getParam("/velocity_smoother/speed_lim_w", speed_lim_w) == false))
    {
      ROS_ERROR("Missing velocity limit parameter(s)");
      return false;
    }

    if ((nh.getParam("/velocity_smoother/accel_lim_v", accel_lim_v) == false) ||
        (nh.getParam("/velocity_smoother/accel_lim_w", accel_lim_w) == false))
    {
      ROS_ERROR("Missing acceleration limit parameter(s)");
      return false;
    }

    // Deceleration can be more aggressive, if necessary
    decel_lim_v = decel_factor * accel_lim_v;
    decel_lim_w = decel_factor * accel_lim_w;

    // 获取底盘类型
    nh.param("/common/chassis_type", chassis_type, std::string("FW"));

    // Dynamic Reconfigure
    dynamic_reconfigure_callback = boost::bind(&VelocitySmoother::reconfigCB, this, _1, _2);
    dynamic_reconfigure_server = new dynamic_reconfigure::Server<yocs_velocity_smoother::paramsConfig>(ros::NodeHandle("velocity_smoother"));
    dynamic_reconfigure_server->setCallback(dynamic_reconfigure_callback);

    if (chassis_type == "DGT")
    {
      dgt_chassis_info_sub = nh.subscribe<yhs_msgs::DgtChassisInfoFb>("chassis_info_fb", 10, &VelocitySmoother::DgtChassisCB, this);
    }
    else if (chassis_type == "FW")
    {
      fw_chassis_info_sub = nh.subscribe<yhs_msgs::FwChassisInfoFb>("chassis_info_fb", 10, &VelocitySmoother::FwChassisCB, this);
      fw_ctrl_cmd_sub = nh.subscribe<yhs_msgs::FwCtrlCmd>("fw_ctrl_cmd", 10, &VelocitySmoother::FwCtrlCmdCB, this);
      steering_ctrl_cmd_sub_ = nh.subscribe<yhs_msgs::FwSteeringCtrlCmd>("fw_steering_ctrl_cmd", 10, &VelocitySmoother::SteeringCtrlCmdCB, this);
    }
    else if (chassis_type == "MK")
    {
      mk_chassis_info_sub = nh.subscribe<yhs_msgs::MkChassisInfoFb>("chassis_info_fb", 10, &VelocitySmoother::MkChassisCB, this);
    }
    else if (chassis_type == "FR")
    {
      fr_chassis_info_sub = nh.subscribe<yhs_msgs::FrChassisInfoFb>("chassis_info_fb", 10, &VelocitySmoother::FrChassisCB, this);
    }
    else
    {
    }

    // Publishers and subscribers
    odometry_sub = nh.subscribe("odom", 1, &VelocitySmoother::odometryCB, this);
    current_vel_sub = nh.subscribe("robot_cmd_vel", 1, &VelocitySmoother::robotVelCB, this);
    raw_in_vel_sub = nh.subscribe("cmd_vel", 1, &VelocitySmoother::velocityCB, this);
    smooth_vel_pub = nh.advertise<geometry_msgs::TwistStamped>("smoother_cmd_vel", 1);

    // 注册服务
    move_service = nh.advertiseService("move_with_params", &VelocitySmoother::moveWithParamsCallback, this);
    move_cancel_sub = nh.subscribe("move_cancel", 1, &VelocitySmoother::moveCancelCallback, this);

    return true;
  }

  /*********************
  ** Nodelet
  **********************/

  class VelocitySmootherNodelet : public nodelet::Nodelet
  {
  public:
    VelocitySmootherNodelet() {}
    ~VelocitySmootherNodelet()
    {
      NODELET_DEBUG("Velocity Smoother : waiting for worker thread to finish...");
      vel_smoother_->shutdown();
      worker_thread_.join();
    }

    std::string unresolvedName(const std::string &name) const
    {
      size_t pos = name.find_last_of('/');
      return name.substr(pos + 1);
    }

    virtual void onInit()
    {
      ros::NodeHandle ph; //= getPrivateNodeHandle();
      // std::string resolved_name = ph.getUnresolvedNamespace(); // this always returns like /robosem/goo_arm - why not unresolved?
      // std::string name = unresolvedName(resolved_name); // unresolve it ourselves
      // NODELET_DEBUG_STREAM("Velocity Smoother : initialising nodelet...[" << name << "]");
      vel_smoother_.reset(new VelocitySmoother(""));
      if (vel_smoother_->init(ph))
      {
        //      NODELET_DEBUG_STREAM("Velocity Smoother : nodelet initialised [" << name << "]");
        worker_thread_.start(&VelocitySmoother::spin, *vel_smoother_);
      }
      else
      {
        //      NODELET_ERROR_STREAM("Velocity Smoother : nodelet initialisation failed [" << name << "]");
      }
    }

  private:
    boost::shared_ptr<VelocitySmoother> vel_smoother_;
    ecl::Thread worker_thread_;
  };

} // namespace yocs_velocity_smoother

PLUGINLIB_EXPORT_CLASS(yocs_velocity_smoother::VelocitySmootherNodelet, nodelet::Nodelet);
