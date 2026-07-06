

#include "regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.h"

// pluginlib macros (defines, ...)
#include <pluginlib/class_list_macros.h>

PLUGINLIB_EXPORT_CLASS(regulated_pure_pursuit_controller::RegulatedPurePursuitController, nav_core::BaseLocalPlanner)

namespace regulated_pure_pursuit_controller
{

  RegulatedPurePursuitController::RegulatedPurePursuitController() : initialized_(false), odom_helper_("odom"), goal_reached_(false),
                                                                     in_slope_region_(false), in_slow_region_(false), nav_type_(0), goal_max_speed_(0.0), graph_max_speed_(0.0), record_max_speed_(0.0),
                                                                     base_link_to_car_front_dist_(0.28), slow_speed_max_(0.3), chassis_linear_(0.0), chassis_front_left_angular_(0.0), chassis_front_right_angular_(0.0), recharge_nav_type_(0), nav_mode_(0),
                                                                     linear_vel_y_last_temp_(0), use_straight_plan_(true)
  {
  }

  // base
  void RegulatedPurePursuitController::initialize(std::string name, tf::TransformListener *tf,
                                                  costmap_2d::Costmap2DROS *costmap_ros)
  {
    if (!isInitialized())
    {
      ros::NodeHandle pnh_("~/" + name);

      tf_ = tf;
      costmap_ros_ = costmap_ros;
      costmap_ = costmap_ros_->getCostmap();

      global_frame_ = costmap_ros_->getGlobalFrameID();
      robot_base_frame_ = costmap_ros_->getBaseFrameID();

      costmap_model_ = new base_local_planner::CostmapModel(*costmap_);

      footprint_spec_ = costmap_ros_->getRobotFootprint();
      costmap_2d::calculateMinAndMaxDistances(footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius);

      initParams(pnh_);    // 初始化参数
      initPubSubSrv(pnh_); // 初始化发布器

      odom_helper_.setOdomTopic(odom_topic_);

      initialized_ = true;
      ROS_INFO("RegulatedPurePursuitController Initialized");
    }
    else
    {
      ROS_WARN("RegulatedPurePursuitController has already been initialized, doing nothing.");
    }
  }

  // 初始化发布器
  void RegulatedPurePursuitController::initPubSubSrv(ros::NodeHandle &nh)
  {
    global_path_pub_ = nh.advertise<nav_msgs::Path>("global_plan", 1);
    local_plan_pub_ = nh.advertise<nav_msgs::Path>("local_plan", 1);
    carrot_pub_ = nh.advertise<geometry_msgs::PointStamped>("lookahead_point", 1);                          // 前视点发布器
    carrot_pub_ackman_ = nh.advertise<geometry_msgs::PointStamped>("lookahead_point_ackman", 1);            // 阿克曼折点发布器
    carrot_arc_pub_ = nh.advertise<nav_msgs::Path>("lookahead_collision_arc", 1);                           // 预测路径发布器
    predict_path_footprint_pub_ = nh.advertise<geometry_msgs::PolygonStamped>("predict_path_footprint", 1); // 预测路径的footprint发布器
    fold_point_pub_ = nh.advertise<geometry_msgs::PointStamped>("fold_point", 1);                           // dxs

    ros::NodeHandle nh1;
    recharge_type_sub_ = nh1.subscribe("recharge_nav_type", 1, &RegulatedPurePursuitController::rechargeNavTypeCallback, this);

    // 是否使用直线规划
    use_straight_plan_sub_ = nh1.subscribe<std_msgs::Bool>("/move_base/use_straight_plan", 1, &RegulatedPurePursuitController::use_straight_plan_callback, this);
  }

  // 充电点导航订阅
  void RegulatedPurePursuitController::rechargeNavTypeCallback(const std_msgs::UInt8::ConstPtr &msg)
  {
    recharge_nav_type_ = msg->data;
  }

  // 直线规划标志位回调函数
  void RegulatedPurePursuitController::use_straight_plan_callback(const std_msgs::Bool::ConstPtr &msg)
  {
    use_straight_plan_ = msg->data;
  }

  // 初始化参数
  void RegulatedPurePursuitController::initParams(ros::NodeHandle &nh)
  {

    nh.param<std::string>("/common/chassis_type", chassis_type_, "FW");

    nh.param<std::string>("odom_topic", odom_topic_, "odom");

    nh.param<double>("/yhs_can_control/wheel_base", wheel_base_, 0.66);

    // Lookahead
    nh.param<double>("lookahead_time", lookahead_time_, 1.5);
    nh.param<double>("lookahead_dist", lookahead_dist_, 1.0);
    nh.param<bool>("use_velocity_scaled_lookahead_dist", use_velocity_scaled_lookahead_dist_, false);
    nh.param<double>("min_lookahead_dist", min_lookahead_dist_, 0.1);
    nh.param<double>("max_lookahead_dist", max_lookahead_dist_, 5.0);

    // 角度相差太大，原地旋转
    nh.param<bool>("use_rotate_to_heading", use_rotate_to_heading_, true);
    nh.param<double>("rotate_to_heading_min_angle", rotate_to_heading_min_angle_, 0.5);
    nh.param<double>("rotate_to_heading_angular_vel", rotate_to_heading_angular_vel_, 0.25);

    // 最大速度
    nh.param<double>("desired_linear_vel", max_seed_limit_, 1.5);

    // 最大角速度
    nh.param<double>("max_angular_vel", max_angular_vel_, 0.6);

    // 减速到的最小速度
    nh.param<double>("min_approach_linear_velocity", min_approach_linear_velocity_, 0.2); //

    // 剩下路径的长度，减速因子
    nh.param<double>("approach_velocity_scaling_dist", approach_velocity_scaling_dist_, 1.0);
    nh.param<double>("approach_velocity_scaling_long_dist", approach_velocity_scaling_long_dist_, 1.5);

    // 目标点距离参数
    nh.param<double>("goal_dist_tol", goal_dist_tol_, 0.05);
    nh.param<double>("goal_yaw_tol", goal_yaw_tol_, 0.08);
    nh.param<double>("goal_ackman_dist_tol", goal_ackman_dist_tol_, 0.1);
    nh.param<double>("goal_ackman_yaw_tol", goal_ackman_yaw_tol_, 0.1);
    nh.param<double>("goal_dist_tol_temp", goal_dist_tol_temp_, goal_dist_tol_);
    nh.param<double>("goal_dist_tol_error", goal_dist_tol_error_, goal_dist_tol_ + 0.2);

    // ackman底盘距离目标点距离，小于此值则采用teb路径
    nh.param<double>("to_goal_dist", to_goal_dist_, 1.2);

    // 减速设置
    nh.param<double>("direction_difference_sum_down", direction_difference_sum_down_, 0.2);
    nh.param<double>("direction_difference_sum_up", direction_difference_sum_up_, 0.25);
    nh.param<double>("direction_difference_sum_down_not_free_nav", direction_difference_sum_down_not_free_nav_, 0.2);
    nh.param<double>("direction_difference_sum_up_not_free_nav", direction_difference_sum_up_not_free_nav_, 0.25);
    nh.param<double>("direction_difference_sum_keep_time", direction_difference_sum_keep_time_, 0.2);

    nh.param<double>("slow_speed_angular", slow_speed_angular_, 1.05);

    nh.param<double>("back_dist", back_dist_, -0.03);

    nh.param<int>("n_zero_dot_three", n_zero_dot_three_, 11);
    nh.param<int>("n_zero_dot_three_not_free", n_zero_dot_three_not_free_, 11);

    // 横移模式
    nh.param<bool>("use_y_linear", use_y_linear_, false);
    nh.param<double>("total_line_distance", total_line_distance_, 0.1);
    nh.param<double>("use_y_linear_distance", use_y_linear_distance_, 3.0);
    nh.param<double>("obs_delta_angular", obs_delta_angular_, 0.4);
    nh.param<double>("obs_delta_angular_time", obs_delta_angular_time_, 0.4);

    nh.param<bool>("use_recovery_behaviour", use_recovery_behaviour_, true);
    // 碰撞恢复时间
    nh.param<double>("recovery_time", recovery_time_, 2.0);

    dsrv_ = new dynamic_reconfigure::Server<RegulatedPurePursuitControllerConfig>(nh);
    dynamic_reconfigure::Server<RegulatedPurePursuitControllerConfig>::CallbackType cb = boost::bind(&RegulatedPurePursuitController::reconfigureCB, this, _1, _2);
    dsrv_->setCallback(cb);
  }

  // 动态参数回调
  void RegulatedPurePursuitController::reconfigureCB(RegulatedPurePursuitControllerConfig &config, uint32_t level)
  {
    boost::recursive_mutex::scoped_lock l(configuration_mutex_);
    use_rotate_to_heading_ = config.use_rotate_to_heading;
    rotate_to_heading_min_angle_ = config.rotate_to_heading_min_angle;
    rotate_to_heading_angular_vel_ = config.rotate_to_heading_angular_vel;
    min_approach_linear_velocity_ = config.min_approach_linear_velocity;
    approach_velocity_scaling_dist_ = config.approach_velocity_scaling_dist;
    approach_velocity_scaling_long_dist_ = config.approach_velocity_scaling_long_dist;
    goal_dist_tol_ = config.goal_dist_tol;
    goal_yaw_tol_ = config.goal_yaw_tol;
    goal_ackman_dist_tol_ = config.goal_ackman_dist_tol;
    goal_ackman_yaw_tol_ = config.goal_ackman_yaw_tol;

    recharge_point_dist_tol_ = config.recharge_point_dist_tol;
    recharge_point_yaw_tol_ = config.recharge_point_yaw_tol;

    direction_difference_sum_down_ = config.direction_difference_sum_down;
    direction_difference_sum_up_ = config.direction_difference_sum_up;
    direction_difference_sum_down_not_free_nav_ = config.direction_difference_sum_down_not_free_nav;
    direction_difference_sum_up_not_free_nav_ = config.direction_difference_sum_up_not_free_nav;
    direction_difference_sum_keep_time_ = config.direction_difference_sum_keep_time;
    slow_speed_angular_ = config.slow_speed_angular;
    back_dist_ = config.back_dist;
    n_zero_dot_three_ = config.n_zero_dot_three;
    n_zero_dot_three_not_free_ = config.n_zero_dot_three_not_free;

    use_y_linear_ = config.use_y_linear;
    total_line_distance_ = config.total_line_distance;
    use_y_linear_distance_ = config.use_y_linear_distance;
    obs_delta_angular_ = config.obs_delta_angular;
    obs_delta_angular_time_ = config.obs_delta_angular_time;

    use_recovery_behaviour_ = config.use_recovery_behaviour;
    // 碰撞恢复时间
    recovery_time_ = config.recovery_time;
  }

  // 给手绘路径设置方向
  void RegulatedPurePursuitController::setAngleBasedOnPositionDerivative(std::vector<geometry_msgs::PoseStamped> &path)
  {
    if (path.size() > 1)
    {
      for (int i = 0; i < path.size() - 1; i++)
      {
        double x0 = path[i].pose.position.x,
               y0 = path[i].pose.position.y,
               x1 = path[i + 1].pose.position.x,
               y1 = path[i + 1].pose.position.y;

        double angle = atan2(y1 - y0, x1 - x0);

        path[i].pose.orientation = tf::createQuaternionMsgFromYaw(angle);

        if (path[i].pose.orientation.w > 2 || path[i].pose.orientation.w < 0 || path[i].pose.orientation.w == 0)
        {
          ROS_WARN("  %.3f  %.3f  %.3f   %.3f   %.3f  %.3f", path[i].pose.orientation.w, angle, x0, y0, x1, y1);
        }
      }

      //    path[path.size() - 1].pose.orientation = path[path.size() - 2].pose.orientation;
    }
  }

  // 获得全局路径global_plan_
  bool RegulatedPurePursuitController::setPlan(const std::vector<geometry_msgs::PoseStamped> &orig_global_plan)
  {
    if (!initialized_)
    {
      ROS_ERROR("RegulatedPurePursuitController has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // store the global plan
    global_plan_.clear();
    global_plan_ = orig_global_plan;

    goal_reached_ = false;

    return true;
  }

  // 获得teb路径
  bool RegulatedPurePursuitController::setTebPlan(const std::vector<geometry_msgs::PoseStamped> &teb_plan)
  {
    teb_plan_.clear();
    teb_plan_ = teb_plan;
    return true;
  }

  // 设置最大速度
  bool RegulatedPurePursuitController::setMaxSpeed(const double goal_max_speed, const double graph_max_speed, const double record_max_speed)
  {
    goal_max_speed_ = goal_max_speed;
    graph_max_speed_ = graph_max_speed;
    record_max_speed_ = record_max_speed;
    return true;
  }

  // 设置斜坡和减速区域标志
  bool RegulatedPurePursuitController::setRegion(const bool slope_region, const bool slow_region, const bool narrow_region)
  {
    is_in_slope_region_ = slope_region;
    is_in_slow_region_ = slow_region;
    is_in_narrow_region_ = narrow_region;
    return true;
  }

  // 设置导航类型和底盘类型 底盘轮子角度 底盘轮子速度 手绘路径和录制路径是否处于绕障中
  bool RegulatedPurePursuitController::setNavType(const uint8_t nav_type,
                                                  const float chassis_front_left_angular, const float chassis_front_right_angular, const float chassis_linear, const float chassis_y_angular, const int chassis_gear,
                                                  const bool is_in_avoid_obs, const bool is_slow_speed,
                                                  const bool set_speed_zero_dot_two,
                                                  const int nav_mode)
  {
    nav_type_ = nav_type;
    chassis_front_left_angular_ = chassis_front_left_angular;
    chassis_front_right_angular_ = chassis_front_right_angular;
    chassis_linear_ = chassis_linear;
    chassis_y_angular_ = chassis_y_angular;
    chassis_gear_ = chassis_gear;
    is_in_avoid_obs_ = is_in_avoid_obs;
    is_slow_speed_ = is_slow_speed;
    set_speed_zero_dot_two_ = set_speed_zero_dot_two;
    nav_mode_ = nav_mode;
    return true;
  }

  bool RegulatedPurePursuitController::computeVelocityCommands(geometry_msgs::Twist &cmd_vel)
  {
    std::string dummy_message;
    geometry_msgs::PoseStamped dummy_pose;
    geometry_msgs::TwistStamped dummy_velocity, cmd_vel_stamped;
    bool outcome = computeVelocityCommands(dummy_pose, dummy_velocity, cmd_vel_stamped, dummy_message);
    cmd_vel = cmd_vel_stamped.twist;
    return outcome;
  }

  // 计算速度
  uint32_t RegulatedPurePursuitController::computeVelocityCommands(const geometry_msgs::PoseStamped &pose,
                                                                   const geometry_msgs::TwistStamped &velocity,
                                                                   geometry_msgs::TwistStamped &cmd_vel,
                                                                   std::string &message)
  {
    if (!initialized_)
    {
      ROS_ERROR("RegulatedPurePursuitController has not been initialized, please call initialize() before using this planner");
      return false;
    }

    boost::recursive_mutex::scoped_lock l(configuration_mutex_);

    static uint32_t seq = 0;
    cmd_vel.header.seq = seq++;
    cmd_vel.header.stamp = ros::Time::now();
    cmd_vel.header.frame_id = robot_base_frame_;
    cmd_vel.twist.linear.x = cmd_vel.twist.linear.y = cmd_vel.twist.angular.z = 0;
    // double linear_vel = 0, linear_vel_y = 0, angular_vel = 0;
    linear_vel_ = 0;
    angular_vel_ = 0;
    linear_vel_y_ = 0;

    goal_reached_ = false;

    double lookahead_dist = lookahead_dist_;
    self_rotate_angular_ = 0.75;

    // Get current pose of robot
    tf::Stamped<tf::Pose> tf_robot_pose;
    costmap_ros_->getRobotPose(tf_robot_pose);

    tf::poseStampedTFToMsg(tf_robot_pose, robot_pose_);

    // 预测位姿
    robot_pre_pose_ = robot_pose_;

    // Get robot velocity
    // geometry_msgs::Twist robot_cur_speed;
    getRobotVel(robot_cur_speed_);

    pruneGlobalPlan(*tf_, tf_robot_pose, global_plan_, 1.0);

    std::vector<geometry_msgs::PoseStamped> transformed_plan;
    int goal_idx;
    tf::StampedTransform tf_plan_to_global;
    if (!transformGlobalPlan(*tf_, global_plan_, tf_robot_pose, *costmap_, global_frame_, max_lookahead_dist_,
                             transformed_plan, &goal_idx, &tf_plan_to_global))
    {
      ROS_WARN("Could not transform the global plan to the frame of the controller");
      return false;
    }

    // 目标点基于base_link坐标
    goal_local = tf_wrapper::transformPointToFrame(goal_global_, tf_, "base_link");

    // 将转换后Global路径的全局坐标转换为base_link坐标
    transformed_local_plan = tf_wrapper::transformPlanToFrame(transformed_plan, tf_, "base_link");

    // 将Teb全局坐标转换为base_link坐标
    std::vector<geometry_msgs::PoseStamped> teb_local_plan = tf_wrapper::transformPlanToFrame(teb_plan_, tf_, "base_link");

    // check if global goal is reached
    tf::Stamped<tf::Pose> global_goal;
    tf::poseStampedMsgToTF(global_plan_.back(), global_goal);
    global_goal.setData(tf_plan_to_global * global_goal);
    // double dx = global_goal.getOrigin().getX() - tf_robot_pose.getOrigin().getX();
    // double dy = global_goal.getOrigin().getY() - tf_robot_pose.getOrigin().getY();
    double dx = goal_global_.pose.position.x - tf_robot_pose.getOrigin().getX();
    double dy = goal_global_.pose.position.y - tf_robot_pose.getOrigin().getY();
    robot_to_goal_dist_ = std::sqrt(dx * dx + dy * dy);

    // 将点转换为tf::Transform类型
    tf::Transform transform1(global_goal.getRotation(), global_goal.getOrigin());
    tf::Transform transform2(tf_robot_pose.getRotation(), tf_robot_pose.getOrigin());

    // 计算姿态之间的角度差
    tf::Quaternion q_diff = transform1.getRotation() * transform2.getRotation().inverse();
    double delta_orient = tf::getYaw(q_diff);

    double goal_dist_tol_temp = goal_dist_tol_;
    double goal_yaw_tol_temp = goal_yaw_tol_;

    // 阿克曼底盘到点误差
    if (chassis_type_ == "MK" || chassis_type_ == "FR")
    {
      goal_dist_tol_temp = goal_ackman_dist_tol_;
      goal_yaw_tol_temp = goal_ackman_yaw_tol_;
    }

    // 阿克曼底盘到充电点误差
    if (recharge_nav_type_ == 1)
    {
      goal_dist_tol_temp = recharge_point_dist_tol_;
      goal_yaw_tol_temp = recharge_point_yaw_tol_;
    }

    if (goal_dist_tol_ == goal_dist_tol_error_)
    {
      goal_dist_tol_temp = goal_dist_tol_;
    }

    // 判断是否到达目标点
    if (robot_to_goal_dist_ < goal_dist_tol_temp && fabs(delta_orient) < goal_yaw_tol_temp)
    {
      goal_reached_ = true;
      return true;
    }

    // 阿克曼底盘，跟线导航，绕障状态，或者距离目标点小于to_goal_dist_时，采用teb路径
    if ((chassis_type_ == "MK" || chassis_type_ == "FR") && nav_type_ > 0)
    {
      if (!is_in_avoid_obs_ && robot_to_goal_dist_ > to_goal_dist_)
      {
        // 使用APP路径
      }
      else // 使用teb路径
      {
        transformed_local_plan.clear();
        transformed_local_plan = teb_local_plan;
      }
    }

    // 发布local_plan
    nav_msgs::Path local_path;
    local_path.header.stamp = ros::Time::now();
    local_path.header.frame_id = "base_link";
    for (const auto &pose : transformed_local_plan)
    {
      local_path.poses.push_back(pose);
    }
    local_plan_pub_.publish(local_path);

    // 根据导航类型，赋最大的速度
    switch (nav_type_)
    {
    case 0:
      linear_vel_ = goal_max_speed_;
      break;
    case 1:
      linear_vel_ = graph_max_speed_;
      break;
    case 2:
      linear_vel_ = record_max_speed_;
      break;
    default:
      break;
    }

    // 计算路径的弯曲程度
    total_line_distance = 0.0;
    direction_difference_sum = 0.0; // 一定范围内,路径上每个点的tan角度的绝对值之和

    auto curvature_result = nav_utils::geometry_utils::calculatePathCurvature(transformed_local_plan, nav_type_, nav_mode_, n_zero_dot_three_, n_zero_dot_three_not_free_);
    total_line_distance = curvature_result.first;
    direction_difference_sum = curvature_result.second;

    // 路径弯曲程度限速处理
    static bool curved_path = false;
    static ros::Time small_curvature_path_time_val = ros::Time::now();
    static ros::Time big_curvature_path_time_val = ros::Time::now();
    pathCurvatureVelocityConstraints(linear_vel_, small_curvature_path_time_val, big_curvature_path_time_val, curved_path);

    // 路径周围障碍物对速度的限制
    nearObsVelocityConstraints(linear_vel_, linear_vel_y_);

    // 速度约束
    applyVelocityConstraints(linear_vel_, linear_vel_y_);

    // 前视点距离约束
    applyLookaheadConstraints(lookahead_dist, curved_path);

    // 窄道区域限制
    handleNarrowRegionConstraints(lookahead_dist);

    // 机器人与前视点之间有障碍物，则缩短前视点距离
    geometry_msgs::PoseStamped carrot_pose_global;
    tf_->transformPose("map", getLookAheadPoint(lookahead_dist, transformed_local_plan), carrot_pose_global);
    judgeCarrotPoseSafe(linear_vel_, carrot_pose_global, lookahead_dist);

    // 获取前视距离点，并发布
    carrot_pose_ = getLookAheadPoint(lookahead_dist, transformed_local_plan);
    auto carrot_msg = createCarrotMsg(carrot_pose_);
    carrot_pub_.publish(carrot_msg);

    {
      // 尝试判断动态障碍物，对速度做出优化
      geometry_msgs::PoseStamped dynamic_obs_judge_pose = getLookAheadPoint(0.5, transformed_local_plan);
      double dynamic_obs_judge_pose_angular = std::atan2(dynamic_obs_judge_pose.pose.position.y, dynamic_obs_judge_pose.pose.position.x);

      static bool is_in_avoid_obs_last = false;

      if (fabs(dynamic_obs_judge_pose_angular - last_obs_direct_angular_) > 0.7)
      {
        // 刚开始导航时，角度相差较大，不停止
        // ROS_INFO_ONCE("111 :  %.3f", fabs(dynamic_obs_judge_pose_angular - last_obs_direct_angular_));
        if (fabs(dynamic_obs_judge_pose_angular) > 1.0)
        {
          has_dy_obs_can_stop_ = false;
        }
      }
      if (fabs(dynamic_obs_judge_pose_angular) < 0.1)
      {
        has_dy_obs_can_stop_ = true;
      }

      {
        if ((ros::Time::now() - last_obs_time_).toSec() > obs_delta_angular_time_ &&
            dynamic_obs_judge_pose.pose.position.x > 0.2 && has_dy_obs_can_stop_)
        {
          double obs_delta_angular = fabs(dynamic_obs_judge_pose_angular - last_obs_angular_);
          if (obs_delta_angular > obs_delta_angular_ &&
              fabs(dynamic_obs_judge_pose_angular) > 0.12 &&
              last_obs_angular_ != 0 &&
              !(is_in_avoid_obs_last ^ is_in_avoid_obs_))
          {
            dynamic_obs_type_ = 1;
            // ROS_WARN("detal: %.3f", obs_delta_angular);

            // 障碍物走远了或者一边堵死了切换到另一边
            if (obs_delta_angular > 1.0)
            {
              dynamic_obs_type_ = 2;
            }
          }
          else
          {
            dynamic_obs_type_ = 0;
          }

          last_obs_angular_ = dynamic_obs_judge_pose_angular;
          last_obs_time_ = ros::Time::now();
        }

        if (dynamic_obs_judge_pose.pose.position.x < 0.2)
          dynamic_obs_type_ = 0;
      }

      last_obs_direct_angular_ = dynamic_obs_judge_pose_angular;
      is_in_avoid_obs_last = is_in_avoid_obs_;
    }

    // TODO ############### Diff Chassis Control Compute（FW、DGT） ###############
    if (chassis_type_ == "FW" || chassis_type_ == "DGT")
      computeVelocityCommands(linear_vel_, angular_vel_, linear_vel_y_, local_path);
    // ############### Ackerman Chassis Control Compute（FR、MK） ###############
    else if (chassis_type_ == "FR" || chassis_type_ == "MK")
      computeVelocityCommands(linear_vel_, angular_vel_, linear_vel_y_, curved_path, local_path);

    bool start_back_2s = false;
    static ros::Time back_time = ros::Time::now() - ros::Duration(100);
    double back_angular_vel = 0;

    bool isCollision = isCollisionImminent(robot_pose_, linear_vel_, angular_vel_, linear_vel_y_, robot_cur_speed_, robot_to_goal_dist_, robot_pre_pose_);

    if (isCollision)
    {
      ROS_WARN_THROTTLE(1, "[RegulatedPurePursuitController]: Detected collision ahead! linear_vel_ = %.3f, angular_vel_ = %.3f", linear_vel_, angular_vel_);
    }

    // 差速底盘发生了碰撞，无法旋转，通过后退或者前进移动，进行恢复行为
    {
      static std::vector<double> curvatures;
      static bool big_curvature = false;
      static int index = 0; // 折点的索引

      // 每次开始时清空曲率数据
      curvatures.clear();

      // 差速底盘，前进导航，在窄道中发生了碰撞，尝试后退
      if (isCollision && (chassis_type_ == "FW" || chassis_type_ == "DGT") && nav_mode_ != 2)
      {
        // 初始化前两个点为0
        curvatures.push_back(0);
        curvatures.push_back(0);

        // 计算所有点的曲率（每3个相邻点计算一次）
        for (size_t i = 2; i + 2 < transformed_local_plan.size(); ++i) // 从第3个点开始计算曲率
        {
          double x0 = transformed_local_plan[i].pose.position.x, y0 = transformed_local_plan[i].pose.position.y;
          double x1 = transformed_local_plan[i + 1].pose.position.x, y1 = transformed_local_plan[i + 1].pose.position.y;
          double x2 = transformed_local_plan[i + 2].pose.position.x, y2 = transformed_local_plan[i + 2].pose.position.y;

          // 计算叉积（分子）
          double cross_product = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);

          // 计算三边长度（分母）
          double d1 = sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
          double d2 = sqrt((x2 - x0) * (x2 - x0) + (y2 - y0) * (y2 - y0));
          double d3 = sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));

          // 计算曲率（避免除以零）
          double curvature = 0.0;
          if (d1 * d2 * d3 > 1e-10)
          {
            curvature = 2.0 * fabs(cross_product) / (d1 * d2 * d3);
          }
          curvatures.push_back(curvature);
        }

        for (size_t i = 2; i < curvatures.size(); i++)
        {
          if (curvatures[i] > 150) // 曲率大于150，认为是折点
          {
            big_curvature = true;
            index = i;
            break;
          }
        }
      }

      double index_length = 0; // 到折点的路径长度
      for (size_t i = 1; i < transformed_local_plan.size(); i++)
      {
        double dis = std::hypot(transformed_local_plan[i].pose.position.x - transformed_local_plan[i - 1].pose.position.x,
                                transformed_local_plan[i].pose.position.y - transformed_local_plan[i - 1].pose.position.y);

        index_length += dis;

        if (i >= index)
        {
          break;
        }
      }

      // 出现了折点，并且折点长度小于0.25m
      if (big_curvature && index < transformed_local_plan.size() && index_length < 0.25)
      {
        // 折点x距离大于0.08m，需要后退脱困
        if ((fabs(transformed_local_plan[index].pose.position.x) > 0.08 || is_need_escape_))
        {
          is_need_escape_ = true;
          transformed_local_plan[index].pose.position.x > 0 ? linear_vel_ = 0.1 : linear_vel_ = -0.1;
          linear_vel_y_ = 0;
          angular_vel_ = 0;
          isCollision = false;

          geometry_msgs::PoseStamped pose = transformed_local_plan[index];
          geometry_msgs::PointStamped fold_point_msg;
          fold_point_msg.header = pose.header;
          fold_point_msg.point.x = pose.pose.position.x;
          fold_point_msg.point.y = pose.pose.position.y;
          fold_point_msg.point.z = 0.01;           // publish right over map to stand out
          fold_point_pub_.publish(fold_point_msg); // 可视化折点

          ROS_WARN_THROTTLE(0.5, "[RegulatedPurePursuitController]: Robot in obstacle, backing vel: %f", linear_vel_);
        }

        // 折点x距离小于0.04m，停止后退脱困
        if (fabs(transformed_local_plan[index].pose.position.x) < 0.04)
        {
          big_curvature = false;
          is_need_escape_ = false;
          curvatures.clear();
          index = 0;
        }
      }
    }

    if (use_recovery_behaviour_)
    {
      // 更高精度碰撞检测
      static bool in_recovery = false;
      if (isCollision || in_recovery)
      {
        // 创建扩展足迹并转换为栅格坐标
        std::vector<std::pair<unsigned int, unsigned int>> footprint_grid_vec;
        footprint_grid_vec.reserve(8);
        std::vector<geometry_msgs::Point> extended_footprint = createExtendedFootprint(footprint_spec_, robot_pre_pose_);

        for (const auto &point : extended_footprint)
        {
          unsigned int x, y;
          if (!costmap_->worldToMap(point.x, point.y, x, y))
          {
            ROS_ERROR("[RegulatedPurePursuitController]: WorldToMap failed at point (%.2f, %.2f)", point.x, point.y);
            break;
          }
          footprint_grid_vec.emplace_back(x, y);
        }

        nav_msgs::Path arc_pts_msg;
        arc_pts_msg.header.frame_id = "map";
        arc_pts_msg.header.stamp = ros::Time::now();

        // 定义footprint边线检测函数
        auto checkEdge = [&](size_t idx1, size_t idx2, const std::string &edge_name)
        {
          double cost = costmap_model_->lineCost(
              static_cast<int>(footprint_grid_vec[idx1].first),
              static_cast<int>(footprint_grid_vec[idx2].first),
              static_cast<int>(footprint_grid_vec[idx1].second),
              static_cast<int>(footprint_grid_vec[idx2].second),
              arc_pts_msg);
          // ROS_WARN("%s: %f", edge_name.c_str(), cost);
          return cost;
        };

        // 检查所有footprint边线的代价值
        // ROS_WARN("===========================");
        double front_cost = checkEdge(0, 2, "front_cost");
        double back_cost = checkEdge(4, 6, "back_cost");
        double left_cost = checkEdge(6, 0, "left_cost");
        double right_cost = checkEdge(2, 4, "right_cost");

        // 静态变量用于记录恢复状态和时间
        static ros::Time recovery_start_time;
        static double recovery_linear_vel = 0;
        static double recovery_angular_vel = 0;

        // 检查是否在恢复期内
        if (in_recovery)
        {
          ros::Duration elapsed = ros::Time::now() - recovery_start_time;
          if (elapsed.toSec() < 3.0)
          {
            ROS_INFO_THROTTLE(1, "[RegulatedPurePursuitController]: in collision recovery!!!");
            // 仍在恢复期内，保持之前的速度
            linear_vel_ = recovery_linear_vel;
            angular_vel_ = recovery_angular_vel;
          }
          else
          {
            ROS_INFO("[RegulatedPurePursuitController]: collision recovery end!!!");
            // 恢复期结束
            in_recovery = false;
          }
        }

        // 检查是否需要进入恢复状态
        // 车头碰撞, 后退
        if (front_cost < 0 && back_cost == 0)
        {
          ROS_WARN_THROTTLE(0.5, "[RegulatedPurePursuitController]: 1 front collision! backing...");
          recovery_linear_vel = -0.2;
          recovery_angular_vel = 0;
          in_recovery = true;
          recovery_start_time = ros::Time::now();
          isCollision = false;
        }
        // 车尾碰撞, 前进
        else if (back_cost < 0 && front_cost == 0)
        {
          ROS_WARN_THROTTLE(0.5, "[RegulatedPurePursuitController]: 2 back collision! forward...");
          recovery_linear_vel = 0.2;
          recovery_angular_vel = 0;
          in_recovery = true;
          recovery_start_time = ros::Time::now();
          isCollision = false;
        }
        // 仅车侧碰撞, 根据前视点方向行驶
        else if (left_cost < 0 || right_cost < 0)
        {
          ROS_WARN_THROTTLE(0.5, "[RegulatedPurePursuitController]: 3 side collision! %s...", carrot_pose_.pose.position.x > 0 ? "forward" : "backing");
          recovery_linear_vel = carrot_pose_.pose.position.x > 0 ? 0.2 : -0.2;
          recovery_angular_vel = 0.0;
          in_recovery = true;
          recovery_start_time = ros::Time::now();
          isCollision = false;
        }
        // 设置当前速度
        linear_vel_ = recovery_linear_vel;
        angular_vel_ = recovery_angular_vel;
      }
    }

    // 最终发生碰撞，停止一切移动
    if (isCollision)
    {
      ROS_WARN_THROTTLE(0.5, "[RegulatedPurePursuitController]: Final detected collision ahead! Stop!");
      linear_vel_ = 0;
      linear_vel_y_ = 0;
      angular_vel_ = 0;

      return false;
    }

    // 动态障碍物速度优化
    // if (dynamic_obs_type_ > 0)
    // {
    //   ROS_WARN("front has dy obs!");
    //   if (linear_vel <= 0.5)
    //   {
    //     linear_vel = 0;
    //     angular_vel = 0;
    //     linear_vel_y = 0;
    //     self_rote_ = false;
    //   }
    //   if (dynamic_obs_type_ == 2)
    //   {
    //   }
    // }

    handleFourWheelSteeringZeroing(linear_vel_, angular_vel_, linear_vel_y_);

    // populate and return message
    cmd_vel.twist.linear.x = linear_vel_;
    cmd_vel.twist.linear.y = linear_vel_y_;
    cmd_vel.twist.angular.z = angular_vel_;

    cmd_vel_last_ = cmd_vel.twist;

    return true;
  }

  void RegulatedPurePursuitController::pathCurvatureVelocityConstraints(
      double &linear_vel,
      ros::Time &small_curvature_path_time_val,
      ros::Time &big_curvature_path_time_val,
      bool &curved_path)
  {
    if (total_line_distance <= total_line_distance_ - 0.05) // 路径弯曲程度小
    {
      small_curvature_path_time_val = ros::Time::now();
    }

    if (total_line_distance >= total_line_distance_) // 路径弯曲程度大
    {
      big_curvature_path_time_val = ros::Time::now();
    }

    double keep_time = direction_difference_sum_keep_time_;
    if (linear_vel >= 1.0)
      keep_time = 0.2;
    if ((ros::Time::now() - small_curvature_path_time_val).toSec() > keep_time || curved_path)
    {
      if (linear_vel >= 0.2)
      {
        if (nav_mode_ == 1 && (chassis_type_ == "MK" || chassis_type_ == "FR") && nav_type_ == 0)
          linear_vel = 0.2;
        else
        {
          if (linear_vel > 0.5)
            linear_vel = 0.5;
        }
      }
      curved_path = true;
    }

    // 2s后恢复速度
    if ((ros::Time::now() - big_curvature_path_time_val).toSec() > 2)
    {
      curved_path = false;
    }
  }

  void RegulatedPurePursuitController::nearObsVelocityConstraints(double &linear_vel, double &linear_vel_y)
  {
    double linear_vel_temp = linear_vel;

    static bool obs_time_is_big_than_two_second = false;
    static ros::Time obs_in_path_left_right_40cm_time = ros::Time::now();
    static ros::Time no_obs_in_path_left_right_40cm_time = ros::Time::now();
    if (!is_in_narrow_region_)
    {
      double length = 0;
      for (int i = 1; i < global_plan_.size(); i++)
      {

        length += hypot(global_plan_[i].pose.position.x - global_plan_[i - 1].pose.position.x,
                        global_plan_[i].pose.position.y - global_plan_[i - 1].pose.position.y);

        if (length > 2.0) // 只检测2m长的路径
          break;

        tf::Quaternion RQ2;
        double roll, pitch, yaw;
        tf::quaternionMsgToTF(global_plan_[i].pose.orientation, RQ2);
        tf::Matrix3x3(RQ2).getRPY(roll, pitch, yaw);

        // 将底盘左右尺寸增加40厘米，障碍物判断
        std::vector<geometry_msgs::Point> temp_foot_points;
        temp_foot_points = footprint_spec_;

        temp_foot_points[0].y += 0.4;
        temp_foot_points[1].y -= 0.4;
        temp_foot_points[2].y -= 0.4;
        temp_foot_points[3].y += 0.4;

        double footprint_cost = costmap_model_->footprintCost(global_plan_[i].pose.position.x, global_plan_[i].pose.position.y, yaw,
                                                              temp_foot_points, robot_inscribed_radius_, robot_circumscribed_radius);
        if (footprint_cost < 0)
        {
          obs_in_path_left_right_40cm_time = ros::Time::now();
        }
        else
        {
          no_obs_in_path_left_right_40cm_time = ros::Time::now();
        }
      }

      // 左右两边有障碍物超过keep_time秒
      double keep_time = 2;
      if (linear_vel >= 0.5 && linear_vel < 1.0)
        keep_time = 1.5;
      if (linear_vel >= 1.0)
        keep_time = 1;
      if ((ros::Time::now() - no_obs_in_path_left_right_40cm_time).toSec() > keep_time || obs_time_is_big_than_two_second)
      {
        obs_time_is_big_than_two_second = true;
        if (linear_vel > 0.5)
          linear_vel_temp = 0.5;
        ROS_INFO_THROTTLE(2, "[RegulatedPurePursuitController]: Path left 40cm or right 40cm has obstacle, slow down.");
      }

      // 左右两边没有障碍物超过2s
      if ((ros::Time::now() - obs_in_path_left_right_40cm_time).toSec() > 2)
      {
        obs_time_is_big_than_two_second = false;
      }

      linear_vel = std::min(linear_vel_, linear_vel_temp);
    }
  }

  // 速度限制函数
  void RegulatedPurePursuitController::applyVelocityConstraints(double &linear_vel, double &linear_vel_y)
  {
    double linear_vel_temp = linear_vel;

    // 机器人距离目标点的距离和当前的速度对目标速度的影响
    if (robot_to_goal_dist_ <= 3.0 && linear_vel >= 0.5 && robot_cur_speed_.linear.x < 0.6)
    {
      linear_vel_temp = 0.5;
    }

    // 后退到导航点对速度的影响
    if (is_slow_speed_ || is_in_avoid_obs_ || nav_mode_ == 1)
    {
      if (linear_vel > 0.5)
        linear_vel_temp = 0.5;
    }

    // 斜坡或减速区域限制
    if (is_in_slope_region_ || is_in_slow_region_ || is_in_narrow_region_)
    {
      linear_vel_temp = std::min(slow_speed_max_, linear_vel);
    }

    // 目标点在车后面对速度的影响
    geometry_msgs::PoseStamped goal_look_pose = getLookAheadPoint(1.5, transformed_local_plan);
    if (goal_look_pose.pose.position.x < 0.5)
    {
      if (linear_vel > 0.3)
        linear_vel_temp = 0.2;
    }

    linear_vel = std::min(linear_vel, linear_vel_temp);
  }

  // 前视点距离限制函数
  void RegulatedPurePursuitController::applyLookaheadConstraints(double &lookahead_dist,
                                                                 const bool &curved_path)
  {
    double lookahead_dist_temp = lookahead_dist;

    // 路径弯曲程度对前视距离的影响
    if (!curved_path)
    {
      lookahead_dist_temp = 3.0;
    }
    else
    {
      lookahead_dist_temp = 0.7;
    }

    // 手绘路径或者录制路径偏离路径对速度和前视距离的影响
    if (is_slow_speed_ || is_in_avoid_obs_)
    {
      lookahead_dist_temp = 0.7;
    }

    // 自由导航直线规划，机器人偏离路径0.1m时，前视点缩减为0.5m(针对FW底盘角速度不响应)
    if (use_straight_plan_)
    {
      Eigen::Vector2d global_plan_start(global_plan_.front().pose.position.x, global_plan_.front().pose.position.y);
      Eigen::Vector2d global_plan_end(global_plan_.back().pose.position.x, global_plan_.back().pose.position.y);

      Eigen::Vector2d robot_pose(robot_pose_.pose.position.x, robot_pose_.pose.position.y);
      double robot_to_path_dis = nav_utils::geometry_utils::pointToLineDistance(robot_pose, global_plan_start, global_plan_end);

      if (robot_to_path_dis > 0.1)
        lookahead_dist_temp = 0.5;
    }

    // 窄通道对速度和前视距离点的影响
    if (is_in_narrow_region_)
    {
      lookahead_dist_temp = 0.3;
    }

    lookahead_dist = std::min(lookahead_dist, lookahead_dist_temp);
  }

  // 狭窄区域特殊处理
  void RegulatedPurePursuitController::handleNarrowRegionConstraints(double &lookahead_dist)
  {
    if (!is_in_narrow_region_)
      return;

    // 差速底盘，针对窄道内, 机器人贴边时, 自由导航前视点优化
    if (is_in_narrow_region_ && nav_type_ == 0 && (chassis_type_ == "FW" || chassis_type_ == "DGT"))
    {
      double two_points_max_dis = 0;
      double two_points_angular = 0;
      double local_path_length = 0;

      double length = 0;

      static bool is_extend_lookahead = false;
      if (transformed_local_plan.size() >= 2)
      {
        // 计算local_plan前两个点的距离
        two_points_max_dis = std::hypot(transformed_local_plan[1].pose.position.x - transformed_local_plan[0].pose.position.x,
                                        transformed_local_plan[1].pose.position.y - transformed_local_plan[0].pose.position.y);

        // 计算local_plan前两个点的角度
        two_points_angular = std::atan2(transformed_local_plan[1].pose.position.y - transformed_local_plan[0].pose.position.y,
                                        transformed_local_plan[1].pose.position.x - transformed_local_plan[0].pose.position.x);

        if (nav_mode_ == 0)
          two_points_angular = fabs(two_points_angular);
        else if (nav_mode_ == 1)
          two_points_angular = 3.1415 - fabs(two_points_angular);

        // 1.如果local_plan前两个点的距离大于0.2m，且角度在0.2到0.5之间，则认为是机器人贴边, 将前视点距离设置为1
        if ((two_points_max_dis > 0.2 && two_points_angular > 0.15 && two_points_angular < 0.5) || is_extend_lookahead)
        {
          ROS_WARN("[RegulatedPurePursuitController]: In narrow region, robot is too close to the wall, extend lookahead dist!!!");
          lookahead_dist = 1;
          is_extend_lookahead = true;

          if (two_points_angular < 0.05)
            is_extend_lookahead = false;
        }
      }

      // 2.机器人接近目标点时，将前视点设置在目标点上，避免机器人到达目标点后，原地旋转过大角度，导致卡在障碍区内
      double robot_to_goal_angular = std::atan2(goal_local.pose.position.y, goal_local.pose.position.x);
      for (size_t i = 1; i < transformed_local_plan.size(); i++)
      {
        double dis = std::hypot(transformed_local_plan[i].pose.position.x - transformed_local_plan[i - 1].pose.position.x,
                                transformed_local_plan[i].pose.position.y - transformed_local_plan[i - 1].pose.position.y);

        local_path_length += dis;
      }
      for (size_t i = 1; i < transformed_local_plan.size(); i++)
      {
        if (local_path_length < 1.2 && fabs(robot_to_goal_angular) < 0.2) // local_path路径长度小于1.2m，机器人与目标点的角度小于0.15（防止出现直角窄道）, 则将前视点设置在目标点上
        {
          ROS_WARN_ONCE("[RegulatedPurePursuitController]: In narrow region, robot approaches the goal, extend lookahead dist!!!");
          lookahead_dist = 10;
        }
      }
    }
  }

  // 判断机器人与前视点之间是否安全
  void RegulatedPurePursuitController::judgeCarrotPoseSafe(double &linear_vel, const geometry_msgs::PoseStamped &temp_carrot_pose_global, double &lookahead_dist)
  {
    double carrot_pose_x = temp_carrot_pose_global.pose.position.x;
    double carrot_pose_y = temp_carrot_pose_global.pose.position.y;
    double robot_pose_x = robot_pose_.pose.position.x;
    double robot_pose_y = robot_pose_.pose.position.y;

    double mid_x = (carrot_pose_x + robot_pose_x) / 2;
    double mid_y = (carrot_pose_y + robot_pose_y) / 2;
    double to_carrot_yaw = std::atan2((carrot_pose_y - robot_pose_y), (carrot_pose_x - robot_pose_x));

    std::vector<geometry_msgs::Point> footprint_spec_temp = footprint_spec_;
    for (auto &point : footprint_spec_temp)
    {
      point.x += (point.x < 0) ? -0.1 : 0.1;
      point.y += (point.y < 0) ? -0.1 : 0.1;
    }

    if (costmap_model_->footprintCost(mid_x, mid_y, to_carrot_yaw, footprint_spec_temp, 0, 0) < 0)
    {
      linear_vel = 0.5;
      lookahead_dist = 0.3;
    }
  }

  // TODO 计算差速底盘控制命令
  void RegulatedPurePursuitController::computeVelocityCommands(double &linear_vel, double &angular_vel, double &linear_vel_y, const nav_msgs::Path &local_path)
  {
    {
      double chassis_width = 0, chassis_length = 0;
      if (footprint_spec_.size() > 0)
      {
        chassis_width = fabs(footprint_spec_[0].y) + 0.2; // 底盘左右宽度+0.2m
        chassis_length = fabs(footprint_spec_[0].x);
      }

      geometry_msgs::Point32 left_pose, right_pose;
      double robot_yaw = tf::getYaw(robot_pose_.pose.orientation);
      left_pose.x = robot_pose_.pose.position.x + chassis_length * cos(robot_yaw + 1.57);
      left_pose.y = robot_pose_.pose.position.y + chassis_width * sin(robot_yaw + 1.57);
      right_pose.x = robot_pose_.pose.position.x + chassis_length * cos(robot_yaw - 1.57);
      right_pose.y = robot_pose_.pose.position.y + chassis_width * sin(robot_yaw - 1.57);

      int left_right_has_obs = 0;
      if (costmap_model_->footprintCost(left_pose.x, left_pose.y, robot_yaw, footprint_spec_, 0, 0) < 0)
      {
        // 左边有障碍物
        left_right_has_obs++;
      }

      if (costmap_model_->footprintCost(right_pose.x, right_pose.y, robot_yaw, footprint_spec_, 0, 0) < 0)
      {
        // 右边有障碍物
        left_right_has_obs++;
      }

      // 在狭窄地方，不能前进，尝试后退
      geometry_msgs::PoseStamped back_judge_pose = getLookAheadPoint(0.2, transformed_local_plan);
      if (back_judge_pose.pose.position.x < -0.1 && nav_mode_ == 0 && transformed_local_plan.back().pose.position.x > 0.1 && !is_in_narrow_region_ && left_right_has_obs == 2)
      {
        ROS_INFO_THROTTLE(0.5, "[RegulatedPurePursuitController]: In a narrow area, there are obstacles on both sides, unable to move forward, try to move backward !!!");
        linear_vel = -0.1;
        angular_vel = 0;
      }
    }

    // 检查是否要后退，非窄道
    if (shouldReversing(transformed_local_plan) && ((carrot_pose_.pose.position.x > 0.1 && (nav_mode_ == 0 || nav_mode_ == 2)) || (carrot_pose_.pose.position.x < -0.1 && nav_mode_ == 1)) && !is_in_narrow_region_)
    {
      ROS_INFO_THROTTLE(0.5, "[RegulatedPurePursuitController]: It's too close to the obstacle ahead, backing !!!");
      if (nav_mode_ == 0 || nav_mode_ == 2)
      {
        linear_vel = -0.1;
      }
      else
      {
        linear_vel = 0.1;
      }

      angular_vel = 0;
    }
    // 不后退，正常行驶
    else
    {
      // 原地调节方向到达目标点方向
      if (shouldRotateToGoalHeading(goal_local))
      {
        ROS_INFO_ONCE("[RegulatedPurePursuitController]: Reach goal, rotate to goal heading !!!");
        double angle_to_goal = tf::getYaw(transformed_local_plan.back().pose.orientation);
        rotateToHeading(linear_vel, angular_vel, angle_to_goal);
      }
      else
      {
        // 计算线速度
        applyConstraints(local_path, linear_vel, robot_cur_speed_);

        linear_vel = clamp(fabs(linear_vel), 0.0, max_seed_limit_);

        if (nav_mode_ == 1)
          linear_vel = -linear_vel;

        double angular_front = std::atan2(carrot_pose_.pose.position.y, carrot_pose_.pose.position.x);

        // FW-mid车型
        if (chassis_type_ == "FW1")
        {
          // 设置最小角速度 0.3m/s=>0.03  0.5m/s=>0.044   0.8m/s=>0.07  1m/s=>0.09  1.2m/s=>0.105  1.5m/s=>0.131
          static double angular_vel_factor = 1.0;
          if (fabs(robot_cur_speed_.angular.z) < 0.01 && fabs(angular_vel) > 0.01 && robot_to_goal_dist_ > 2)
          {
            angular_front *= angular_vel_factor;
            angular_vel_factor += 0.3;
          }
          else
          {
            angular_vel_factor = 1.0;
          }

          // 设置最小角速度 0.3m/s=>0.03  0.5m/s=>0.044   0.8m/s=>0.07  1m/s=>0.09  1.2m/s=>0.105  1.5m/s=>0.131
          if (angular_front != 0 && robot_cur_speed_.linear.x > 0.05 && robot_to_goal_dist_ < 2)
          {
            if (robot_cur_speed_.linear.x / fabs(angular_front) > 11)
            {
              double multiple = robot_cur_speed_.linear.x / 11.5;
              angular_front = angular_front > 0 ? multiple : -multiple;
            }
          }
        }

        // 计算角速度
        if (nav_mode_ == 0 || nav_mode_ == 2)
          angular_vel = clamp(angular_front, -max_angular_vel_, max_angular_vel_);
        else if (nav_mode_ == 1)
        {
          angular_vel = clamp(3.14159 - fabs(angular_front), -max_angular_vel_, max_angular_vel_);
          int sign = angular_front > 0 ? -1 : 1;
          angular_vel *= sign;
        }

        // 差速底盘，机器人贴边，无法旋转时，先前进
        if (carrot_pose_.pose.position.x < 0.3 && std::hypot(carrot_pose_.pose.position.x, carrot_pose_.pose.position.y) > 0.5)
        {
          if (!back_pose_.empty() && nav_mode_ == 0 && !is_in_narrow_region_)
          {
            angular_front = std::atan2(back_pose_[0].pose.position.y, back_pose_[0].pose.position.x) / 4;
            linear_vel = 0.1;
            angular_vel = angular_front;
          }
        }

        // 原地旋转完成
        geometry_msgs::PoseStamped carrot_pose_near = getLookAheadPoint(0.15, transformed_local_plan);
        double angular_near = std::atan2(carrot_pose_near.pose.position.y, carrot_pose_near.pose.position.x);
        if ((fabs(angular_near) < 0.15 && (nav_mode_ == 0 || nav_mode_ == 2)) || (fabs(angular_near) > 2.99 && nav_mode_ == 1))
        {
          get_new_goal_ = false;

          if (self_rote_)
          {
            self_rote_ = false;
            angular_near_last_ = 0;
            ROS_INFO("[RegulatedPurePursuitController]: Rotation completed !!!");
          }
        }

        // 先判断是否能够横移（路径长度不能太长，路径弯曲程度不能太大）
        if (robot_to_goal_dist_ >= use_y_linear_distance_ || total_line_distance >= total_line_distance_)
          can_use_y_linear = false;

        // 前进模式，近距离开始横移绕障，先暂存线速度
        double linear_vel_temp = linear_vel;

        // 前视点角度太大，原地旋转
        if (((fabs(angular_front) > self_rotate_angular_ || self_rote_) && nav_mode_ == 0) ||                        // 前进模式
            ((fabs(angular_front) < 2.39 || self_rote_) && nav_mode_ == 1) ||                                        // 后退模式
            ((!can_use_y_linear && ((fabs(angular_front) > self_rotate_angular_) || self_rote_) && nav_mode_ == 2))) // 横移模式
        {
          ROS_INFO_ONCE("[RegulatedPurePursuitController]: Carrot pose angle large, Rotation to heading !!!");
          self_rote_ = true;

          switch (nav_mode_)
          {
          case 0: // 计算前进模式角速度
          case 2:
          {
            computeAngularVel(angular_near, angular_near_last_, 1, angular_vel, linear_vel);
          }
          break;
          case 1: // 计算后退模式角速度
          {
            computeAngularVel(angular_near, angular_near_last_, -1, angular_vel, linear_vel);
            break;
          }
          }
        }

        // 横移模式
        computeLateralLinearVelocity(linear_vel, linear_vel_temp, angular_vel, linear_vel_y, transformed_local_plan, carrot_pose_near, angular_near);
      }
    }
  }

  // TODO 计算阿克曼底盘控制命令
  void RegulatedPurePursuitController::computeVelocityCommands(double &linear_vel, double &angular_vel, double &linear_vel_y, const bool &curved_path, const nav_msgs::Path &local_path)
  {
    // 寻找路径中的转折点
    std::vector<geometry_msgs::PoseStamped> carrot_pose_ackman_vec;
    for (int i = 1; i < transformed_local_plan.size() - 1; i++)
    {
      const auto &prev = transformed_local_plan[i - 1];
      const auto &curr = transformed_local_plan[i];
      const auto &next = transformed_local_plan[i + 1];

      // 检查是否为转折点
      bool is_turning_point = (curr.pose.position.x < prev.pose.position.x && curr.pose.position.x < next.pose.position.x) ||
                              (curr.pose.position.x > prev.pose.position.x && curr.pose.position.x > next.pose.position.x);

      // 检查是否在有效范围内
      bool in_valid_range = (curr.pose.position.x >= 0.05 || curr.pose.position.x <= -0.03) &&
                            std::hypot(curr.pose.position.y, curr.pose.position.x) <= 1.2;

      if (is_turning_point && in_valid_range)
      {
        carrot_pose_ackman_vec.push_back(curr);
      }
    }

    // 处理转折点情况
    if (!carrot_pose_ackman_vec.empty())
    {
      const auto &first_turn = carrot_pose_ackman_vec[0];
      double carrot_pose_ackman_yaw = tf::getYaw(first_turn.pose.orientation);
      double sign = first_turn.pose.position.x < 0 ? -1 : 1;

      // 设置线速度
      if ((first_turn.pose.position.x > goal_local.pose.position.x && nav_mode_ == 0) ||
          (first_turn.pose.position.x < goal_local.pose.position.x && nav_mode_ == 1))
      {
        linear_vel = min_approach_linear_velocity_;
      }

      if (sign < 0)
      {
        linear_vel = -min_approach_linear_velocity_;
      }

      // 设置角速度
      double carrot_pose_angle = carrot_pose_ackman_yaw * 8;
      if (sign < 0 && nav_mode_ == 0)
      {
        carrot_pose_angle = -carrot_pose_angle;
      }

      // 特殊后退情况处理
      if (sign > 0 && nav_mode_ == 1 && (is_in_avoid_obs_ || robot_to_goal_dist_ < 1.0))
      {
        carrot_pose_angle = std::atan2(first_turn.pose.position.y, first_turn.pose.position.x);
        linear_vel = min_approach_linear_velocity_;
      }
      else if (sign > 0 && nav_mode_ == 1)
      {
        carrot_pose_angle = std::atan2(first_turn.pose.position.y, first_turn.pose.position.x);
        linear_vel = min_approach_linear_velocity_;
      }

      angular_vel = clamp(carrot_pose_angle, -max_angular_vel_, max_angular_vel_);
      linear_vel = std::clamp(linear_vel, -0.3, 0.3); // 路径有折点的情况下，最大速度不宜太快，以免过冲

      // 发布转折点可视化
      geometry_msgs::PointStamped carrot_msg_ackman;
      carrot_msg_ackman.header = first_turn.header;
      carrot_msg_ackman.point = first_turn.pose.position;
      carrot_msg_ackman.point.z = 0.01;
      carrot_pub_ackman_.publish(carrot_msg_ackman);
    }
    // 无转折点情况
    else
    {
      double sign = carrot_pose_.pose.position.x < 0 ? -1 : 1;
      double carrot_pose_angle = std::atan2(carrot_pose_.pose.position.y, carrot_pose_.pose.position.x);

      // 前进模式处理
      if (nav_mode_ == 0)
      {
        // 大角度减速处理
        static bool need_slow_down = false;
        if ((fabs(carrot_pose_angle) > slow_speed_angular_ && fabs(carrot_pose_angle) < 1.57) || need_slow_down)
        {
          need_slow_down = true;
          if (fabs(carrot_pose_angle) < 0.15)
          {
            need_slow_down = false;
            ROS_INFO("[RegulatedPurePursuitController]: ackerman slow speed done !!!");
          }
          else if (linear_vel > 0.2)
          {
            linear_vel = min_approach_linear_velocity_;
          }
        }

        // 设置线速度
        if (local_path.poses.back().pose.position.x == goal_local.pose.position.x)
        {
          applyConstraints(local_path, linear_vel, robot_cur_speed_);
        }
        linear_vel = sign > 0 ? clamp(fabs(linear_vel), 0.0, max_seed_limit_)
                              : -min_approach_linear_velocity_;
      }
      // 后退模式处理
      else if (nav_mode_ == 1)
      {
        // 大角度减速处理
        static bool need_slow_down_back = false;
        if ((fabs(carrot_pose_angle) < (3.1415 - slow_speed_angular_) && fabs(carrot_pose_angle) > 1.57) || need_slow_down_back)
        {
          need_slow_down_back = true;
          if (fabs(carrot_pose_angle) > 2.991)
          {
            need_slow_down_back = false;
            ROS_INFO("[RegulatedPurePursuitController]: ackerman slow speed done !!!");
          }
          else if (linear_vel > 0.2)
          {
            linear_vel = min_approach_linear_velocity_;
          }
        }

        // 路径弯曲情况下，自由导航角度加倍
        if (curved_path && nav_type_ == 0)
        {
          carrot_pose_angle *= 2;
        }

        // 设置线速度
        if (local_path.poses.back().pose.position.x == goal_local.pose.position.x)
        {
          applyConstraints(local_path, linear_vel, robot_cur_speed_);
        }
        linear_vel = sign < 0 ? -clamp(fabs(linear_vel), 0.0, max_seed_limit_)
                              : min_approach_linear_velocity_;
      }

      // 限制角度范围在 -π/2 到 π/2 之间
      if (fabs(carrot_pose_angle) > M_PI / 2)
      {
        carrot_pose_angle = carrot_pose_angle > 0 ? M_PI - carrot_pose_angle
                                                  : fabs(carrot_pose_angle) - M_PI;
      }

      angular_vel = clamp(carrot_pose_angle, -max_angular_vel_, max_angular_vel_);
    }
  }

  // 计算原地旋转角速度
  void RegulatedPurePursuitController::computeAngularVel(double &angular_near, double &angular_near_last_, int sign_multiplier, double &angular_vel, double &linear_vel)
  {
    int sign = angular_near > 0 ? sign_multiplier : -sign_multiplier;

    if (angular_near_last_ * angular_near < 0)
    {
      if (fabs(fabs(angular_near) - fabs(angular_near_last_)) <= 0.2)
      {
        sign = angular_near_last_ > 0 ? sign_multiplier : -sign_multiplier;
      }
      else
      {
        angular_near_last_ = angular_near;
      }
    }
    else
    {
      angular_near_last_ = angular_near;
    }

    angular_vel = sign * rotate_to_heading_angular_vel_;
    linear_vel = 0;
  }

  // 计算横向线速度
  void RegulatedPurePursuitController::computeLateralLinearVelocity(double &linear_vel,
                                                                    double &linear_vel_temp,
                                                                    double &angular_vel,
                                                                    double &linear_vel_y,
                                                                    const std::vector<geometry_msgs::PoseStamped> &transformed_local_plan,
                                                                    geometry_msgs::PoseStamped &carrot_pose_near,
                                                                    double &angular_near)
  {
    // 横移模式相关
    geometry_msgs::PoseStamped linear_y_carrot_pose = getLookAheadPoint(3.0, transformed_local_plan);
    double linear_y_angular_front = std::atan2(linear_y_carrot_pose.pose.position.y, linear_y_carrot_pose.pose.position.x);

    // 横移模式 @@@@@@@@@@@@@@@@@@@@
    if ((nav_mode_ == 2 && can_use_y_linear) ||
        (self_rote_ && use_y_linear_ && nav_mode_ == 0 && chassis_type_ == "FW" && (fabs(linear_y_angular_front) < 0.5 && !get_new_goal_) && !(cmd_vel_last_.linear.x == 0 && cmd_vel_last_.angular.z != 0)))
    {
      ROS_INFO_ONCE("[RegulatedPurePursuitController]: Use lateral linear velocity !!!");
      {
        if (total_line_distance < total_line_distance_)
        {
          carrot_pose_near = getLookAheadPoint(3.0, transformed_local_plan);
          angular_near = std::atan2(carrot_pose_near.pose.position.y, carrot_pose_near.pose.position.x);
        }

        // 避免频繁晃动
        if (fabs(fabs(angular_near) - fabs(linear_vel_y_last_temp_)) < 0.02 && robot_to_goal_dist_ > 0.2)
        {
          linear_vel_y = linear_vel_y_last_temp_;
        }
        else
        {

          if (self_rote_ && total_line_distance > total_line_distance_)
          {
            int sign = angular_near > 0 ? 1 : -1;
            angular_near = angular_near + sign * 0.3;
          }

          linear_vel_y = angular_near;
        }

        angular_vel = 0;

        int sign = 1;

        // static int in_which = 0;

        int in_which_temp = in_which_;

        // 第一象限
        if (linear_vel_y >= 0 && linear_vel_y <= 1.58)
        {
          sign = 1;
          in_which_ = 1;

          if (in_which_temp == 2)
          {
            // 保持上一次的角度
            if (fabs(fabs(angular_near) - fabs(linear_vel_y_last_temp_)) < 0.2)
            {
              linear_vel_y = cmd_vel_last_.linear.y;
              sign = -1;
              in_which_ = 2;
            }
          }
        }
        // 第二象限
        else if (linear_vel_y > 1.58 && linear_vel_y <= 3.15)
        {
          linear_vel_y -= 3.15;
          sign = -1;
          in_which_ = 2;

          if (in_which_temp == 1)
          {
            // 保持上一次的角度
            if (fabs(fabs(angular_near) - fabs(linear_vel_y_last_temp_)) < 0.2)
            {
              linear_vel_y = cmd_vel_last_.linear.y;
              sign = 1;
              in_which_ = 1;
            }
          }
        }
        // 第三象限
        else if (linear_vel_y > -3.15 && linear_vel_y < -1.58)
        {
          linear_vel_y += 3.15;
          sign = -1;
          in_which_ = 3;

          if (in_which_temp == 4)
          {
            // 保持上一次的角度
            if (fabs(fabs(angular_near) - fabs(linear_vel_y_last_temp_)) < 0.2)
            {
              linear_vel_y = cmd_vel_last_.linear.y;
              sign = 1;
              in_which_ = 4;
            }
          }
        }
        // 第四象限
        else
        {
          sign = 1;
          in_which_ = 4;

          if (in_which_temp == 3)
          {
            // 保持上一次的角度
            if (fabs(fabs(angular_near) - fabs(linear_vel_y_last_temp_)) < 0.2)
            {
              linear_vel_y = cmd_vel_last_.linear.y;
              sign = -1;
              in_which_ = 3;
            }
          }
        }
        linear_vel = linear_vel_temp * sign;
        linear_vel_y_last_temp_ = angular_near;
      }
    }
  }

  // 四转四驱车型轮子回零处理函数
  void RegulatedPurePursuitController::handleFourWheelSteeringZeroing(double &linear_vel, double &angular_vel, double &linear_vel_y)
  {
    // 四转四驱车型轮子回零 驻车模式除外
    // if (fabs(chassis_angular_) > 17 && (chassis_angular_ > 50 || chassis_angular_ < 40) && chassis_gear_ == 6 && chassis_type_ == "FW")
    // {
    //   if (fabs(chassis_linear_) < 0.05 && fabs(linear_vel) >= 0.02 && fabs(cmd_vel_last_.linear.x) == 0)
    //   {
    //     linear_vel = 0;
    //     angular_vel = 0;
    //   }
    // }
    if (fabs(chassis_front_left_angular_) > 17 &&
        (!((chassis_front_left_angular_ > 40 && chassis_front_left_angular_ < 50) &&
           (chassis_front_right_angular_ > -50 && chassis_front_right_angular_ < -40))) &&
        chassis_gear_ == 6 && chassis_type_ == "FW")
    {
      if (fabs(chassis_linear_) < 0.05 && fabs(linear_vel) >= 0.02 && fabs(cmd_vel_last_.linear.x) == 0)
      {
        linear_vel = 0;
        angular_vel = 0;
      }
    }

    // 四转四驱车型横移模式轮子回零
    if (chassis_gear_ == 7 && fabs(chassis_y_angular_) >= 10 && (angular_vel != 0 || linear_vel == -0.1))
    {
      linear_vel_y = 0.05;

      if (linear_vel > 0)
        linear_vel = 0.05;
      if (linear_vel == -0.1)
        linear_vel = 0;

      angular_vel = 0;
    }
  }

  // 设置新的目标
  bool RegulatedPurePursuitController::setNewGoal(const geometry_msgs::PoseStamped goal_global)
  {
    goal_dist_tol_ = goal_dist_tol_temp_;

    if (recharge_nav_type_ == 1)
    {
      goal_dist_tol_ = recharge_point_dist_tol_;
    }

    goal_global_ = goal_global;

    angular_near_last_ = 0;

    self_rote_ = false;

    get_new_goal_ = true;

    in_which_ = 0;

    last_obs_time_ = ros::Time::now();
    last_obs_angular_ = 0;
    last_obs_direct_angular_ = 0;
    dynamic_obs_type_ = 0;
    has_dy_obs_can_stop_ = true;

    can_use_y_linear = true;

    return true;
  }

  // base
  bool RegulatedPurePursuitController::isGoalReached()
  {
    if (goal_reached_)
    {
      ROS_INFO("[RegulatedPurePursuitController] Goal Reached!");
      goal_dist_tol_ = goal_dist_tol_temp_;

      if (recharge_nav_type_ == 1)
      {
        goal_dist_tol_ = recharge_point_dist_tol_;
      }
      recharge_nav_type_ = 0;
      return true;
    }
    return false;
  }

  bool RegulatedPurePursuitController::shouldRotateToPath(
      const geometry_msgs::PoseStamped &carrot_pose, double &angle_to_path)
  {
    // Whether we should rotate robot to rough path heading
    angle_to_path = std::atan2(carrot_pose.pose.position.y, carrot_pose.pose.position.x);
    return use_rotate_to_heading_ && fabs(angle_to_path) > rotate_to_heading_min_angle_;
  }

  // 检测正/侧前方10～20厘米处是否有障碍物
  bool RegulatedPurePursuitController::frontHasObs(const geometry_msgs::PoseStamped robot_pose)
  {

    nav_msgs::Path arc_pts_msg;
    arc_pts_msg.header.frame_id = "map";
    arc_pts_msg.header.stamp = robot_pose.header.stamp;
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.frame_id = arc_pts_msg.header.frame_id;
    pose_msg.header.stamp = arc_pts_msg.header.stamp;

    std::vector<geometry_msgs::PoseStamped> front_path;

    geometry_msgs::PoseStamped pose_in;
    pose_in.header.frame_id = "/base_link";
    pose_in.header.stamp = ros::Time(0);
    pose_in.pose.position.y = 0.0;
    pose_in.pose.position.z = 0.0;
    pose_in.pose.orientation.w = 1; // robot_pose.pose.orientation;

    for (int i = 0; i < 8; i++)
    {

      pose_in.pose.position.x = i * 0.05;
      front_path.push_back(pose_in);
    }

    for (int i = 0; i < 6; i++)
    {

      pose_in.pose.position.y = -i * 0.025;
      pose_in.pose.position.x = -pose_in.pose.position.y;

      front_path.push_back(pose_in);
    }

    for (int i = 0; i < 6; i++)
    {

      pose_in.pose.position.y = i * 0.025;
      pose_in.pose.position.x = pose_in.pose.position.y;

      front_path.push_back(pose_in);
    }

    unsigned char obs_position_num = 0;
    for (int i = 0; i < front_path.size(); i++ /*const auto& pose : front_path*/)
    {

      geometry_msgs::PoseStamped global_pose;

      try
      {
        tf_->transformPose("/map", front_path[i], global_pose);
      }
      catch (tf::TransformException &ex)
      {
        ROS_ERROR("Failed to transform path: %s", ex.what());
        return false;
      }

      global_pose.header.frame_id = "/map";

      arc_pts_msg.poses.push_back(global_pose);

      if (inCollision(global_pose.pose.position.x, global_pose.pose.position.y, tf::getYaw(global_pose.pose.orientation)))
      {
        //      return true;
        if (i <= 7)
          obs_position_num |= 1;
        else if (i > 7 && i < 14)
          obs_position_num |= 2;
        else
          obs_position_num |= 4;
      }
    }

    //  carrot_arc_pub_.publish(arc_pts_msg);
    if (obs_position_num > 1)
    {
      self_rotate_angular_ = 0.5;
    }

    return obs_position_num == 0 ? false : true;
  }

  // 侧前方10～20厘米处是否有障碍物
  bool RegulatedPurePursuitController::frontHasObs(const geometry_msgs::PoseStamped robot_pose, const double angular_vel)
  {

    nav_msgs::Path arc_pts_msg;
    arc_pts_msg.header.frame_id = "map";
    arc_pts_msg.header.stamp = robot_pose.header.stamp;
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.frame_id = arc_pts_msg.header.frame_id;
    pose_msg.header.stamp = arc_pts_msg.header.stamp;

    std::vector<geometry_msgs::PoseStamped> front_path;

    geometry_msgs::PoseStamped pose_in;
    pose_in.header.frame_id = "/base_link";
    pose_in.header.stamp = ros::Time(0);
    pose_in.pose.position.y = 0.0;
    pose_in.pose.position.z = 0.0;
    pose_in.pose.orientation.w = 1; // robot_pose.pose.orientation;

    if (angular_vel > 0)
    {
      for (int i = 0; i < 4; i++)
      {

        pose_in.pose.position.y = -i * 0.025;
        pose_in.pose.position.x = -pose_in.pose.position.y;

        front_path.push_back(pose_in);
      }
    }

    else
    {
      for (int i = 0; i < 4; i++)
      {

        pose_in.pose.position.y = i * 0.025;
        pose_in.pose.position.x = pose_in.pose.position.y;

        front_path.push_back(pose_in);
      }
    }

    unsigned char obs_position_num = 0;
    for (int i = 0; i < front_path.size(); i++)
    {

      geometry_msgs::PoseStamped global_pose;

      try
      {
        tf_->transformPose("/map", front_path[i], global_pose);
      }
      catch (tf::TransformException &ex)
      {
        ROS_ERROR("Failed to transform path: %s", ex.what());
        return false;
      }

      global_pose.header.frame_id = "/map";

      arc_pts_msg.poses.push_back(global_pose);

      if (inCollision(global_pose.pose.position.x, global_pose.pose.position.y, tf::getYaw(global_pose.pose.orientation)))
      {
        return true;
      }
    }

    return false;
  }

  // 是否要后退
  bool RegulatedPurePursuitController::shouldReversing(const std::vector<geometry_msgs::PoseStamped> &transformed_local_plan)
  {
    static bool start_back = false;
    back_pose_.clear();
    for (int i = 3; i < transformed_local_plan.size() - 1; i++)
    {
      double x_pre = transformed_local_plan[i - 1].pose.position.x;
      double x_cur = transformed_local_plan[i].pose.position.x;
      double x_nex = transformed_local_plan[i + 1].pose.position.x;

      // 后退和前进
      if ((x_cur < x_pre && x_cur < x_nex && (nav_mode_ == 0 || nav_mode_ == 2)) || (x_cur > x_pre && x_cur > x_nex && (nav_mode_ == 1 || nav_mode_ == 0)))
      {
        back_pose_.push_back(transformed_local_plan[i]);
        break;
      }
    }

    if (back_pose_.size() > 0 && std::hypot(back_pose_[0].pose.position.x, back_pose_[0].pose.position.y) < 0.3)
    {
      if (back_pose_[0].pose.position.x <= back_dist_ && (nav_mode_ == 0 || nav_mode_ == 2))
      {
        start_back = true;
      }

      if (back_pose_[0].pose.position.x >= fabs(back_dist_) && (nav_mode_ == 1))
      {
        start_back = true;
      }

      if (back_pose_[0].pose.position.x > -0.02 && (nav_mode_ == 0 || nav_mode_ == 2))
        start_back = false;

      if (back_pose_[0].pose.position.x < 0.02 && (nav_mode_ == 1))
        start_back = false;
    }
    else
    {
      start_back = false;
    }
    return start_back;
  }

  // 到达目的地进行原地旋转调整方向
  bool RegulatedPurePursuitController::shouldRotateToGoalHeading(
      const geometry_msgs::PoseStamped &carrot_pose)
  {
    // Whether we should rotate robot to goal heading
    double dist_to_goal = std::hypot(carrot_pose.pose.position.x, carrot_pose.pose.position.y);

    if (use_rotate_to_heading_ && (dist_to_goal < goal_dist_tol_))
    {
      goal_dist_tol_ = goal_dist_tol_error_;
      return true;
    }

    return false;
    //  return use_rotate_to_heading_ && dist_to_goal < goal_dist_tol_;
  }

  // 原地旋转速度和方向
  void RegulatedPurePursuitController::rotateToHeading(double &linear_vel, double &angular_vel, const double &angle_to_path)
  {
    linear_vel = 0.0;
    double sign = angle_to_path > 0.0 ? 1.0 : -1.0;

    if (fabs(angle_to_path) > 3.0)
      sign = 1;

    double factor = 1.0;

    if (fabs(angle_to_path) <= 0.5)
    {
      factor = fabs(angle_to_path) / 0.5;
    }

    angular_vel = sign * rotate_to_heading_angular_vel_ * factor;

    if (fabs(angular_vel) < 0.2)
    {
      angular_vel = angular_vel > 0 ? 0.2 : -0.2;
    }
  }

  // 减速处理
  double RegulatedPurePursuitController::approachVelocityScalingFactor(
      const nav_msgs::Path &transformed_path,
      const geometry_msgs::Twist robot_cur_speed) const
  {
    static double last_velocity_scaling = 1.0; // 上一次的速度缩放因子
    static bool big_than_zero_dot_eight = false;
    double approach_velocity_scaling_dist_tem = approach_velocity_scaling_dist_; // 当前的减速距离

    // 根据当前速度动态调整减速距离
    if (robot_cur_speed.linear.x >= 0.95 || big_than_zero_dot_eight) // 当机器人高速行驶时（≥0.95 m/s），使用更长的减速距离
      approach_velocity_scaling_dist_tem = approach_velocity_scaling_long_dist_;

    // 重置标志位big_than_zero_dot_eight
    if (robot_cur_speed.linear.x <= 0.1)
    {
      big_than_zero_dot_eight = false;
      last_velocity_scaling = 1.0;
    }

    // 计算剩余路径长度
    double remaining_distance = nav_utils::geometry_utils::calculate_path_length(transformed_path);
    // 如果剩余长度小于减速距离，开始减速
    if (remaining_distance < approach_velocity_scaling_dist_tem)
    {
      if (approach_velocity_scaling_dist_tem == approach_velocity_scaling_long_dist_)
      {
        big_than_zero_dot_eight = true; // 标记高速状态
      }

      // 计算到最后一个点的直线距离
      auto &last = transformed_path.poses.back();
      double distance_to_last_pose = std::hypot(last.pose.position.x, last.pose.position.y);

      // 计算缩放因子：基于距离的比例 + 历史值的平滑
      double return_value = (distance_to_last_pose / approach_velocity_scaling_dist_tem + last_velocity_scaling) / 2;
      last_velocity_scaling = return_value;
      return return_value;
    }
    else
    {
      return 1.0; // 不需要减速
    }
  }

  void RegulatedPurePursuitController::applyApproachVelocityScaling(
      const nav_msgs::Path &path,
      double &linear_vel,
      const geometry_msgs::Twist robot_cur_speed) const
  {
    static double last_linear_vel = linear_vel;

    // 获取速度缩放因子
    double velocity_scaling = approachVelocityScalingFactor(path, robot_cur_speed);

    // 如果减速幅度过大，进行平滑处理
    if (last_linear_vel - linear_vel >= 0.1 && velocity_scaling < 1)
      linear_vel = last_linear_vel - 0.05; // 每次最多降低0.05 m/s

    double approach_vel = linear_vel;
    double unbounded_vel = approach_vel * velocity_scaling;

    // 确保不低于最小接近速度
    if (unbounded_vel < min_approach_linear_velocity_)
    {
      approach_vel = min_approach_linear_velocity_;
    }
    else
    {
      approach_vel *= velocity_scaling;
    }

    linear_vel = std::min(linear_vel, approach_vel);

    // 避免在减速过程中速度反而增加
    if (linear_vel > last_linear_vel && velocity_scaling < 1 /*&& robot_cur_speed.linear.x >= 0.1*/)
      linear_vel = last_linear_vel;

    last_linear_vel = linear_vel;
  }

  // 曲率减速处理
  void RegulatedPurePursuitController::applyConstraints(const nav_msgs::Path &path, double &linear_vel, const geometry_msgs::Twist robot_cur_speed)
  {
    // 计算路径的长度，到达设定距离后进行减速处理
    applyApproachVelocityScaling(path, linear_vel, robot_cur_speed);
  }

  // 获取前视点
  geometry_msgs::PoseStamped RegulatedPurePursuitController::getLookAheadPoint(
      const double &lookahead_dist, const std::vector<geometry_msgs::PoseStamped> &transformed_plan)
  {
    return nav_utils::geometry_utils::getLookAheadPoint(lookahead_dist, transformed_plan, is_in_narrow_region_);
  }

  double RegulatedPurePursuitController::getLookAheadDistance(
      const geometry_msgs::Twist &speed)
  {
    // If using velocity-scaled look ahead distances, find and clamp the dist
    // Else, use the static look ahead distance
    double lookahead_dist = lookahead_dist_;
    if (use_velocity_scaled_lookahead_dist_)
    {
      lookahead_dist = fabs(speed.linear.x) * lookahead_time_;
      lookahead_dist = clamp(lookahead_dist, min_lookahead_dist_, max_lookahead_dist_);
    }

    return lookahead_dist;
  }

  bool RegulatedPurePursuitController::transformGlobalPlan(
      const tf::TransformListener &tf, const std::vector<geometry_msgs::PoseStamped> &global_plan,
      const tf::Stamped<tf::Pose> &global_pose, const costmap_2d::Costmap2D &costmap, const std::string &global_frame, double max_plan_length,
      std::vector<geometry_msgs::PoseStamped> &transformed_plan, int *current_goal_idx, tf::StampedTransform *tf_plan_to_global)
  {
    // this method is a slightly modified version of base_local_planner/goal_functions.h

    const geometry_msgs::PoseStamped &plan_pose = global_plan[0];

    transformed_plan.clear();

    try
    {
      if (global_plan.empty())
      {
        ROS_ERROR("Received plan with zero length");
        *current_goal_idx = 0;
        return false;
      }

      // get plan_to_global_transform from plan frame to global_frame
      tf::StampedTransform plan_to_global_transform;
      tf.waitForTransform(global_frame, ros::Time::now(),
                          plan_pose.header.frame_id, plan_pose.header.stamp,
                          plan_pose.header.frame_id, ros::Duration(0.5));
      tf.lookupTransform(global_frame, ros::Time(),
                         plan_pose.header.frame_id, plan_pose.header.stamp,
                         plan_pose.header.frame_id, plan_to_global_transform);

      // let's get the pose of the robot in the frame of the plan
      tf::Stamped<tf::Pose> robot_pose;
      tf.transformPose(plan_pose.header.frame_id, global_pose, robot_pose);

      // we'll discard points on the plan that are outside the local costmap
      double dist_threshold = std::max(costmap.getSizeInCellsX() * costmap.getResolution() / 2.0,
                                       costmap.getSizeInCellsY() * costmap.getResolution() / 2.0);
      dist_threshold *= 0.85; // just consider 85% of the costmap size to better incorporate point obstacle that are
                              // located on the border of the local costmap

      int i = 0;
      double sq_dist_threshold = dist_threshold * dist_threshold;
      double sq_dist = 1e10;

      // we need to loop to a point on the plan that is within a certain distance of the robot
      if (nav_type_ != 2)
      {
        for (int j = 0; j < (int)global_plan.size(); ++j)
        {
          double x_diff = robot_pose.getOrigin().x() - global_plan[j].pose.position.x;
          double y_diff = robot_pose.getOrigin().y() - global_plan[j].pose.position.y;
          double new_sq_dist = x_diff * x_diff + y_diff * y_diff;
          if (new_sq_dist > sq_dist_threshold)
            break; // force stop if we have reached the costmap border

          if (new_sq_dist < sq_dist) // find closest distance
          {
            sq_dist = new_sq_dist;
            i = j;
          }
        }
      }

      tf::Stamped<tf::Pose> tf_pose;
      geometry_msgs::PoseStamped newer_pose;

      double plan_length = 0; // check cumulative Euclidean distance along the plan

      // now we'll transform until points are outside of our distance threshold
      while (i < (int)global_plan.size() && /*sq_dist <= sq_dist_threshold &&*/ (max_plan_length <= 0 || plan_length <= max_plan_length))
      {
        const geometry_msgs::PoseStamped &pose = global_plan[i];
        tf::poseStampedMsgToTF(pose, tf_pose);
        tf_pose.setData(plan_to_global_transform * tf_pose);
        tf_pose.stamp_ = plan_to_global_transform.stamp_;
        tf_pose.frame_id_ = global_frame;
        tf::poseStampedTFToMsg(tf_pose, newer_pose);

        transformed_plan.push_back(newer_pose);

        double x_diff = robot_pose.getOrigin().x() - global_plan[i].pose.position.x;
        double y_diff = robot_pose.getOrigin().y() - global_plan[i].pose.position.y;
        sq_dist = x_diff * x_diff + y_diff * y_diff;

        // caclulate distance to previous pose
        if (i > 0 && max_plan_length > 0)
          plan_length += std::sqrt(std::pow(global_plan[i].pose.position.x - global_plan[i - 1].pose.position.x, 2) +
                                   std::pow(global_plan[i].pose.position.y - global_plan[i - 1].pose.position.y, 2));

        ++i;
      }

      // if we are really close to the goal (<sq_dist_threshold) and the goal is not yet reached (e.g. orientation error >>0)
      // the resulting transformed plan can be empty. In that case we explicitly inject the global goal.
      if (transformed_plan.empty())
      {
        tf::poseStampedMsgToTF(global_plan.back(), tf_pose);
        tf_pose.setData(plan_to_global_transform * tf_pose);
        tf_pose.stamp_ = plan_to_global_transform.stamp_;
        tf_pose.frame_id_ = global_frame;
        tf::poseStampedTFToMsg(tf_pose, newer_pose);
        transformed_plan.push_back(newer_pose);

        // Return the index of the current goal point (inside the distance threshold)
        if (current_goal_idx)
          *current_goal_idx = int(global_plan.size()) - 1;
      }
      else
      {
        // Return the index of the current goal point (inside the distance threshold)
        if (current_goal_idx)
          *current_goal_idx = i - 1; // subtract 1, since i was increased once before leaving the loop
      }

      // Return the transformation from the global plan to the global planning frame if desired
      if (tf_plan_to_global)
        *tf_plan_to_global = plan_to_global_transform;
    }
    catch (tf::LookupException &ex)
    {
      ROS_ERROR("No Transform available Error: %s\n", ex.what());
      return false;
    }
    catch (tf::ConnectivityException &ex)
    {
      ROS_ERROR("Connectivity Error: %s\n", ex.what());
      return false;
    }
    catch (tf::ExtrapolationException &ex)
    {
      ROS_ERROR("Extrapolation Error: %s\n", ex.what());
      if (global_plan.size() > 0)
        ROS_ERROR("Global Frame: %s Plan Frame size %d: %s\n", global_frame.c_str(), (unsigned int)global_plan.size(), global_plan[0].header.frame_id.c_str());

      return false;
    }

    return true;
  }

  bool RegulatedPurePursuitController::pruneGlobalPlan(const tf::TransformListener &tf, const tf::Stamped<tf::Pose> &global_pose, std::vector<geometry_msgs::PoseStamped> &global_plan, double dist_behind_robot)
  {
    if (global_plan.empty())
      return true;

    try
    {
      // transform robot pose into the plan frame (we do not wait here, since pruning not crucial, if missed a few times)
      tf::StampedTransform global_to_plan_transform;
      tf.lookupTransform(global_plan.front().header.frame_id, global_pose.frame_id_, ros::Time(0), global_to_plan_transform);
      tf::Stamped<tf::Pose> robot;
      robot.setData(global_to_plan_transform * global_pose);

      double dist_thresh_sq = dist_behind_robot * dist_behind_robot;

      // iterate plan until a pose close the robot is found
      std::vector<geometry_msgs::PoseStamped>::iterator it = global_plan.begin();
      std::vector<geometry_msgs::PoseStamped>::iterator erase_end = it;
      while (it != global_plan.end())
      {
        double dx = robot.getOrigin().x() - it->pose.position.x;
        double dy = robot.getOrigin().y() - it->pose.position.y;
        double dist_sq = dx * dx + dy * dy;
        if (dist_sq < dist_thresh_sq)
        {
          erase_end = it;
          break;
        }
        ++it;
      }
      if (erase_end == global_plan.end())
        return false;

      if (erase_end != global_plan.begin())
        global_plan.erase(global_plan.begin(), erase_end);
    }
    catch (const tf::TransformException &ex)
    {
      ROS_DEBUG("Cannot prune path since no transform is available: %s\n", ex.what());
      return false;
    }
    return true;
  }

  double RegulatedPurePursuitController::costAtPose(const double &x, const double &y)
  {
    unsigned int mx, my;

    if (!costmap_->worldToMap(x, y, mx, my))
    {
      ROS_ERROR("RegulatedPurePursuitController: Dimensions of the costmap are too small "
                "to encapsulate the robot footprint at current speeds!");
    }

    unsigned char cost = costmap_->getCost(mx, my);
    return static_cast<double>(cost);
  }

  bool RegulatedPurePursuitController::inCollision(
      const double &x,
      const double &y,
      const double &theta)
  {
    unsigned int mx, my;

    if (!costmap_->worldToMap(x, y, mx, my))
    {
      ROS_WARN_THROTTLE(1.0, "The dimensions of the costmap is too small to successfully check for "
                             "collisions as far ahead as requested. Proceed at your own risk, slow the robot, or "
                             "increase your costmap size.");
      return true;
    }

    double footprint_cost = costmap_model_->footprintCost(
        x, y, theta, footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius);

    return footprint_cost < 0;
  }

  // 给外部调用
  bool RegulatedPurePursuitController::check_collision(const double linear_vel, const double linear_vel_y, const double angular_vel)
  {

    tf::Stamped<tf::Pose> tf_robot_pose;
    costmap_ros_->getRobotPose(tf_robot_pose);
    tf::poseStampedTFToMsg(tf_robot_pose, robot_pose_);

    bool res = isCollisionImminent(robot_pose_, linear_vel, angular_vel, linear_vel_y, robot_cur_speed_, robot_to_goal_dist_, robot_pre_pose_);
    return res;
  }

  // 安全检测
  bool RegulatedPurePursuitController::isCollisionImminent(
      const geometry_msgs::PoseStamped &robot_pose,
      const double &linear_vel,
      const double &angular_vel,
      const double &linear_vel_y,
      const geometry_msgs::Twist robot_cur_speed,
      const double robot_to_goal_dist,
      geometry_msgs::PoseStamped &robot_pre_pose)
  {
    // check current point is OK
    if (inCollision(
            robot_pose.pose.position.x, robot_pose.pose.position.y,
            tf::getYaw(robot_pose.pose.orientation)))
    {
      return true;
    }

    // visualization messages
    geometry_msgs::PolygonStamped predict_path_footprint;
    predict_path_footprint.header.frame_id = "map";
    predict_path_footprint.header.stamp = robot_pose.header.stamp;
    predict_path_footprint.polygon.points.resize(4);

    nav_msgs::Path arc_pts_msg;
    arc_pts_msg.header.frame_id = "map";
    arc_pts_msg.header.stamp = robot_pose.header.stamp;
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.frame_id = arc_pts_msg.header.frame_id;
    pose_msg.header.stamp = arc_pts_msg.header.stamp;

    geometry_msgs::Pose2D curr_pose;
    curr_pose.theta = tf::getYaw(robot_pose.pose.orientation);

    // 更新robot_pre_pose的位置和朝向
    auto update_pre_pose = [&]()
    {
      robot_pre_pose.pose.position.x = curr_pose.x;
      robot_pre_pose.pose.position.y = curr_pose.y;
      robot_pre_pose.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), curr_pose.theta));
    };

    // 最小距离检测
    for (int i = 0; i < 13 && robot_cur_speed.linear.x > 0.55 && robot_to_goal_dist > 1.0; i++)
    {
      curr_pose.x = robot_pose.pose.position.x + 0.025 * i * cos(curr_pose.theta);
      curr_pose.y = robot_pose.pose.position.y + 0.025 * i * sin(curr_pose.theta);
      curr_pose.theta = tf::getYaw(robot_pose.pose.orientation); // + (0.0 * i) * angular_vel;

      // check for collision at the projected pose
      if (inCollision(curr_pose.x, curr_pose.y, curr_pose.theta))
      {

        ROS_WARN("linear  > 0.5   front  has  obs  stop !!!");
        update_pre_pose();
        return true;
      }
    }

    // control_duration_ control_frequency
    int count = 10;
    for (int i = 0; i < count /*&& linear_vel != 0*/; i++)
    {

      curr_pose.x = robot_pose.pose.position.x + (0.1 * i) * linear_vel * cos(curr_pose.theta);

      if (chassis_type_ != "MK" && chassis_type_ != "FR")
      {
        if (linear_vel_y == 0)
        {
          curr_pose.y = robot_pose.pose.position.y + (0.1 * i) * linear_vel * sin(curr_pose.theta);
          curr_pose.theta = tf::getYaw(robot_pose.pose.orientation) + (0.1 * i) * angular_vel; // robot_cur_speed.angular.z;
        }
        else
        {
          double th = curr_pose.theta + linear_vel_y;
          if (linear_vel >= 0)
          {
            curr_pose.x = robot_pose.pose.position.x + linear_vel * cos(th) * (0.1 * i);
            curr_pose.y = robot_pose.pose.position.y + linear_vel * sin(th) * (0.1 * i);
          }
          else
          {
            th += M_PI;
            curr_pose.x = robot_pose.pose.position.x - linear_vel * cos(th) * (0.1 * i);
            curr_pose.y = robot_pose.pose.position.y - linear_vel * sin(th) * (0.1 * i);
          }
        }
      }

      else
      {
        double scaled = 0.1;
        if (linear_vel < 0)
          scaled = 0.07;
        curr_pose.y = robot_pose.pose.position.y + (scaled * i) * linear_vel * sin(curr_pose.theta);
        curr_pose.theta = tf::getYaw(robot_pose.pose.orientation) + (scaled * i) * linear_vel * tan(angular_vel) / wheel_base_;
      }

      // store it for visualization
      pose_msg.pose.position.x = curr_pose.x;
      pose_msg.pose.position.y = curr_pose.y;
      pose_msg.pose.position.z = 0.01;
      arc_pts_msg.poses.push_back(pose_msg);

      // check for collision at the projected pose
      if (inCollision(curr_pose.x, curr_pose.y, curr_pose.theta))
      {
        carrot_arc_pub_.publish(arc_pts_msg);

        if (footprint_spec_.size() != 4)
        {
          ROS_WARN("[RegulatedPurePursuitController]: footprint should have 4 points! skip footprint visualization");
          return true;
        }

        predict_path_footprint.polygon.points[0].x = curr_pose.x + footprint_spec_[0].x * cos(curr_pose.theta) - footprint_spec_[0].y * sin(curr_pose.theta);
        predict_path_footprint.polygon.points[0].y = curr_pose.y + footprint_spec_[0].x * sin(curr_pose.theta) + footprint_spec_[0].y * cos(curr_pose.theta);
        predict_path_footprint.polygon.points[0].z = 0.01;

        predict_path_footprint.polygon.points[1].x = curr_pose.x + footprint_spec_[1].x * cos(curr_pose.theta) - footprint_spec_[1].y * sin(curr_pose.theta);
        predict_path_footprint.polygon.points[1].y = curr_pose.y + footprint_spec_[1].x * sin(curr_pose.theta) + footprint_spec_[1].y * cos(curr_pose.theta);
        predict_path_footprint.polygon.points[1].z = 0.01;

        predict_path_footprint.polygon.points[2].x = curr_pose.x + footprint_spec_[2].x * cos(curr_pose.theta) - footprint_spec_[2].y * sin(curr_pose.theta);
        predict_path_footprint.polygon.points[2].y = curr_pose.y + footprint_spec_[2].x * sin(curr_pose.theta) + footprint_spec_[2].y * cos(curr_pose.theta);
        predict_path_footprint.polygon.points[2].z = 0.01;

        predict_path_footprint.polygon.points[3].x = curr_pose.x + footprint_spec_[3].x * cos(curr_pose.theta) - footprint_spec_[3].y * sin(curr_pose.theta);
        predict_path_footprint.polygon.points[3].y = curr_pose.y + footprint_spec_[3].x * sin(curr_pose.theta) + footprint_spec_[3].y * cos(curr_pose.theta);
        predict_path_footprint.polygon.points[3].z = 0.01;

        predict_path_footprint_pub_.publish(predict_path_footprint);
        update_pre_pose();

        return true;
      }
    }

    carrot_arc_pub_.publish(arc_pts_msg);

    return false;
  }

  /**
   * Helper methods
   */

  void RegulatedPurePursuitController::createPathMsg(const std::vector<geometry_msgs::PoseStamped> &plan, nav_msgs::Path &path)
  {

    path.header = plan[0].header;
    for (int i = 0; i < plan.size(); i++)
    {
      path.poses.push_back(plan[i]);
    }
  }

  geometry_msgs::PointStamped RegulatedPurePursuitController::createCarrotMsg(const geometry_msgs::PoseStamped &carrot_pose)
  {
    geometry_msgs::PointStamped carrot_msg;
    carrot_msg.header = carrot_pose.header;
    carrot_msg.point.x = carrot_pose.pose.position.x;
    carrot_msg.point.y = carrot_pose.pose.position.y;
    carrot_msg.point.z = 0.01; // publish right over map to stand out
    return carrot_msg;
  }

  // Get the size of the costmap
  double RegulatedPurePursuitController::getCostmapMaxExtent() const
  {
    const double max_costmap_dim_meters = std::max(
        costmap_->getSizeInMetersX(), costmap_->getSizeInMetersX());

    return max_costmap_dim_meters / 2.0;
  }

  void RegulatedPurePursuitController::getRobotVel(geometry_msgs::Twist &speed)
  {
    nav_msgs::Odometry robot_odom;

    odom_helper_.getOdom(robot_odom);

    speed.linear.x = robot_odom.twist.twist.linear.x;
    speed.angular.z = robot_odom.twist.twist.angular.z;
  }

  std::vector<geometry_msgs::Point> RegulatedPurePursuitController::createExtendedFootprint(
      const std::vector<geometry_msgs::Point> &original_footprint,
      const geometry_msgs::PoseStamped &robot_pose)
  {
    std::vector<geometry_msgs::Point> extended_footprint;

    if (original_footprint.size() != 4)
    {
      ROS_WARN("[RegulatedPurePursuitController]: Original footprint should have 4 points!");
      return extended_footprint;
    }

    // 创建相对于base_link的8点足迹
    const geometry_msgs::Point &top_left = original_footprint[0];     // 左上
    const geometry_msgs::Point &top_right = original_footprint[1];    // 右上
    const geometry_msgs::Point &bottom_right = original_footprint[2]; // 右下
    const geometry_msgs::Point &bottom_left = original_footprint[3];  // 左下

    // 计算中点
    geometry_msgs::Point top_mid, right_mid, bottom_mid, left_mid;

    top_mid.x = (top_left.x + top_right.x) / 2.0;
    top_mid.y = (top_left.y + top_right.y) / 2.0;
    top_mid.z = top_left.z;

    right_mid.x = (top_right.x + bottom_right.x) / 2.0;
    right_mid.y = (top_right.y + bottom_right.y) / 2.0;
    right_mid.z = top_right.z;

    bottom_mid.x = (bottom_right.x + bottom_left.x) / 2.0;
    bottom_mid.y = (bottom_right.y + bottom_left.y) / 2.0;
    bottom_mid.z = bottom_right.z;

    left_mid.x = (bottom_left.x + top_left.x) / 2.0;
    left_mid.y = (bottom_left.y + top_left.y) / 2.0;
    left_mid.z = bottom_left.z;

    // 创建相对于base_link的8点足迹
    std::vector<geometry_msgs::Point> base_link_footprint = {
        top_left,     // 0: 左上顶点
        top_mid,      // 1: 上边中点
        top_right,    // 2: 右上顶点
        right_mid,    // 3: 右边中点
        bottom_right, // 4: 右下顶点
        bottom_mid,   // 5: 下边中点
        bottom_left,  // 6: 左下顶点
        left_mid      // 7: 左边中点
    };

    // 将每个点转换到世界坐标系
    tf2::Transform robot_tf;
    tf2::fromMsg(robot_pose.pose, robot_tf);

    for (const auto &local_point : base_link_footprint)
    {
      // 创建tf2::Vector3表示局部点
      tf2::Vector3 local_vec(local_point.x, local_point.y, local_point.z);

      // 转换到世界坐标系
      tf2::Vector3 world_vec = robot_tf * local_vec;

      // 存储到结果中
      geometry_msgs::Point world_point;
      world_point.x = world_vec.x();
      world_point.y = world_vec.y();
      world_point.z = world_vec.z();

      extended_footprint.push_back(world_point);
    }

    return extended_footprint;
  }
}
