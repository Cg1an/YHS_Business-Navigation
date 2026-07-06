/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2016,
 *  TU Dortmund - Institute of Control Theory and Systems Engineering.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the institute nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Christoph Rösmann
 *********************************************************************/

#include <teb_local_planner/teb_local_planner_ros.h>

#include <tf_conversions/tf_eigen.h>

#include <boost/algorithm/string.hpp>

// pluginlib macros
#include <pluginlib/class_list_macros.h>

#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/factory.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/solvers/csparse/linear_solver_csparse.h"
#include "g2o/solvers/cholmod/linear_solver_cholmod.h"

// register this planner as a BaseLocalPlanner plugin
PLUGINLIB_EXPORT_CLASS(teb_local_planner::TebLocalPlannerROS, nav_core::BaseLocalPlanner)

namespace teb_local_planner
{

  TebLocalPlannerROS::TebLocalPlannerROS() : costmap_ros_(NULL), tf_(NULL), costmap_model_(NULL),
                                             costmap_converter_loader_("costmap_converter", "costmap_converter::BaseCostmapToPolygons"),
                                             dynamic_recfg_(NULL), custom_via_points_active_(false), goal_reached_(false), no_infeasible_plans_(0),
                                             last_preferred_rotdir_(RotType::none), initialized_(false), is_in_narrow_region_(false), use_straight_plan_(true) // dxs
  {
  }

  TebLocalPlannerROS::~TebLocalPlannerROS()
  {
  }

  void TebLocalPlannerROS::reconfigureCB(TebLocalPlannerReconfigureConfig &config, uint32_t level)
  {
    cfg_.reconfigure(config);
  }

  void TebLocalPlannerROS::initialize(std::string name, tf::TransformListener *tf, costmap_2d::Costmap2DROS *costmap_ros)
  {
    // check if the plugin is already initialized
    if (!initialized_)
    {
      // create Node Handle with name of plugin (as used in move_base for loading)
      ros::NodeHandle nh("~/" + name);

      // get parameters of TebConfig via the nodehandle and override the default config
      cfg_.loadRosParamFromNodeHandle(nh);

      // reserve some memory for obstacles
      obstacles_.reserve(500);

      // create visualization instance
      visualization_ = TebVisualizationPtr(new TebVisualization(nh, cfg_));

      // create robot footprint/contour model for optimization
      RobotFootprintModelPtr robot_model = getRobotFootprintFromParamServer(nh);

      // create the planner instance
      if (cfg_.hcp.enable_homotopy_class_planning)
      {
        planner_ = PlannerInterfacePtr(new HomotopyClassPlanner(cfg_, &obstacles_, robot_model, visualization_, &via_points_));
        ROS_INFO("Parallel planning in distinctive topologies enabled.");
      }
      else
      {
        planner_ = PlannerInterfacePtr(new TebOptimalPlanner(cfg_, &obstacles_, robot_model, visualization_, &via_points_));
        ROS_INFO("Parallel planning in distinctive topologies disabled.");
      }

      // init other variables
      tf_ = tf;
      costmap_ros_ = costmap_ros;
      costmap_ = costmap_ros_->getCostmap(); // locking should be done in MoveBase.

      costmap_model_ = boost::make_shared<base_local_planner::CostmapModel>(*costmap_);

      global_frame_ = costmap_ros_->getGlobalFrameID();
      cfg_.map_frame = global_frame_;
      robot_base_frame_ = costmap_ros_->getBaseFrameID();

      // 障碍物距离
      obs_dist_temp_ = cfg_.obstacles.min_obstacle_dist;

      // Initialize a costmap to polygon converter
      if (!cfg_.obstacles.costmap_converter_plugin.empty())
      {
        try
        {
          costmap_converter_ = costmap_converter_loader_.createInstance(cfg_.obstacles.costmap_converter_plugin);
          std::string converter_name = costmap_converter_loader_.getName(cfg_.obstacles.costmap_converter_plugin);
          // replace '::' by '/' to convert the c++ namespace to a NodeHandle namespace
          boost::replace_all(converter_name, "::", "/");
          costmap_converter_->setOdomTopic(cfg_.odom_topic);
          costmap_converter_->initialize(ros::NodeHandle(nh, "costmap_converter/" + converter_name));
          costmap_converter_->setCostmap2D(costmap_);

          costmap_converter_->startWorker(ros::Rate(cfg_.obstacles.costmap_converter_rate), costmap_, cfg_.obstacles.costmap_converter_spin_thread);
          ROS_INFO_STREAM("Costmap conversion plugin " << cfg_.obstacles.costmap_converter_plugin << " loaded.");
        }
        catch (pluginlib::PluginlibException &ex)
        {
          ROS_WARN("The specified costmap converter plugin cannot be loaded. All occupied costmap cells are treaten as point obstacles. Error message: %s", ex.what());
          costmap_converter_.reset();
        }
      }
      else
        ROS_INFO("No costmap conversion plugin specified. All occupied costmap cells are treaten as point obstacles.");

      // Get footprint of the robot and minimum and maximum distance from the center of the robot to its footprint vertices.
      footprint_spec_ = costmap_ros_->getRobotFootprint();
      costmap_2d::calculateMinAndMaxDistances(footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius);

      // init the odom helper to receive the robot's velocity from odom messages
      odom_helper_.setOdomTopic(cfg_.odom_topic);

      // setup dynamic reconfigure
      dynamic_recfg_ = boost::make_shared<dynamic_reconfigure::Server<TebLocalPlannerReconfigureConfig>>(nh);
      dynamic_reconfigure::Server<TebLocalPlannerReconfigureConfig>::CallbackType cb = boost::bind(&TebLocalPlannerROS::reconfigureCB, this, _1, _2);
      dynamic_recfg_->setCallback(cb);

      // validate optimization footprint and costmap footprint
      validateFootprints(robot_model->getInscribedRadius(), robot_inscribed_radius_, cfg_.obstacles.min_obstacle_dist);

      // setup callback for custom obstacles
      custom_obst_sub_ = nh.subscribe("obstacles", 1, &TebLocalPlannerROS::customObstacleCB, this);

      // setup callback for custom via-points
      via_points_sub_ = nh.subscribe("via_points", 1, &TebLocalPlannerROS::customViaPointsCB, this);

      // 发布虚拟障碍物
      ros::NodeHandle nh_single;
      virtual_obs_pub_ = nh_single.advertise<geometry_msgs::Polygon>("by_teb_add_virtual_obs", 1);

      through_path_pub_ = nh_single.advertise<nav_msgs::Path>("through_path", 1);
      trans_global_plan_pub_ = nh_single.advertise<nav_msgs::Path>("trans_global_plan", 1); // dxs
      check_marker_pub_ = nh.advertise<visualization_msgs::Marker>("check_point_marker", 1);
      interploated1_path_pub_ = nh.advertise<nav_msgs::Path>("interploated_path1", 1);
      interploated2_path_pub_ = nh.advertise<nav_msgs::Path>("interploated_path2", 1);
      // 订阅窄通道
      set_region_sub_ = nh_single.subscribe("set_region", 1, &TebLocalPlannerROS::set_region_CB, this);

      // dxs
      in_narrow_region_sub_ = nh_single.subscribe<std_msgs::Bool>("is_in_narrow_region", 10, &TebLocalPlannerROS::is_in_narrow_region_callback, this);
      use_straight_plan_sub_ = nh_single.subscribe<std_msgs::Bool>("/move_base/use_straight_plan", 1, &TebLocalPlannerROS::use_straight_plan_callback, this);

      // initialize failure detector
      ros::NodeHandle nh_move_base("~");
      double controller_frequency = 5;
      nh_move_base.param("controller_frequency", controller_frequency, controller_frequency);
      failure_detector_.setBufferLength(std::round(cfg_.recovery.oscillation_filter_duration * controller_frequency));

      // set initialized flag
      initialized_ = true;

      ROS_DEBUG("teb_local_planner plugin initialized.");
    }
    else
    {
      ROS_WARN("teb_local_planner has already been initialized, doing nothing.");
    }
  }

  // dxs
  void TebLocalPlannerROS::is_in_narrow_region_callback(const std_msgs::Bool::ConstPtr &msg)
  {
    is_in_narrow_region_ = msg->data;
  }

  void TebLocalPlannerROS::use_straight_plan_callback(const std_msgs::Bool::ConstPtr &msg)
  {
    use_straight_plan_ = msg->data;
  }

  // 窄道区域回调函数
  void TebLocalPlannerROS::set_region_CB(const yhs_msgs::SetRegionConstPtr &region_msg)
  {
    for (int i = 0; i < region_msg->narrow_area.size(); i++)
    {
      narrow_region_.push_back(region_msg->narrow_area[i]);
    }
  }

  bool TebLocalPlannerROS::setPlan(const std::vector<geometry_msgs::PoseStamped> &orig_global_plan)
  {
    // check if plugin is initialized
    if (!initialized_)
    {
      ROS_ERROR("teb_local_planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    // store the global plan
    global_plan_.clear();
    global_plan_ = orig_global_plan;

    // we do not clear the local planner here, since setPlan is called frequently whenever the global planner updates the plan.
    // the local planner checks whether it is required to reinitialize the trajectory or not within each velocity computation step.

    // reset goal_reached_ flag
    goal_reached_ = false;

    return true;
  }

  void TebLocalPlannerROS::setNewGoal()
  {
    get_new_goal_ = 1;

    add_virtual_obs_msg_.points.clear();
    virtual_obs_pub_.publish(add_virtual_obs_msg_);

    last_center_point_.x = 0;
    last_center_point_.y = 0;
    last_obs_time_ = ros::Time::now();
    last_dynamic_obs_time_ = ros::Time::now();

    nav_back_to_goal_dist_small_zero_dot_n_m_ = false;
  }

  void TebLocalPlannerROS::setFlag(const bool is_in_narrow_region, const int nav_mode, const uint8_t nav_type)
  {
    // is_in_narrow_region_ = is_in_narrow_region; //dxs
    nav_mode_ = nav_mode;
    nav_type_ = nav_type; // dxs add
  }

  bool TebLocalPlannerROS::getPath(std::vector<geometry_msgs::PoseStamped> &get_path)
  {
    get_path.clear();

    nav_msgs::Path teb_path;
    planner_->getPath(teb_path);

    if (now_stop_ == 1000)
    {
      teb_path.poses.clear();
      teb_path.poses = through_global_path_;
    }

    for (int i = 0; i < teb_path.poses.size(); i++)
    {
      teb_path.poses[i].header.frame_id = "map";
      get_path.push_back(teb_path.poses[i]);
    }

    return true;
  }

  // 转换为局部坐标
  bool TebLocalPlannerROS::transformPose(
      const std::string frame,
      const geometry_msgs::PoseStamped &in_pose,
      geometry_msgs::PoseStamped &out_pose)
  {
    if (in_pose.header.frame_id == frame)
    {
      out_pose = in_pose;
      return true;
    }

    try
    {
      tf_->transformPose(frame, in_pose, out_pose);
      out_pose.header.frame_id = frame;
      return true;
    }
    catch (tf2::TransformException &ex)
    {
      ROS_ERROR("Exception in transformPose: %s", ex.what());
    }
    return false;
  }

  // 找到距离对应点,局部路径
  geometry_msgs::PoseStamped TebLocalPlannerROS::getLookAheadPoint(
      const double &lookahead_dist, const std::vector<geometry_msgs::PoseStamped> &transformed_plan)
  {
    auto goal_pose_it = std::find_if(
        transformed_plan.begin(), transformed_plan.end(), [&](const auto &ps)
        { return std::hypot(ps.pose.position.x, ps.pose.position.y) >= lookahead_dist; });

    if (goal_pose_it == transformed_plan.end())
    {
      goal_pose_it = std::prev(transformed_plan.end());
    }

    return *goal_pose_it;
  }

  // 找到距离对应点,全局路径
  geometry_msgs::PoseStamped TebLocalPlannerROS::getLookGlobalAheadPoint(
      const double &lookahead_dist,
      const std::vector<geometry_msgs::PoseStamped> &transformed_plan)
  {
    auto goal_pose_it = std::find_if(
        transformed_plan.begin(), transformed_plan.end(), [&](const auto &ps)
        { return std::hypot(ps.pose.position.x - transformed_plan[0].pose.position.x,
                            ps.pose.position.y - transformed_plan[0].pose.position.y) >= lookahead_dist; });

    if (goal_pose_it == transformed_plan.end())
    {
      goal_pose_it = std::prev(transformed_plan.end());
    }

    return *goal_pose_it;
  }

  void TebLocalPlannerROS::smoothPath(std::vector<geometry_msgs::PoseStamped> &path, double angle_threshold)
  {
    if (path.empty())
      return;

    bool is_run;
    size_t pose_size = path.size();
    int max_iterations = 1000;

    for (int iteration = 0; iteration < max_iterations; ++iteration)
    {
      is_run = false;

      // Iterate over all segments
      for (size_t i = 1; i < pose_size - 1; ++i)
      {
        // Extract points
        double px = path[i - 1].pose.position.x;
        double py = path[i - 1].pose.position.y;
        double cx = path[i].pose.position.x;
        double cy = path[i].pose.position.y;
        double nx = path[i + 1].pose.position.x;
        double ny = path[i + 1].pose.position.y;

        // Compute angles
        double a_p = normalizeAngle(atan2(cy - py, cx - px));
        double a_n = normalizeAngle(atan2(ny - cy, nx - cx));

        // Compute the angle difference
        double angle_diff = std::fabs(a_p - a_n);
        if (angle_diff > angle_threshold)
        {
          // Smooth the path
          path[i].pose.position.x = (px + nx) / 2;
          path[i].pose.position.y = (py + ny) / 2;
          is_run = true;
        }
      }
      // Exit if no more changes are made
      if (!is_run)
        break;
    }
  }

  bool TebLocalPlannerROS::computeVelocityCommands(geometry_msgs::Twist &cmd_vel)
  {
    // check if plugin initialized
    if (!initialized_)
    {
      ROS_ERROR("teb_local_planner has not been initialized, please call initialize() before using this planner");
      return false;
    }

    cmd_vel.linear.x = 0;
    cmd_vel.linear.y = 0;
    cmd_vel.angular.z = 0;
    goal_reached_ = false;

    // Get robot pose
    tf::Stamped<tf::Pose> robot_pose;
    costmap_ros_->getRobotPose(robot_pose);
    robot_pose_ = PoseSE2(robot_pose);

    // Get robot velocity
    tf::Stamped<tf::Pose> robot_vel_tf;
    odom_helper_.getRobotVel(robot_vel_tf);
    robot_vel_.linear.x = robot_vel_tf.getOrigin().getX();
    robot_vel_.linear.y = robot_vel_tf.getOrigin().getY();
    robot_vel_.angular.z = tf::getYaw(robot_vel_tf.getRotation());

    // prune global plan to cut off parts of the past (spatially before the robot)
    pruneGlobalPlan(*tf_, robot_pose, global_plan_, cfg_.trajectory.global_plan_prune_distance);

    // Transform global plan to the frame of interest (w.r.t. the local costmap)
    std::vector<geometry_msgs::PoseStamped> transformed_plan;
    int goal_idx;
    tf::StampedTransform tf_plan_to_global;
    if (!transformGlobalPlan(*tf_, global_plan_, robot_pose, *costmap_, global_frame_, cfg_.trajectory.max_global_plan_lookahead_dist,
                             transformed_plan, &goal_idx, &tf_plan_to_global))
    {
      ROS_WARN("Could not transform the global plan to the frame of the controller");
      return false;
    }

    // DXS ADD: 自由导航直线规划时，提高跟随性
    if (use_straight_plan_)
    {
      cfg_.trajectory.global_plan_viapoint_sep = 0.1;
    }
    else
    {
      cfg_.trajectory.global_plan_viapoint_sep = -0.1;
    }
    // update via-points container
    if (!custom_via_points_active_)
      updateViaPointsContainer(transformed_plan, cfg_.trajectory.global_plan_viapoint_sep);

    // check if global goal is reached
    tf::Stamped<tf::Pose> global_goal;
    tf::poseStampedMsgToTF(global_plan_.back(), global_goal);
    global_goal.setData(tf_plan_to_global * global_goal);
    double dx = global_goal.getOrigin().getX() - robot_pose_.x();
    double dy = global_goal.getOrigin().getY() - robot_pose_.y();

    double to_goal_dist = fabs(std::sqrt(dx * dx + dy * dy));

    double delta_orient = g2o::normalize_theta(tf::getYaw(global_goal.getRotation()) - robot_pose_.theta());
    if (to_goal_dist < cfg_.goal_tolerance.xy_goal_tolerance)
    {
      goal_reached_ = true;
    }

    // check if we should enter any backup mode and apply settings
    configureBackupModes(transformed_plan, goal_idx);

    // Return false if the transformed global plan is empty
    if (transformed_plan.empty())
    {
      ROS_WARN("Transformed plan is empty. Cannot determine a local plan.");
      return false;
    }

    // Get current goal point (last point of the transformed plan)
    tf::Stamped<tf::Pose> goal_point;
    tf::poseStampedMsgToTF(transformed_plan.back(), goal_point);
    robot_goal_.x() = goal_point.getOrigin().getX();
    robot_goal_.y() = goal_point.getOrigin().getY();
    if (cfg_.trajectory.global_plan_overwrite_orientation)
    {
      robot_goal_.theta() = estimateLocalGoalOrientation(global_plan_, goal_point, goal_idx, tf_plan_to_global);
      // overwrite/update goal orientation of the transformed plan with the actual goal (enable using the plan as initialization)
      transformed_plan.back().pose.orientation = tf::createQuaternionMsgFromYaw(robot_goal_.theta());
    }
    else
    {
      robot_goal_.theta() = tf::getYaw(goal_point.getRotation());
    }

    // overwrite/update start of the transformed plan with the actual robot position (allows using the plan as initial trajectory)
    if (transformed_plan.size() == 1) // plan only contains the goal
    {
      transformed_plan.insert(transformed_plan.begin(), geometry_msgs::PoseStamped()); // insert start (not yet initialized)
    }
    tf::poseTFToMsg(robot_pose, transformed_plan.front().pose); // update start;

    // clear currently existing obstacles
    obstacles_.clear();

    // Update obstacle container with costmap information or polygons provided by a costmap_converter plugin
    if (costmap_converter_)
      updateObstacleContainerWithCostmapConverter();
    else
      updateObstacleContainerWithCostmap();

    // also consider custom obstacles (must be called after other updates, since the container is not cleared)
    updateObstacleContainerWithCustomObstacles();

    // Do not allow config changes during the following optimization step
    boost::mutex::scoped_lock cfg_lock(cfg_.configMutex());

    // 加宽底盘尺寸来检测目标点附近障碍物
    std::vector<geometry_msgs::Point> footprint_spec_temp_big;
    std::vector<geometry_msgs::Point> footprint_spec_temp_little;
    std::vector<geometry_msgs::Point> footprint_spec_temp_start_nav;
    for (int i = 0; i < footprint_spec_.size(); i++)
    {
      geometry_msgs::Point temp;
      temp.x = fabs(footprint_spec_[i].x) + cfg_.custom_param.inc_foot_print;
      temp.y = fabs(footprint_spec_[i].y) + cfg_.custom_param.inc_foot_print;
      if (footprint_spec_[i].x < 0)
        temp.x = -temp.x;
      if (footprint_spec_[i].y < 0)
        temp.y = -temp.y;

      footprint_spec_temp_big.push_back(temp);

      temp.x = fabs(footprint_spec_[i].x) - cfg_.custom_param.inc_foot_print;
      temp.y = fabs(footprint_spec_[i].y) - cfg_.custom_param.inc_foot_print;
      if (footprint_spec_[i].x < 0)
        temp.x = -temp.x;
      if (footprint_spec_[i].y < 0)
        temp.y = -temp.y;

      footprint_spec_temp_little.push_back(temp);

      // 只增长车头
      temp.x = footprint_spec_[i].x;
      temp.y = footprint_spec_[i].y;
      if (temp.x > 0)
      {
        temp.x += cfg_.custom_param.start_nav_inc_foot_print;
        if (temp.y > 0)
          temp.y += 0.15;
        else
          temp.y -= 0.15;
      }

      footprint_spec_temp_start_nav.push_back(temp);
    }

    // 判断目标点附近有没有障碍物
    if (!is_in_narrow_region_ && to_goal_dist < cfg_.custom_param.dist_to_goal_check_obs) // 窄道区域内不做处理
    {
      if (costmap_model_.get()->footprintCost(global_goal.getOrigin().getX(), global_goal.getOrigin().getY(), tf::getYaw(global_goal.getRotation()),
                                              footprint_spec_temp_big, robot_inscribed_radius_, robot_circumscribed_radius) < 0)
      {
        ROS_WARN_THROTTLE(0.5, "[TebLocalPlannerROS]: goal big near has obs!!!");
        now_stop_ = 100;
        return false;
      }

      // 判断目标点附近有没有障碍物
      if (costmap_model_.get()->footprintCost(global_goal.getOrigin().getX(), global_goal.getOrigin().getY(), tf::getYaw(global_goal.getRotation()),
                                              footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius) < 0)
      {
        ROS_WARN_THROTTLE(0.5, "[TebLocalPlannerROS]: goal near has obs!!!");
        now_stop_ = 100;
        return false;
      }

      // 判断目标点附近有没有障碍物
      if (costmap_model_.get()->footprintCost(global_goal.getOrigin().getX(), global_goal.getOrigin().getY(), tf::getYaw(global_goal.getRotation()),
                                              footprint_spec_temp_little, robot_inscribed_radius_, robot_circumscribed_radius) < 0)
      {
        ROS_WARN_THROTTLE(0.5, "[TebLocalPlannerROS]: goal little near has obs!!!");
        now_stop_ = 100;
        return false;
      }
    }

    // DGT或者FW底盘，刚收到导航点时，根据条件调整方向
    //  int  front_check_res = costmap_model_.get()->footprintCost(robot_pose_.x(), robot_pose_.y(), robot_pose_.theta(),\
  //    footprint_spec_temp_start_nav, robot_inscribed_radius_, robot_circumscribed_radius);
    static bool just_start_self_rote = false;
    if (cfg_.chassis_type != "MK" && cfg_.chassis_type != "FR")
    {
      geometry_msgs::Point32 point;
      point.x = robot_pose_.x();
      point.y = robot_pose_.y();
      char near_has_obs = hasObsInLeftRight(point, point, 0.75) >> 4;

      // 判断机器人当前坐标和与全局路径坐标开始的差值
      if (transformed_plan.size() > 10)
      {
        double init_angle = atan2(transformed_plan[10].pose.position.y - robot_pose_.y(),
                                  transformed_plan[10].pose.position.x - robot_pose_.x());

        double delta_yaw = g2o::normalize_theta(init_angle - robot_pose_.theta());

        if (((fabs(delta_yaw) > 1.2 || just_start_self_rote) && get_new_goal_ == 1 && near_has_obs == 0 /*front_check_res >= 0*/))
        {
          just_start_self_rote = true;
          transformed_plan[0].pose.orientation = tf::createQuaternionMsgFromYaw(init_angle);

          if (fabs(delta_yaw) < 0.1)
          {
            just_start_self_rote = false;
          }
        }
        else
        {
          get_new_goal_ = 0;
        }
      }

      // 将目标点的方向临时改为与机器人前进方向一致
      double final_line_angle = atan2(transformed_plan[transformed_plan.size() - 1].pose.position.y - robot_pose_.y(),
                                      transformed_plan[transformed_plan.size() - 1].pose.position.x - robot_pose_.x());

      double final_line_angle_temp = final_line_angle;

      if (nav_mode_ == 1)
      {
        // final_line_angle_temp += 3.1415;
        transformed_plan[0].pose.orientation = tf::createQuaternionMsgFromYaw(robot_pose_.theta() + 3.1415);
      }

      transformed_plan[transformed_plan.size() - 1].pose.orientation = tf::createQuaternionMsgFromYaw(final_line_angle_temp);
    }

    // 阿克曼底盘后退到达目标点
    geometry_msgs::PoseStamped pose_in, pose_goal;
    {
      pose_in = transformed_plan.back();
      pose_in.header.frame_id = "/map";
      transformPose("/base_link", pose_in, pose_goal);
    }
    if ((to_goal_dist <= 0.2 || (pose_goal.pose.position.x > 0 && to_goal_dist <= 0.5)) && nav_mode_ == 1 &&
        (cfg_.chassis_type == "FR" || cfg_.chassis_type == "MK"))
    {
      nav_back_to_goal_dist_small_zero_dot_n_m_ = true;
      nav_mode_ = 0;
      planner_->clearPlanner();
      return false;
    }

    if ((cfg_.chassis_type == "FR" || cfg_.chassis_type == "MK") && nav_mode_ == 1)
    {
      transformed_plan[0].pose.orientation = tf::createQuaternionMsgFromYaw(robot_pose_.theta() + 3.1415);
      transformed_plan[transformed_plan.size() - 1].pose.orientation = tf::createQuaternionMsgFromYaw(robot_pose_.theta() + 3.1415);
    }

    // 在窄道内或者特定场景下，减小障碍物距离，使能够到达目标点
    if (is_in_narrow_region_ || cfg_.custom_param.is_to_reduce_obs_dist)
    {
      if (to_goal_dist <= cfg_.custom_param.dist_to_goal_reduce_obs)
      {
        cfg_.obstacles.min_obstacle_dist = cfg_.custom_param.reduce_obs_dist_to_this;
      }
      else
      {
        cfg_.obstacles.min_obstacle_dist = obs_dist_temp_;
      }
    }

    // 规划路径
    bool success = planner_->plan(transformed_plan, &robot_vel_, cfg_.goal_tolerance.free_goal_vel);
    if (!success)
    {
      planner_->clearPlanner(); // force reinitialization for next time
      ROS_WARN("teb_local_planner was not able to obtain a local plan for the current setting.");

      ++no_infeasible_plans_; // increase number of infeasible solutions in a row
      time_last_infeasible_plan_ = ros::Time::now();
      last_cmd_ = cmd_vel;
      return false;
    }

    // Check feasibility (but within the first few states only)
    if (cfg_.robot.is_footprint_dynamic)
    {
      // Update footprint of the robot and minimum and maximum distance from the center of the robot to its footprint vertices.
      footprint_spec_ = costmap_ros_->getRobotFootprint();
      costmap_2d::calculateMinAndMaxDistances(footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius);
    }

    nav_msgs::Path teb_path;
    planner_->getPath(teb_path);

    // 转化全局路径为局部坐标
    std::vector<geometry_msgs::PoseStamped> global_local_plan;
    for (auto &pose : transformed_plan)
    {
      try
      {
        geometry_msgs::PoseStamped transformed_point;

        transformed_point.header = pose.header;
        pose.header.stamp = ros::Time(0);
        pose.header.frame_id = "/map";

        // 进行坐标变换，将输入点从map坐标系转换到base_link坐标系
        transformPose("/base_link", pose, transformed_point);

        global_local_plan.push_back(transformed_point);
      }
      catch (tf::TransformException &ex)
      {
        ROS_ERROR("Failed to transform Global path: %s", ex.what());
      }
    }

    // 转化teb路径为局部坐标
    std::vector<geometry_msgs::PoseStamped> teb_poses = teb_path.poses;
    std::vector<geometry_msgs::PoseStamped> teb_local_plan;
    for (auto &pose : teb_poses)
    {
      try
      {
        geometry_msgs::PoseStamped transformed_point;

        transformed_point.header = pose.header;
        pose.header.stamp = ros::Time(0);
        pose.header.frame_id = "/map";

        // 进行坐标变换，将输入点从map坐标系转换到base_link坐标系
        transformPose("/base_link", pose, transformed_point);

        teb_local_plan.push_back(transformed_point);
      }
      catch (tf::TransformException &ex)
      {
        ROS_ERROR("Failed to transform Global path: %s", ex.what());
      }
    }

    // 动态障碍物避障优化
    double global_total_line_distance = 0;
    double teb_total_line_distance = 0;

    {
      int valid_num = 0;
      Eigen::Vector2d start_point(transformed_plan.front().pose.position.x, transformed_plan.front().pose.position.y);
      Eigen::Vector2d end_point(transformed_plan.back().pose.position.x, transformed_plan.back().pose.position.y);

      for (int i = 0; i < transformed_plan.size(); i += 2)
      {
        Eigen::Vector2d point(transformed_plan[i].pose.position.x, transformed_plan[i].pose.position.y);
        double line_distance = pointToLineDistance(point, start_point, end_point);

        if (line_distance > 0.1)
        {
          global_total_line_distance += line_distance;
          valid_num++;
        }
      }

      if (valid_num > 0)
      {
        global_total_line_distance /= valid_num;
        // std::cout << "valid_num : "<< valid_num  <<" global_total_line_distance : " << global_total_line_distance << std::endl;
      }
    }

    {
      int valid_num = 0;
      Eigen::Vector2d start_point(teb_local_plan.front().pose.position.x, teb_local_plan.front().pose.position.y);
      Eigen::Vector2d end_point(teb_local_plan.back().pose.position.x, teb_local_plan.back().pose.position.y);

      for (int i = 0; i < teb_local_plan.size(); i += 2)
      {
        Eigen::Vector2d point(teb_local_plan[i].pose.position.x, teb_local_plan[i].pose.position.y);
        double line_distance = pointToLineDistance(point, start_point, end_point);

        if (line_distance > 0.1)
        {
          teb_total_line_distance += line_distance;
          valid_num++;
        }
      }

      if (valid_num > 0)
      {
        teb_total_line_distance /= valid_num;
        // std::cout << "valid_num : "<< valid_num  <<" teb_total_line_distance : " << teb_total_line_distance << std::endl;
      }
    }

    geometry_msgs::PoseStamped global_look_pose = getLookGlobalAheadPoint(0.8, transformed_plan);
    geometry_msgs::PoseStamped teb_look_pose = getLookGlobalAheadPoint(0.8, teb_poses);
    geometry_msgs::PoseStamped global_look_pose1 = getLookGlobalAheadPoint(1.8, transformed_plan);
    geometry_msgs::PoseStamped teb_look_pose1 = getLookGlobalAheadPoint(1.8, teb_poses);

    double dx_1 = -global_look_pose.pose.position.x + teb_look_pose.pose.position.x;
    double dy_1 = -global_look_pose.pose.position.y + teb_look_pose.pose.position.y;
    double two_pose_dist1 = std::hypot(dx_1, dy_1); // 前视点0.8m处，全局路径和局部路径之间的距离

    double dx_2 = -global_look_pose1.pose.position.x + teb_look_pose1.pose.position.x;
    double dy_2 = -global_look_pose1.pose.position.y + teb_look_pose1.pose.position.y;
    double two_pose_dist2 = std::hypot(dx_2, dy_2); // 前视点1.8m处，全局路径和局部路径之间的距离

    // ROS_WARN("teb path: 1: %.3f , 2: %.3f , %.3f,  %.3f",two_pose_dist1,two_pose_dist2,\
  //           global_total_line_distance,teb_total_line_distance);

    if (global_total_line_distance <= cfg_.custom_param.global_total_line_distance &&
        teb_total_line_distance >= cfg_.custom_param.teb_total_line_distance &&
        (two_pose_dist1 > cfg_.custom_param.two_path_dist || two_pose_dist2 > cfg_.custom_param.two_path_dist))
    {
      nav_msgs::Path interpolated_path1;
      interpolated_path1.header.frame_id = "map";
      interpolated_path1.header.stamp = ros::Time::now();

      nav_msgs::Path interpolated_path2;
      interpolated_path2.header.frame_id = "map";
      interpolated_path2.header.stamp = ros::Time::now();

      geometry_msgs::PoseStamped new_point1;
      geometry_msgs::PoseStamped new_point2;

      // 是否复位
      bool clear = false;

      // 判断两点之间有没有障碍物
      if (two_pose_dist1 > cfg_.custom_param.two_path_dist)
      {
        int num_insertions = static_cast<int>(two_pose_dist1 / 0.03); // 计算插入点的数量
        for (int i = 1; i <= num_insertions; ++i)
        {
          double ratio = static_cast<double>(i) / (num_insertions + 1); // 计算插值比例
          // geometry_msgs::PoseStamped new_point;

          // 只计算 x 和 y 的插入点
          new_point1.pose.position.x = global_look_pose.pose.position.x + ratio * dx_1;
          new_point1.pose.position.y = global_look_pose.pose.position.y + ratio * dy_1;

          if (costmap_model_.get()->footprintCost(new_point1.pose.position.x, new_point1.pose.position.y, robot_pose_.theta(),
                                                  footprint_spec_temp_big, robot_inscribed_radius_, robot_circumscribed_radius) < 0)
          {
            clear = true;
            break;
          }
          interpolated_path1.poses.push_back(new_point1);
        }
      }

      if (two_pose_dist2 > cfg_.custom_param.two_path_dist)
      {
        int num_insertions = static_cast<int>(two_pose_dist2 / 0.03);
        for (int i = 2; i <= num_insertions; ++i)
        {
          double ratio = static_cast<double>(i) / (num_insertions + 1);
          // geometry_msgs::PoseStamped new_point;

          // 只计算 x 和 y 的插入点
          new_point2.pose.position.x = global_look_pose1.pose.position.x + ratio * dx_2;
          new_point2.pose.position.y = global_look_pose1.pose.position.y + ratio * dy_2;

          if (costmap_model_.get()->footprintCost(new_point2.pose.position.x, new_point2.pose.position.y, robot_pose_.theta(),
                                                  footprint_spec_temp_little, robot_inscribed_radius_, robot_circumscribed_radius) < 0)
          {
            clear = true;
            break;
          }
          interpolated_path2.poses.push_back(new_point2);
        }
      }

      if (clear)
      {
        planner_->clearPlanner();
        ROS_WARN("teb path too long , reset! two_pose_dist1: %.3f , two_pose_dist2: %.3f", two_pose_dist1, two_pose_dist2);
      }

      interploated1_path_pub_.publish(interpolated_path1);
      interploated2_path_pub_.publish(interpolated_path2);
    }

    uint8_t teb_num = 0;
    now_stop_ = 0;
    bool can_run = true;
    int use_points_num = 0;

    bool big_than_zero_dot_five = false;

    // 如果导航点在车体后方，且要过窄区域，将生成障碍物时间缩短为1s
    double cfg_obs_keep_time = cfg_.custom_param.obs_keep_time;
    geometry_msgs::PoseStamped after_goal_pose = getLookGlobalAheadPoint(0.6, teb_local_plan);
    if (after_goal_pose.pose.position.x < -0.2)
    {
      cfg_obs_keep_time = 1.0;
    }

    for (int i = 1; i < teb_poses.size(); i++)
    {
      double delta_x = teb_poses[i].pose.position.x - teb_poses[i - 1].pose.position.x;
      double delta_y = teb_poses[i].pose.position.y - teb_poses[i - 1].pose.position.y;
      double distance = sqrt(delta_x * delta_x + delta_y * delta_y);

      // 首先判断以机器人中心，左右半圆有没有障碍物
      geometry_msgs::Point32 center_point;
      center_point.x = (teb_poses[i].pose.position.x + teb_poses[i - 1].pose.position.x) / 2;
      center_point.y = (teb_poses[i].pose.position.y + teb_poses[i - 1].pose.position.y) / 2;
      double dx, dy, dx1, dy1;
      dx = robot_pose_.x() - center_point.x;
      dy = robot_pose_.y() - center_point.y;
      double distance_dx_dy = std::sqrt(dx * dx + dy * dy); // 机器人到teb两个路径点中点的距离

      unsigned char both = 0;
      bool center_point_has_obs = false;

      // 如果两个路径点之间间隔大于dist_two_point_path
      if (distance > cfg_.custom_param.dist_two_point_path && distance_dx_dy < cfg_.custom_param.dist_to_goal_up)
      {
        big_than_zero_dot_five = true;

        // 判断左右半圆的障碍物
        if (distance_dx_dy < cfg_.custom_param.dist_to_goal_up && distance > cfg_.custom_param.dist_two_point_path && both != 3)
        {
          now_stop_ = 10;

          // 两点成直线
          geometry_msgs::Point32 center_point_A, center_point_B;
          center_point_A.x = teb_poses[i].pose.position.x;
          center_point_A.y = teb_poses[i].pose.position.y;
          center_point_B.x = teb_poses[i - 1].pose.position.x;
          center_point_B.y = teb_poses[i - 1].pose.position.y;

          if (hasObsInLeftRight(center_point_A, center_point_B, 0.2) > 0)
            center_point_has_obs = true;

          both = hasObsInLeftRight(center_point_A, center_point_B, cfg_.custom_param.narrow_to_go_radius) & 0x0f;

          if (both != 3)
          {
            // ROS_INFO("both: %d, center_point.x: %.3f, center_point.y: %.3f",both,
            // center_point.x,center_point.y);

            // 有可能是机器人一边靠近障碍物，继续遍历
            continue;
          }
        }

        if (both != 3)
        {
          ROS_WARN_THROTTLE(1, "abandon narrow to go!");
          break;
        }

        // 障碍物保留时间
        double keep_time = (ros::Time::now() - last_obs_time_).toSec();

        // 判断中心点是否在窄道内
        geometry_msgs::PointStamped center_point_temp;
        center_point_temp.point.x = center_point.x;
        center_point_temp.point.y = center_point.y;
        bool center_point_is_in_narraow_region = false;
        for (int i = 0; i < narrow_region_.size(); i++)
        {
          center_point_is_in_narraow_region = pointInPolygon(center_point_temp, narrow_region_[i]);
          if (center_point_is_in_narraow_region)
            break;
        }
        if (center_point_is_in_narraow_region)
          break;

        // 尝试通过
        if (both == 3)
        {
          // 去掉后退的点
          for (int i = 1; i < teb_local_plan.size() - 1; i++)
          {
            if (std::hypot(teb_local_plan[i].pose.position.x, teb_local_plan[i].pose.position.y) > 1.0)
              break;

            if (teb_local_plan[i].pose.position.x > 0.2)
            {
              use_points_num = i;
              break;
            }

            if (std::hypot(teb_local_plan[i].pose.position.x, teb_local_plan[i].pose.position.y) >= 0.2 &&
                ((teb_local_plan[i].pose.position.x > -0.03 && pose_goal.pose.position.x > 0.3) ||
                 pose_goal.pose.position.x < -0.3))
            {
              use_points_num = i;
              break;
            }
          }

          now_stop_ = 1000;

          through_global_path_.clear();
          double length = 0;
          for (int i = 0; i < use_points_num + 1; i++)
          {
            through_global_path_.push_back(teb_poses[i]);
          }
          smoothPath(through_global_path_, 0.07);

          if (through_global_path_.size() > 1)
          {

            for (int i = 1; i < through_global_path_.size(); i++)
            {
              double x0 = through_global_path_[i - 1].pose.position.x,
                     y0 = through_global_path_[i - 1].pose.position.y,
                     x1 = through_global_path_[i].pose.position.x,
                     y1 = through_global_path_[i].pose.position.y;

              double angle = atan2(y1 - y0, x1 - x0);

              through_global_path_[i].pose.orientation = tf::createQuaternionMsgFromYaw(angle);

              if (costmap_model_.get()->footprintCost(x0, y0, angle, footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius) < 0)
              {
                can_run = false;
                ROS_WARN_THROTTLE(1, "narraow not to go!");
                break;
              }
            }
          }

          nav_msgs::Path path;
          path.header.stamp = ros::Time::now();
          path.header.frame_id = "map";

          // through_global_path_.resize(5);

          path.poses = through_global_path_;

          through_path_pub_.publish(path);
        }

        // 窄道是否尝试通过
        if (!cfg_.custom_param.narrow_to_go)
          can_run = false;

        // 不能通过
        if (use_points_num == 0)
        {
          can_run = false;
        }

        // 检测中心半径范围内的障碍，让Teb复位
        if (center_point_has_obs)
          can_run = false;

        if (!center_point_is_in_narraow_region && both == 3 && keep_time >= cfg_obs_keep_time && !is_in_narrow_region_ && !can_run)
        {
          // 添加圆形障碍物
          for (double angle = 0; angle <= 6.28; angle += 0.1)
          {
            geometry_msgs::Point32 point;
            point.x = center_point.x + 0.25 * cos(angle);
            point.y = center_point.y + 0.25 * sin(angle);

            dx = robot_pose_.x() - point.x;
            dy = robot_pose_.y() - point.y;
            double distance = std::sqrt(dx * dx + dy * dy);

            // 避免点在底盘内部
            if (distance > cfg_.custom_param.dist_to_goal_down)
              add_virtual_obs_msg_.points.push_back(point);
          }
          if (cfg_.custom_param.pub_virtual_obs)
            virtual_obs_pub_.publish(add_virtual_obs_msg_);
          last_center_point_ = center_point;
          last_obs_time_ = ros::Time::now();
          now_stop_ = 10;
        }

        break;
      }
    }
    if (!big_than_zero_dot_five)
    {
      last_obs_time_ = ros::Time::now();
    }

    // 判断路径有没有形成闭合，有则复位
    double three_meter = 0;
    for (int i = 1; i < (int)teb_poses.size() - 8; i++)
    {

      double dx = teb_poses[i].pose.position.x - teb_poses[i - 1].pose.position.x;
      double dy = teb_poses[i].pose.position.y - teb_poses[i - 1].pose.position.y;
      double segment_length = std::sqrt(dx * dx + dy * dy);

      three_meter += segment_length;

      if (three_meter >= 3.0)
        break;

      double yaw = tf::getYaw(teb_poses[i].pose.orientation);

      // Check if yaw angle is within specified ranges
      if (yaw >= 0 && yaw <= M_PI / 2)
      {
        teb_num |= 0x01;
      }
      else if (yaw > M_PI / 2 && yaw <= M_PI)
      {
        teb_num |= 0x02;
      }
      else if (yaw >= -M_PI && yaw < -M_PI / 2)
      {
        teb_num |= 0x04;
      }
      else if (yaw >= -M_PI / 2 && yaw < 0)
      {
        teb_num |= 0x08;
      }
    }

    // store last command (for recovery analysis etc.)
    last_cmd_ = cmd_vel;

    // Now visualize everything
    planner_->visualize();
    visualization_->publishObstacles(obstacles_);
    visualization_->publishViaPoints(via_points_);
    visualization_->publishGlobalPlan(global_plan_);

    if (((teb_num == 15 && pose_goal.pose.position.x > 0.5 /*DXS ADD*/ && !is_in_narrow_region_) || (now_stop_ == 1000 && !can_run) /*|| near_has_obs == 0*/) && (cfg_.chassis_type != "MK" && cfg_.chassis_type != "FR"))
    {
      planner_->clearPlanner();
      cmd_vel = last_cmd_;

      ROS_WARN_THROTTLE(1, "Reset Teb Planner!!! teb_num: %d, now_stop: %d", teb_num, now_stop_);
      return false;
    }

    return true;
  }

  int TebLocalPlannerROS::hasObsInLeftRight(const geometry_msgs::Point32 center_point_A,
                                            const geometry_msgs::Point32 center_point_B,
                                            double radius)
  {
    // 创建一个Marker对象
    visualization_msgs::Marker points;

    // 设置Marker的基础属性
    points.header.frame_id = "map"; // Frame id
    points.header.stamp = ros::Time::now();
    points.ns = "points_namespace"; // 命名空间
    points.action = visualization_msgs::Marker::ADD;
    points.pose.orientation.w = 1.0;

    // Marker类型为点
    points.type = visualization_msgs::Marker::POINTS;

    // 设置点的缩放大小
    points.scale.x = 0.05; // 点的宽度
    points.scale.y = 0.05; // 点的高度

    // 设置点的颜色 (RGBA)
    points.color.r = 1.0f;
    points.color.g = 0.0f;
    points.color.b = 0.0f;
    points.color.a = 1.0;

    int both = 0;
    double angle_last = -1;

    int radius_point_num = radius / 0.05; // radius:圆的半径, 分辨率:0.05, 每个方向上点的个数15
    int start_point = 3;                  // 以 base_link 为圆心，向外3个点开始
    if (radius < 0.3)
      start_point = 0;

    for (int i = start_point; i < radius_point_num; i++)
    {
      for (double angle = 0; angle <= 6.28; angle += 0.1)
      {
        geometry_msgs::Point32 point;
        point.x = (center_point_A.x + center_point_B.x) / 2 + 0.05 * i * cos(angle);
        point.y = (center_point_A.y + center_point_B.y) / 2 + 0.05 * i * sin(angle);

        geometry_msgs::Point p;
        p.x = point.x;
        p.y = point.y;
        p.z = 0;

        // 将点添加到Marker的points属性中
        points.points.push_back(p);

        unsigned int cell_x, cell_y;
        if (!(*costmap_).worldToMap(point.x, point.y, cell_x, cell_y))
        {
          break;
        }

        unsigned char cost = (*costmap_).getCost(cell_x, cell_y);
        if (cost == costmap_2d::LETHAL_OBSTACLE || cost == costmap_2d::NO_INFORMATION)
        {
          double crossProduct = (center_point_B.x - center_point_A.x) * (point.y - center_point_A.y) -
                                (center_point_B.y - center_point_A.y) * (point.x - center_point_A.x);

          both |= 0x10;

          // 左边
          if (crossProduct > 0)
          {
            both |= 1;
          }

          // 右边
          else if (crossProduct < 0)
          {
            both |= 2;
          }

          if (both == 3)
          {
            break;
          }
        }
      }
      if (both == 3)
      {
        break;
      }
    }

    points.header.stamp = ros::Time::now();
    check_marker_pub_.publish(points); // 发布点到RViz

    return both;
  }

  // 计算点到直线的距离
  double TebLocalPlannerROS::pointToLineDistance(const Eigen::Vector2d &point,
                                                 const Eigen::Vector2d &line_start, const Eigen::Vector2d &line_end)
  {
    Eigen::Vector2d line_vec = line_end - line_start;
    Eigen::Vector2d point_vec = point - line_start;
    double area = line_vec.x() * point_vec.y() - line_vec.y() * point_vec.x();
    return std::abs(area) / line_vec.norm();
  }

  int TebLocalPlannerROS::getNowStop()
  {
    return now_stop_;
  }

  bool TebLocalPlannerROS::getNavBackGoalFb()
  {
    return nav_back_to_goal_dist_small_zero_dot_n_m_;
  }

  void TebLocalPlannerROS::setNavBackGoalFlag(bool set_speed_zero_dot_two)
  {
    set_speed_zero_dot_two_ = set_speed_zero_dot_two;
  }

  bool TebLocalPlannerROS::isGoalReached()
  {
    if (goal_reached_)
    {
      ROS_INFO("GOAL Reached!");
      planner_->clearPlanner();
      get_new_goal_ = 0;
      return true;
    }
    return false;
  }

  void TebLocalPlannerROS::updateObstacleContainerWithCostmap()
  {
    // Add costmap obstacles if desired
    if (cfg_.obstacles.include_costmap_obstacles)
    {
      Eigen::Vector2d robot_orient = robot_pose_.orientationUnitVec();

      for (unsigned int i = 0; i < costmap_->getSizeInCellsX() - 1; ++i)
      {
        for (unsigned int j = 0; j < costmap_->getSizeInCellsY() - 1; ++j)
        {
          if (costmap_->getCost(i, j) == costmap_2d::LETHAL_OBSTACLE || costmap_->getCost(i, j) == costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
          {
            Eigen::Vector2d obs;
            costmap_->mapToWorld(i, j, obs.coeffRef(0), obs.coeffRef(1));

            // check if obstacle is interesting (e.g. not far behind the robot)
            Eigen::Vector2d obs_dir = obs - robot_pose_.position();
            if (obs_dir.dot(robot_orient) < 0 && obs_dir.norm() > cfg_.obstacles.costmap_obstacles_behind_robot_dist)
              continue;

            obstacles_.push_back(ObstaclePtr(new PointObstacle(obs)));
          }
        }
      }
    }
  }

  void TebLocalPlannerROS::updateObstacleContainerWithCostmapConverter()
  {
    if (!costmap_converter_)
      return;

    // Get obstacles from costmap converter
    costmap_converter::ObstacleArrayConstPtr obstacles = costmap_converter_->getObstacles();
    if (!obstacles)
      return;

    for (std::size_t i = 0; i < obstacles->obstacles.size(); ++i)
    {
      const costmap_converter::ObstacleMsg *obstacle = &obstacles->obstacles.at(i);
      const geometry_msgs::Polygon *polygon = &obstacle->polygon;

      if (polygon->points.size() == 1 && obstacle->radius > 0) // Circle
      {
        obstacles_.push_back(ObstaclePtr(new CircularObstacle(polygon->points[0].x, polygon->points[0].y, obstacle->radius)));
      }
      else if (polygon->points.size() == 1) // Point
      {
        obstacles_.push_back(ObstaclePtr(new PointObstacle(polygon->points[0].x, polygon->points[0].y)));
      }
      else if (polygon->points.size() == 2) // Line
      {
        obstacles_.push_back(ObstaclePtr(new LineObstacle(polygon->points[0].x, polygon->points[0].y,
                                                          polygon->points[1].x, polygon->points[1].y)));
      }
      else if (polygon->points.size() > 2) // Real polygon
      {
        PolygonObstacle *polyobst = new PolygonObstacle;
        for (std::size_t j = 0; j < polygon->points.size(); ++j)
        {
          polyobst->pushBackVertex(polygon->points[j].x, polygon->points[j].y);
        }
        polyobst->finalizePolygon();
        obstacles_.push_back(ObstaclePtr(polyobst));
      }

      // Set velocity, if obstacle is moving
      if (!obstacles_.empty())
        obstacles_.back()->setCentroidVelocity(obstacles->obstacles[i].velocities, obstacles->obstacles[i].orientation);
    }
  }

  void TebLocalPlannerROS::updateObstacleContainerWithCustomObstacles()
  {
    // Add custom obstacles obtained via message
    boost::mutex::scoped_lock l(custom_obst_mutex_);

    if (!custom_obstacle_msg_.obstacles.empty())
    {
      // We only use the global header to specify the obstacle coordinate system instead of individual ones
      Eigen::Affine3d obstacle_to_map_eig;
      try
      {
        tf::StampedTransform obstacle_to_map;
        tf_->waitForTransform(global_frame_, ros::Time(0),
                              custom_obstacle_msg_.header.frame_id, ros::Time(0),
                              custom_obstacle_msg_.header.frame_id, ros::Duration(0.5));
        tf_->lookupTransform(global_frame_, ros::Time(0),
                             custom_obstacle_msg_.header.frame_id, ros::Time(0),
                             custom_obstacle_msg_.header.frame_id, obstacle_to_map);
        tf::transformTFToEigen(obstacle_to_map, obstacle_to_map_eig);
      }
      catch (tf::TransformException ex)
      {
        ROS_ERROR("%s", ex.what());
        obstacle_to_map_eig.setIdentity();
      }

      for (size_t i = 0; i < custom_obstacle_msg_.obstacles.size(); ++i)
      {
        if (custom_obstacle_msg_.obstacles.at(i).polygon.points.size() == 1 && custom_obstacle_msg_.obstacles.at(i).radius > 0) // circle
        {
          Eigen::Vector3d pos(custom_obstacle_msg_.obstacles.at(i).polygon.points.front().x,
                              custom_obstacle_msg_.obstacles.at(i).polygon.points.front().y,
                              custom_obstacle_msg_.obstacles.at(i).polygon.points.front().z);
          obstacles_.push_back(ObstaclePtr(new CircularObstacle((obstacle_to_map_eig * pos).head(2), custom_obstacle_msg_.obstacles.at(i).radius)));
        }
        else if (custom_obstacle_msg_.obstacles.at(i).polygon.points.size() == 1) // point
        {
          Eigen::Vector3d pos(custom_obstacle_msg_.obstacles.at(i).polygon.points.front().x,
                              custom_obstacle_msg_.obstacles.at(i).polygon.points.front().y,
                              custom_obstacle_msg_.obstacles.at(i).polygon.points.front().z);
          obstacles_.push_back(ObstaclePtr(new PointObstacle((obstacle_to_map_eig * pos).head(2))));
        }
        else if (custom_obstacle_msg_.obstacles.at(i).polygon.points.size() == 2) // line
        {
          Eigen::Vector3d line_start(custom_obstacle_msg_.obstacles.at(i).polygon.points.front().x,
                                     custom_obstacle_msg_.obstacles.at(i).polygon.points.front().y,
                                     custom_obstacle_msg_.obstacles.at(i).polygon.points.front().z);
          Eigen::Vector3d line_end(custom_obstacle_msg_.obstacles.at(i).polygon.points.back().x,
                                   custom_obstacle_msg_.obstacles.at(i).polygon.points.back().y,
                                   custom_obstacle_msg_.obstacles.at(i).polygon.points.back().z);
          obstacles_.push_back(ObstaclePtr(new LineObstacle((obstacle_to_map_eig * line_start).head(2),
                                                            (obstacle_to_map_eig * line_end).head(2))));
        }
        else if (custom_obstacle_msg_.obstacles.at(i).polygon.points.empty())
        {
          ROS_WARN("Invalid custom obstacle received. List of polygon vertices is empty. Skipping...");
          continue;
        }
        else // polygon
        {
          PolygonObstacle *polyobst = new PolygonObstacle;
          for (size_t j = 0; j < custom_obstacle_msg_.obstacles.at(i).polygon.points.size(); ++j)
          {
            Eigen::Vector3d pos(custom_obstacle_msg_.obstacles.at(i).polygon.points[j].x,
                                custom_obstacle_msg_.obstacles.at(i).polygon.points[j].y,
                                custom_obstacle_msg_.obstacles.at(i).polygon.points[j].z);
            polyobst->pushBackVertex((obstacle_to_map_eig * pos).head(2));
          }
          polyobst->finalizePolygon();
          obstacles_.push_back(ObstaclePtr(polyobst));
        }

        // Set velocity, if obstacle is moving
        if (!obstacles_.empty())
          obstacles_.back()->setCentroidVelocity(custom_obstacle_msg_.obstacles[i].velocities, custom_obstacle_msg_.obstacles[i].orientation);
      }
    }
  }

  void TebLocalPlannerROS::updateViaPointsContainer(const std::vector<geometry_msgs::PoseStamped> &transformed_plan, double min_separation)
  {
    via_points_.clear();

    if (min_separation <= 0)
      return;

    std::size_t prev_idx = 0;
    for (std::size_t i = 1; i < transformed_plan.size(); ++i) // skip first one, since we do not need any point before the first min_separation [m]
    {
      // check separation to the previous via-point inserted
      if (distance_points2d(transformed_plan[prev_idx].pose.position, transformed_plan[i].pose.position) < min_separation)
        continue;

      // add via-point
      via_points_.push_back(Eigen::Vector2d(transformed_plan[i].pose.position.x, transformed_plan[i].pose.position.y));
      prev_idx = i;
    }
  }

  Eigen::Vector2d TebLocalPlannerROS::tfPoseToEigenVector2dTransRot(const tf::Pose &tf_vel)
  {
    Eigen::Vector2d vel;
    vel.coeffRef(0) = std::sqrt(tf_vel.getOrigin().getX() * tf_vel.getOrigin().getX() + tf_vel.getOrigin().getY() * tf_vel.getOrigin().getY());
    vel.coeffRef(1) = tf::getYaw(tf_vel.getRotation());
    return vel;
  }

  bool TebLocalPlannerROS::pruneGlobalPlan(const tf::TransformListener &tf, const tf::Stamped<tf::Pose> &global_pose, std::vector<geometry_msgs::PoseStamped> &global_plan, double dist_behind_robot)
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

  bool TebLocalPlannerROS::transformGlobalPlan(const tf::TransformListener &tf, const std::vector<geometry_msgs::PoseStamped> &global_plan,
                                               const tf::Stamped<tf::Pose> &global_pose, const costmap_2d::Costmap2D &costmap, const std::string &global_frame, double max_plan_length,
                                               std::vector<geometry_msgs::PoseStamped> &transformed_plan, int *current_goal_idx, tf::StampedTransform *tf_plan_to_global) const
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
      while (i < (int)global_plan.size() /*&& sq_dist <= sq_dist_threshold*/ && (max_plan_length <= 0 || plan_length <= max_plan_length))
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
          plan_length += distance_points2d(global_plan[i - 1].pose.position, global_plan[i].pose.position);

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
    nav_msgs::Path path;
    path.header = transformed_plan.front().header;
    for (size_t i = 0; i < transformed_plan.size(); ++i)
    {
      path.poses.push_back(transformed_plan[i]);
    }
    // 发布转换后的global_plan
    trans_global_plan_pub_.publish(path);
    // ROS_WARN("path length: %d", path.poses.size());
    return true;
  }

  double TebLocalPlannerROS::estimateLocalGoalOrientation(const std::vector<geometry_msgs::PoseStamped> &global_plan, const tf::Stamped<tf::Pose> &local_goal,
                                                          int current_goal_idx, const tf::StampedTransform &tf_plan_to_global, int moving_average_length) const
  {
    int n = (int)global_plan.size();

    // check if we are near the global goal already
    if (current_goal_idx > n - moving_average_length - 2)
    {
      if (current_goal_idx >= n - 1) // we've exactly reached the goal
      {
        return tf::getYaw(local_goal.getRotation());
      }
      else
      {
        tf::Quaternion global_orientation;
        tf::quaternionMsgToTF(global_plan.back().pose.orientation, global_orientation);
        return tf::getYaw(tf_plan_to_global.getRotation() * global_orientation);
      }
    }

    // reduce number of poses taken into account if the desired number of poses is not available
    moving_average_length = std::min(moving_average_length, n - current_goal_idx - 1); // maybe redundant, since we have checked the vicinity of the goal before

    std::vector<double> candidates;
    tf::Stamped<tf::Pose> tf_pose_k = local_goal;
    tf::Stamped<tf::Pose> tf_pose_kp1;

    int range_end = current_goal_idx + moving_average_length;
    for (int i = current_goal_idx; i < range_end; ++i)
    {
      // Transform pose of the global plan to the planning frame
      const geometry_msgs::PoseStamped &pose = global_plan.at(i + 1);
      tf::poseStampedMsgToTF(pose, tf_pose_kp1);
      tf_pose_kp1.setData(tf_plan_to_global * tf_pose_kp1);

      // calculate yaw angle
      candidates.push_back(std::atan2(tf_pose_kp1.getOrigin().getY() - tf_pose_k.getOrigin().getY(),
                                      tf_pose_kp1.getOrigin().getX() - tf_pose_k.getOrigin().getX()));

      if (i < range_end - 1)
        tf_pose_k = tf_pose_kp1;
    }
    return average_angles(candidates);
  }

  void TebLocalPlannerROS::saturateVelocity(double &vx, double &vy, double &omega, double max_vel_x, double max_vel_y, double max_vel_theta, double max_vel_x_backwards) const
  {
    // Limit translational velocity for forward driving
    if (vx > max_vel_x)
      vx = max_vel_x;

    // limit strafing velocity
    if (vy > max_vel_y)
      vy = max_vel_y;
    else if (vy < -max_vel_y)
      vy = -max_vel_y;

    // Limit angular velocity
    if (omega > max_vel_theta)
      omega = max_vel_theta;
    else if (omega < -max_vel_theta)
      omega = -max_vel_theta;

    // Limit backwards velocity
    if (max_vel_x_backwards <= 0)
    {
      ROS_WARN_ONCE("TebLocalPlannerROS(): Do not choose max_vel_x_backwards to be <=0. Disable backwards driving by increasing the optimization weight for penalyzing backwards driving.");
    }
    else if (vx < -max_vel_x_backwards)
      vx = -max_vel_x_backwards;
  }

  double TebLocalPlannerROS::convertTransRotVelToSteeringAngle(double v, double omega, double wheelbase, double min_turning_radius) const
  {
    if (omega == 0 || v == 0)
      return 0;

    double radius = v / omega;

    if (fabs(radius) < min_turning_radius)
      radius = double(g2o::sign(radius)) * min_turning_radius;

    return std::atan(wheelbase / radius);
  }

  void TebLocalPlannerROS::validateFootprints(double opt_inscribed_radius, double costmap_inscribed_radius, double min_obst_dist)
  {
    ROS_WARN_COND(opt_inscribed_radius + min_obst_dist < costmap_inscribed_radius,
                  "The inscribed radius of the footprint specified for TEB optimization (%f) + min_obstacle_dist (%f) are smaller "
                  "than the inscribed radius of the robot's footprint in the costmap parameters (%f, including 'footprint_padding'). "
                  "Infeasible optimziation results might occur frequently!",
                  opt_inscribed_radius, min_obst_dist, costmap_inscribed_radius);
  }

  void TebLocalPlannerROS::configureBackupModes(std::vector<geometry_msgs::PoseStamped> &transformed_plan, int &goal_idx)
  {
    ros::Time current_time = ros::Time::now();

    // reduced horizon backup mode
    if (cfg_.recovery.shrink_horizon_backup &&
        goal_idx < (int)transformed_plan.size() - 1 &&                                                                                 // we do not reduce if the goal is already selected (because the orientation might change -> can introduce oscillations)
        (no_infeasible_plans_ > 0 || (current_time - time_last_infeasible_plan_).toSec() < cfg_.recovery.shrink_horizon_min_duration)) // keep short horizon for at least a few seconds
    {
      ROS_INFO_COND(no_infeasible_plans_ == 1, "Activating reduced horizon backup mode for at least %.2f sec (infeasible trajectory detected).", cfg_.recovery.shrink_horizon_min_duration);

      // Shorten horizon if requested
      // reduce to 50 percent:
      int horizon_reduction = goal_idx / 2;

      if (no_infeasible_plans_ > 9)
      {
        ROS_INFO_COND(no_infeasible_plans_ == 10, "Infeasible trajectory detected 10 times in a row: further reducing horizon...");
        horizon_reduction /= 2;
      }

      // we have a small overhead here, since we already transformed 50% more of the trajectory.
      // But that's ok for now, since we do not need to make transformGlobalPlan more complex
      // and a reduced horizon should occur just rarely.
      int new_goal_idx_transformed_plan = int(transformed_plan.size()) - horizon_reduction - 1;
      goal_idx -= horizon_reduction;
      if (new_goal_idx_transformed_plan > 0 && goal_idx >= 0)
        transformed_plan.erase(transformed_plan.begin() + new_goal_idx_transformed_plan, transformed_plan.end());
      else
        goal_idx += horizon_reduction; // this should not happen, but safety first ;-)
    }

    // detect and resolve oscillations
    if (cfg_.recovery.oscillation_recovery)
    {
      double max_vel_theta;
      double max_vel_current = last_cmd_.linear.x >= 0 ? cfg_.robot.max_vel_x : cfg_.robot.max_vel_x_backwards;
      if (cfg_.robot.min_turning_radius != 0 && max_vel_current > 0)
        max_vel_theta = std::max(max_vel_current / std::abs(cfg_.robot.min_turning_radius), cfg_.robot.max_vel_theta);
      else
        max_vel_theta = cfg_.robot.max_vel_theta;

      failure_detector_.update(last_cmd_, cfg_.robot.max_vel_x, cfg_.robot.max_vel_x_backwards, max_vel_theta,
                               cfg_.recovery.oscillation_v_eps, cfg_.recovery.oscillation_omega_eps);

      bool oscillating = failure_detector_.isOscillating();
      bool recently_oscillated = (ros::Time::now() - time_last_oscillation_).toSec() < cfg_.recovery.oscillation_recovery_min_duration; // check if we have already detected an oscillation recently

      if (oscillating)
      {
        if (!recently_oscillated)
        {
          // save current turning direction
          if (robot_vel_.angular.z > 0)
            last_preferred_rotdir_ = RotType::left;
          else
            last_preferred_rotdir_ = RotType::right;
          ROS_WARN("TebLocalPlannerROS: possible oscillation (of the robot or its local plan) detected. Activating recovery strategy (prefer current turning direction during optimization).");
        }
        time_last_oscillation_ = ros::Time::now();
        planner_->setPreferredTurningDir(last_preferred_rotdir_);
      }
      else if (!recently_oscillated && last_preferred_rotdir_ != RotType::none) // clear recovery behavior
      {
        last_preferred_rotdir_ = RotType::none;
        planner_->setPreferredTurningDir(last_preferred_rotdir_);
        ROS_INFO("TebLocalPlannerROS: oscillation recovery disabled/expired.");
      }
    }
  }

  void TebLocalPlannerROS::customObstacleCB(const costmap_converter::ObstacleArrayMsg::ConstPtr &obst_msg)
  {
    boost::mutex::scoped_lock l(custom_obst_mutex_);
    custom_obstacle_msg_ = *obst_msg;
  }

  void TebLocalPlannerROS::customViaPointsCB(const nav_msgs::Path::ConstPtr &via_points_msg)
  {
    ROS_INFO_ONCE("Via-points received. This message is printed once.");
    if (cfg_.trajectory.global_plan_viapoint_sep > 0)
    {
      ROS_WARN("Via-points are already obtained from the global plan (global_plan_viapoint_sep>0)."
               "Ignoring custom via-points.");
      custom_via_points_active_ = false;
      return;
    }

    boost::mutex::scoped_lock l(via_point_mutex_);
    via_points_.clear();
    for (const geometry_msgs::PoseStamped &pose : via_points_msg->poses)
    {
      via_points_.emplace_back(pose.pose.position.x, pose.pose.position.y);
    }
    custom_via_points_active_ = !via_points_.empty();
  }

  RobotFootprintModelPtr TebLocalPlannerROS::getRobotFootprintFromParamServer(const ros::NodeHandle &nh)
  {
    std::string model_name;
    if (!nh.getParam("footprint_model/type", model_name))
    {
      ROS_INFO("No robot footprint model specified for trajectory optimization. Using point-shaped model.");
      return boost::make_shared<PointRobotFootprint>();
    }

    // point
    if (model_name.compare("point") == 0)
    {
      ROS_INFO("Footprint model 'point' loaded for trajectory optimization.");
      return boost::make_shared<PointRobotFootprint>();
    }

    // circular
    if (model_name.compare("circular") == 0)
    {
      // get radius
      double radius;
      if (!nh.getParam("footprint_model/radius", radius))
      {
        ROS_ERROR_STREAM("Footprint model 'circular' cannot be loaded for trajectory optimization, since param '" << nh.getNamespace()
                                                                                                                  << "/footprint_model/radius' does not exist. Using point-model instead.");
        return boost::make_shared<PointRobotFootprint>();
      }
      ROS_INFO_STREAM("Footprint model 'circular' (radius: " << radius << "m) loaded for trajectory optimization.");
      return boost::make_shared<CircularRobotFootprint>(radius);
    }

    // line
    if (model_name.compare("line") == 0)
    {
      // check parameters
      if (!nh.hasParam("footprint_model/line_start") || !nh.hasParam("footprint_model/line_end"))
      {
        ROS_ERROR_STREAM("Footprint model 'line' cannot be loaded for trajectory optimization, since param '" << nh.getNamespace()
                                                                                                              << "/footprint_model/line_start' and/or '.../line_end' do not exist. Using point-model instead.");
        return boost::make_shared<PointRobotFootprint>();
      }
      // get line coordinates
      std::vector<double> line_start, line_end;
      nh.getParam("footprint_model/line_start", line_start);
      nh.getParam("footprint_model/line_end", line_end);
      if (line_start.size() != 2 || line_end.size() != 2)
      {
        ROS_ERROR_STREAM("Footprint model 'line' cannot be loaded for trajectory optimization, since param '" << nh.getNamespace()
                                                                                                              << "/footprint_model/line_start' and/or '.../line_end' do not contain x and y coordinates (2D). Using point-model instead.");
        return boost::make_shared<PointRobotFootprint>();
      }

      ROS_INFO_STREAM("Footprint model 'line' (line_start: [" << line_start[0] << "," << line_start[1] << "]m, line_end: ["
                                                              << line_end[0] << "," << line_end[1] << "]m) loaded for trajectory optimization.");
      return boost::make_shared<LineRobotFootprint>(Eigen::Map<const Eigen::Vector2d>(line_start.data()), Eigen::Map<const Eigen::Vector2d>(line_end.data()));
    }

    // two circles
    if (model_name.compare("two_circles") == 0)
    {
      // check parameters
      if (!nh.hasParam("footprint_model/front_offset") || !nh.hasParam("footprint_model/front_radius") || !nh.hasParam("footprint_model/rear_offset") || !nh.hasParam("footprint_model/rear_radius"))
      {
        ROS_ERROR_STREAM("Footprint model 'two_circles' cannot be loaded for trajectory optimization, since params '" << nh.getNamespace()
                                                                                                                      << "/footprint_model/front_offset', '.../front_radius', '.../rear_offset' and '.../rear_radius' do not exist. Using point-model instead.");
        return boost::make_shared<PointRobotFootprint>();
      }
      double front_offset, front_radius, rear_offset, rear_radius;
      nh.getParam("footprint_model/front_offset", front_offset);
      nh.getParam("footprint_model/front_radius", front_radius);
      nh.getParam("footprint_model/rear_offset", rear_offset);
      nh.getParam("footprint_model/rear_radius", rear_radius);
      ROS_INFO_STREAM("Footprint model 'two_circles' (front_offset: " << front_offset << "m, front_radius: " << front_radius
                                                                      << "m, rear_offset: " << rear_offset << "m, rear_radius: " << rear_radius << "m) loaded for trajectory optimization.");
      return boost::make_shared<TwoCirclesRobotFootprint>(front_offset, front_radius, rear_offset, rear_radius);
    }

    // polygon
    if (model_name.compare("polygon") == 0)
    {

      // check parameters
      XmlRpc::XmlRpcValue footprint_xmlrpc;
      if (!nh.getParam("footprint_model/vertices", footprint_xmlrpc))
      {
        ROS_ERROR_STREAM("Footprint model 'polygon' cannot be loaded for trajectory optimization, since param '" << nh.getNamespace()
                                                                                                                 << "/footprint_model/vertices' does not exist. Using point-model instead.");
        return boost::make_shared<PointRobotFootprint>();
      }
      // get vertices
      if (footprint_xmlrpc.getType() == XmlRpc::XmlRpcValue::TypeArray)
      {
        try
        {
          Point2dContainer polygon = makeFootprintFromXMLRPC(footprint_xmlrpc, "/footprint_model/vertices");
          ROS_INFO_STREAM("Footprint model 'polygon' loaded for trajectory optimization.");
          return boost::make_shared<PolygonRobotFootprint>(polygon);
        }
        catch (const std::exception &ex)
        {
          ROS_ERROR_STREAM("Footprint model 'polygon' cannot be loaded for trajectory optimization: " << ex.what() << ". Using point-model instead.");
          return boost::make_shared<PointRobotFootprint>();
        }
      }
      else
      {
        ROS_ERROR_STREAM("Footprint model 'polygon' cannot be loaded for trajectory optimization, since param '" << nh.getNamespace()
                                                                                                                 << "/footprint_model/vertices' does not define an array of coordinates. Using point-model instead.");
        return boost::make_shared<PointRobotFootprint>();
      }
    }

    // otherwise
    ROS_WARN_STREAM("Unknown robot footprint model specified with parameter '" << nh.getNamespace() << "/footprint_model/type'. Using point model instead.");
    return boost::make_shared<PointRobotFootprint>();
  }

  Point2dContainer TebLocalPlannerROS::makeFootprintFromXMLRPC(XmlRpc::XmlRpcValue &footprint_xmlrpc, const std::string &full_param_name)
  {
    // Make sure we have an array of at least 3 elements.
    if (footprint_xmlrpc.getType() != XmlRpc::XmlRpcValue::TypeArray ||
        footprint_xmlrpc.size() < 3)
    {
      ROS_FATAL("The footprint must be specified as list of lists on the parameter server, %s was specified as %s",
                full_param_name.c_str(), std::string(footprint_xmlrpc).c_str());
      throw std::runtime_error("The footprint must be specified as list of lists on the parameter server with at least "
                               "3 points eg: [[x1, y1], [x2, y2], ..., [xn, yn]]");
    }

    Point2dContainer footprint;
    Eigen::Vector2d pt;

    for (int i = 0; i < footprint_xmlrpc.size(); ++i)
    {
      // Make sure each element of the list is an array of size 2. (x and y coordinates)
      XmlRpc::XmlRpcValue point = footprint_xmlrpc[i];
      if (point.getType() != XmlRpc::XmlRpcValue::TypeArray ||
          point.size() != 2)
      {
        ROS_FATAL("The footprint (parameter %s) must be specified as list of lists on the parameter server eg: "
                  "[[x1, y1], [x2, y2], ..., [xn, yn]], but this spec is not of that form.",
                  full_param_name.c_str());
        throw std::runtime_error("The footprint must be specified as list of lists on the parameter server eg: "
                                 "[[x1, y1], [x2, y2], ..., [xn, yn]], but this spec is not of that form");
      }

      pt.x() = getNumberFromXMLRPC(point[0], full_param_name);
      pt.y() = getNumberFromXMLRPC(point[1], full_param_name);

      footprint.push_back(pt);
    }
    return footprint;
  }

  double TebLocalPlannerROS::getNumberFromXMLRPC(XmlRpc::XmlRpcValue &value, const std::string &full_param_name)
  {
    // Make sure that the value we're looking at is either a double or an int.
    if (value.getType() != XmlRpc::XmlRpcValue::TypeInt &&
        value.getType() != XmlRpc::XmlRpcValue::TypeDouble)
    {
      std::string &value_string = value;
      ROS_FATAL("Values in the footprint specification (param %s) must be numbers. Found value %s.",
                full_param_name.c_str(), value_string.c_str());
      throw std::runtime_error("Values in the footprint specification must be numbers");
    }
    return value.getType() == XmlRpc::XmlRpcValue::TypeInt ? (int)(value) : (double)(value);
  }

} // end namespace teb_local_planner
