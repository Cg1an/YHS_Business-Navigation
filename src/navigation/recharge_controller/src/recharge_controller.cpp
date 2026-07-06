#include "recharge_controller/recharge_controller.h"

namespace recharge_controller_ns
{
  RechargeController::RechargeController()
      : robot_pose_({0, 0, 0}),
        recharge_pose_({0, 0, 0}),
        is_charge_done_(false),
        is_charge_failed_(false),
        cancel_(false),
        yaw_delta_(0.07),
        angular_fb_(0.0),
        dist_delta_(0.005),
        time_obs_taltol_(0),
        time_chage_done_taltol_(0),
        use_2D_scan_(false),
        y_judge_dist_(0.0),
        to_recharge_pose_dist_(0.0)
  {

    ros::NodeHandle private_nh("~");

    // 底盘类型
    private_nh.param("/common/chassis_type", chassis_type_, std::string("FW"));

    // 距离充电点距离
    private_nh.param("/recharge_controller/recharge_dist", recharge_dist_, 0.45);

    // 距离充电点距离
    private_nh.param("/recharge_controller/dis_recharge_dist", dis_recharge_dist_, 0.4);

    // 障碍物超时时间
    private_nh.param("/recharge_controller/recharge_time_out", recharge_time_out_, 5.0);

    // 控制频率
    private_nh.param("/recharge_controller/control_frequency", control_frequency_, 33);

    // 线速度
    private_nh.param("/recharge_controller/linear_vel", linear_vel_, 0.1);

    // 角速度
    private_nh.param("/recharge_controller/angular_vel", angular_vel_, 0.1);

    // 横移角度
    private_nh.param("/recharge_controller/slipangle", slipangle_, 10.0);

    // 机器人当前角度与充电点角度差
    private_nh.param("/recharge_controller/yaw_delta_little", yaw_delta_little_, 0.07);
    private_nh.param("/recharge_controller/yaw_delta", yaw_delta_, 0.07);
    private_nh.param("/recharge_controller/yaw_delta_big", yaw_delta_big_, 0.07);
    private_nh.param("/recharge_controller/yaw_delta_biggest", yaw_delta_biggest_, 0.07);

    // 机器人与充电点距离误差
    private_nh.param("/recharge_controller/dist_delta_little", dist_delta_little_, 0.005);
    private_nh.param("/recharge_controller/dist_delta", dist_delta_, 0.005);
    private_nh.param("/recharge_controller/dist_delta_big", dist_delta_big_, 0.005);
    private_nh.param("/recharge_controller/dist_delta_biggest", dist_delta_biggest_, 0.005);

    yaw_delta_temp_ = yaw_delta_;
    dist_delta_temp_ = dist_delta_;

    // 机器人与充电点的距离,大于此值才会检测障碍物
    private_nh.param("/recharge_controller/check_obs_dist_in_back", check_obs_dist_in_back_, 0.33);

    // 机器人位置到充电路径的最短距离，做偏离异常检测
    private_nh.param("/recharge_controller/shortest_dist_y", shortest_dist_y_, 0.15);

    // 充电点在机器人前面的距离，做偏离异常检测
    private_nh.param("/recharge_controller/shortest_dist_x", shortest_dist_x_, 0.08);

    // 充电点在机器人前面的距离，做偏离异常检测
    private_nh.param("/recharge_controller/yaw_diff_err", yaw_diff_err_, 0.15);

    // 距离充电桩20cm内超时时间
    private_nh.param("/recharge_controller/over_time", over_time_, 5.0);

    // 是否使用2D激光数据
    private_nh.param("/recharge_controller/use_2D_scan", use_2D_scan_, false);

    // y轴判断距离
    private_nh.param("/recharge_controller/y_judge_dist", y_judge_dist_, 0.03);

    // base_link到充电桩的距离
    private_nh.param("/recharge_controller/base_link_to_charge_dist", base_link_to_charge_dist_, 0.8);

    // 创建控制指令发布器
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::TwistStamped>("cmd_vel", 1);

    // 老协议
    //  ctrl_cmd_pub_ = nh_.advertise<yhs_msgs::FwCtrlCmd>("fw_ctrl_cmd", 1);

    // 新协议
    steering_ctrl_cmd_pub_ = nh_.advertise<yhs_msgs::FwSteeringCtrlCmd>("fw_steering_ctrl_cmd", 1);

    // 导航类型发布
    nav_type_pub_ = nh_.advertise<std_msgs::UInt8>("nav_type", 1);

    // 充电点导航发布
    recharge_type_pub_ = nh_.advertise<std_msgs::UInt8>("recharge_nav_type", 1);

    // Fr io_cmd 发布
    fr_io_cmd_pub_ = nh_.advertise<yhs_msgs::FrIoCmd>("fr_io_cmd", 1);

    // 订阅机器人位置信息
    odom_sub_ = nh_.subscribe("odom", 1, &RechargeController::odomCallback, this);

    // 订阅底盘数据
    private_nh.param("/common/chassis_type", chassis_type_, std::string("FW"));
    if (chassis_type_ == "DGT")
    {
      dgt_chassis_info_sub_ = nh_.subscribe<yhs_msgs::DgtChassisInfoFb>("chassis_info_fb", 10, &RechargeController::DgtChassisCB, this);
    }
    else if (chassis_type_ == "FW")
    {
      fw_chassis_info_sub_ = nh_.subscribe<yhs_msgs::FwChassisInfoFb>("chassis_info_fb", 10, &RechargeController::FwChassisCB, this);
    }
    else if (chassis_type_ == "MK")
    {
      mk_chassis_info_sub_ = nh_.subscribe<yhs_msgs::MkChassisInfoFb>("chassis_info_fb", 10, &RechargeController::MkChassisCB, this);
    }
    else if (chassis_type_ == "FR")
    {
      fr_chassis_info_sub_ = nh_.subscribe<yhs_msgs::FrChassisInfoFb>("chassis_info_fb", 10, &RechargeController::FrChassisCB, this);
    }

    // 订阅取消命令
    cancel_sub_ = nh_.subscribe("recharge_cancel", 1, &RechargeController::rechargeCancelCallback, this);

    // 订阅底盘轮子角度反馈
    angular_fb_sub_ = nh_.subscribe("angular", 1, &RechargeController::angularCallback, this);

    // 2D激光订阅
    scan_sub_ = nh_.subscribe("scan_recharge", 1, &RechargeController::scanCallback, this);

    // 创建服务客户端对象
    client_ = nh_.serviceClient<yhs_msgs::PathIsValid>("/move_base/check_path");

    // 创建回充服务端
    recharge_service_ = nh_.advertiseService("recharge", &RechargeController::rechargeCallback, this);

    // 创建脱离充电桩服务端
    dis_recharge_service_ = nh_.advertiseService("dis_recharge", &RechargeController::disRechargeCallback, this);

    filtered_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("filtered_cloud", 10);
    outlier_removed_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("outlier_removed_cloud", 10);
  }

  RechargeController::~RechargeController()
  {
  }

  bool RechargeController::goToTempPoint(const geometry_msgs::PoseStamped temp_point)
  {

    MoveBaseClient ac("move_base", true);

    while (!ac.waitForServer(ros::Duration(5.0)))
    {
      ROS_INFO("Waiting for the move_base action server to come up");
    }

    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = temp_point.pose.position.x;
    goal.target_pose.pose.position.y = temp_point.pose.position.y;
    goal.target_pose.pose.position.z = 0.0;
    goal.target_pose.pose.orientation = temp_point.pose.orientation;

    ROS_INFO("Start Recharge...");
    ac.sendGoal(goal);
    ac.waitForResult();

    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
      return true;
    }

    return false;
  }

  // 取消充电回调函数
  void RechargeController::rechargeCancelCallback(const std_msgs::Bool::ConstPtr &cancel_msg)
  {
    cancel_ = cancel_msg->data;
  }

  // 角度订阅
  void RechargeController::angularCallback(const std_msgs::Float32::ConstPtr &angular_msg)
  {
    angular_fb_ = angular_msg->data;
  }

  // 2D激光数据处理
  void RechargeController::scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // 将LaserScan数据转换为PointCloud2
    sensor_msgs::PointCloud2 cloud;
    projector_.projectLaser(*scan, cloud);

    // 将PointCloud2数据转换为PCL点云格式
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(cloud, *pcl_cloud);

    // 过滤点云数据，保留在-45度到45度、距离1.5m内的点
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (const auto &point : pcl_cloud->points)
    {
      double angle = atan2(point.y, point.x) * 180.0 / M_PI;
      double distance = sqrt(point.x * point.x + point.y * point.y);
      if (angle >= -60.0 && angle <= 60.0 && distance <= to_recharge_pose_dist_ + 0.4)
      {
        filtered_cloud->points.push_back(point);
      }
    }

    if (filtered_cloud->points.empty())
      return;

    // 使用PCL的Statistical Outlier Removal滤波器去除离群点
    pcl::PointCloud<pcl::PointXYZ>::Ptr outlier_removed_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(filtered_cloud);
    sor.setMeanK(4);
    sor.setStddevMulThresh(0.5);
    sor.filter(*outlier_removed_cloud);

    // 发布去除离群点后的点云
    sensor_msgs::PointCloud2 outlier_removed_output;
    pcl::toROSMsg(*outlier_removed_cloud, outlier_removed_output);
    outlier_removed_output.header = cloud.header;
    outlier_removed_cloud_pub_.publish(outlier_removed_output);

    // 聚类点云，将大于15个点的集群分离出来
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> clusters = clusterPointCloud(outlier_removed_cloud, 6);
    // 发布符合条件的点云集群
    // for (const auto &cluster : clusters)
    // {
    //   sensor_msgs::PointCloud2 output;
    //   pcl::toROSMsg(*cluster, output);
    //   output.header = cloud.header;
    //   filtered_cloud_pub_.publish(output);
    // }
    static ros::Time keep_time_2D_scan = ros::Time::now();
    // 对每个集群计算并打印质心（中间点坐标）
    for (size_t i = 0; i < clusters.size(); i += 1)
    {
      pcl::PointCloud<pcl::PointXYZ>::Ptr cluster = clusters[i];
      if (cluster->points.size() >= 6 && cluster->points.size() < 70) // 确保集群点数大于6
      {
        centroid_now_ = computeCentroid(cluster);
        centroid_.z = 1.0;
        // printf("Cluster %lu centroid: x = %.3f, y = %.3f, slope = %.3f \r\n",i, centroid_now_.x, centroid_now_.y, centroid_now_.z);

        if (arrive_temp_point_)
        {
          centroid_.x += centroid_now_.x;
          centroid_.y += centroid_now_.y;
          centroid_.z += 1.0;
        }
        // centroid_ = computeCentroid(cluster);
        // centroid_.z = fitLineAndGetSlopeInDegrees(cluster);
        // ROS_INFO("Cluster %lu centroid: x = %.3f, y = %.3f, slope = %.3f", i, centroid_.x, centroid_.y, centroid_.z);

        sensor_msgs::PointCloud2 output;
        pcl::toROSMsg(*cluster, output);
        output.header = cloud.header;
        filtered_cloud_pub_.publish(output);

        keep_time_2D_scan = ros::Time::now();
      }
      else
      {
        if ((ros::Time::now() - keep_time_2D_scan).toSec() > 2.0)
        {
          centroid_.z = 88;
        }
        std::cout << "cluster->points.size(): " << cluster->points.size() << std::endl;
      }
    }
  }

  // 计算点云集群的质心
  pcl::PointXYZ RechargeController::computeCentroid(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud)
  {
    pcl::PointXYZ centroid;
    if (cloud->points.empty())
    {
      centroid.x = centroid.y = centroid.z = 0.0;
      return centroid;
    }

    for (const auto &point : cloud->points)
    {
      centroid.x += point.x;
      centroid.y += point.y;
      centroid.z += point.z;
    }
    centroid.x /= cloud->points.size();
    centroid.y /= cloud->points.size();
    centroid.z /= cloud->points.size();

    return centroid;
  }

  // 计算斜率
  double RechargeController::fitLineAndGetSlopeInDegrees(pcl::PointCloud<pcl::PointXYZ>::Ptr cluster)
  {
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_LINE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.02);
    seg.setInputCloud(cluster);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.size() > 0)
    {
      double a = coefficients->values[0];
      double b = coefficients->values[1];
      double c = coefficients->values[2];

      double slope_rad = -a / b;
      return atan(slope_rad) * (180 / M_PI);
    }
    else
    {
      std::cout << "未找到合适的直线拟合" << std::endl;
      return 0;
    }
  }

  // 聚类点云，并返回点数大于min_cluster_size的集群
  std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> RechargeController::clusterPointCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud, int min_cluster_size)
  {
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> clusters;
    if (cloud->points.empty())
      return clusters;

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(0.1); // 设置距离阈值，用于区分点云集群
    ec.setMinClusterSize(min_cluster_size);
    ec.setMaxClusterSize(50);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);
    ec.extract(cluster_indices);

    for (const auto &indices : cluster_indices)
    {
      pcl::PointCloud<pcl::PointXYZ>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZ>);
      for (int index : indices.indices)
        cluster->points.push_back(cloud->points[index]);
      cluster->width = cluster->points.size();
      cluster->height = 1;
      cluster->is_dense = true;
      clusters.push_back(cluster);
    }
    return clusters;
  }

  bool RechargeController::getRobotPose()
  {
    // 获取机器人当前坐标
    tf::StampedTransform transform;
    try
    {
      tf_listener_.waitForTransform("map", "base_link", ros::Time(0), ros::Duration(10));
      tf_listener_.lookupTransform("map", "base_link", ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
      ROS_ERROR("%s", ex.what());
      return false;
    }

    robot_pose_.x = transform.getOrigin().x();
    robot_pose_.y = transform.getOrigin().y();
    robot_pose_.yaw = tf::getYaw(transform.getRotation());

    return true;
  }

  bool RechargeController::transformPose(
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
      tf_listener_.transformPose(frame, in_pose, out_pose);
      out_pose.header.frame_id = frame;
      return true;
    }
    catch (tf::TransformException ex)
    {
      ROS_ERROR("%s", ex.what());
      return false;
    }
  }

  // 增加状态锁检查，防止快速连续调用导致逻辑冲突
  // 脱离充电桩服务回调函数
  bool RechargeController::disRechargeCallback(yhs_msgs::DisRecharge::Request &req, yhs_msgs::DisRecharge::Response &res)
  {
    {
      // 使用互斥锁保护状态变量的访问
      std::lock_guard<std::mutex> lock(mutex_);
      // 如果当前已经在执行脱桩流程，则忽略本次请求
      if (is_disrecharging_ && !is_charge_done_)
      {
        ROS_WARN("Disrecharge already in progress, ignore this request.");
        res.result = 0;  // 设置响应结果为失败/忽略
        return true;     // 返回 true 以完成服务调用
      }
      // 标记当前开始执行脱桩任务
      is_disrecharging_ = true;
    }

    // 获取机器人当前坐标map 坐标系下的位姿
    if (!getRobotPose())
    {
      ROS_ERROR("[DisRecharge] Failed to get robot pose, aborting disrecharge.");
      res.result = 0;   // 获取失败则设置结果为 0
      {
        // 异常退出前必须重置脱桩状态锁
        std::lock_guard<std::mutex> lock(mutex_);
        is_disrecharging_ = false;
      }
      return true;
    }

    // 检查脱离充电桩过程在是否有障碍物
    yhs_msgs::PathIsValid front_path;
    double dist_step = 0.05;     // 步进距离设为 5cm
    // 如果是 FR 型底盘，步进方向取反
    if (chassis_type_ == "FR")
      dist_step = -0.05;
    // 循环生成路径点，检查前方（或后方）一定范围内的安全性
    for (int i = 4; i < 13; i++)
    {

      geometry_msgs::PoseStamped transformed_point_in, transformed_point_out;
      transformed_point_in.header.stamp = ros::Time();
      transformed_point_in.header.frame_id = "base_link";

      // 计算相对于机器人的预测点坐标（x轴方向）
      transformed_point_in.pose.position.x = dist_step * i;
      transformed_point_in.pose.orientation.w = 1;    // 默认朝向

      // 如果转换失败
      if (!transformPose("map", transformed_point_in, transformed_point_out))
      {
        res.result = 0;
        {
          // 转换失败时确保释放状态锁
          std::lock_guard<std::mutex> lock(mutex_);
          is_disrecharging_ = false;
        }
        return true;
      }

      // 将转换后的路径点添加到路径检查请求中
      front_path.request.checked_path.poses.push_back(transformed_point_out);
    }

    // 记录开始障碍物检测的时间，并设置控制循环频率
    front_has_obs_taltol_time_ = ros::Time::now();
    ros::Rate loop_rate(control_frequency_);

    // 初始化位移增量、时间增量和起始时间
    double dist_delta = 0.0, time_delta = 0.0;
    ros::Time time_start = ros::Time::now();
    ros::Time start_routine_time = ros::Time::now(); // 增加硬超时计时器

    uint8_t result = 1;    // 默认为执行成功
    // 循环执行，直到移动距离达到预设的 dis_recharge_dist_
    while (dist_delta < dis_recharge_dist_ && ros::ok())
    {
      // 增加硬超时保护（如15秒），防止位移计算失效导致死循环占用服务线程
      if ((ros::Time::now() - start_routine_time).toSec() > 15.0)
      {
        ROS_ERROR("Disrecharge routine execution timeout!");
        result = 0;    // 标记失败
        break;         // 跳出循环
      }

      // 获取机器人当前坐标
      if (!getRobotPose())
      {
        ROS_WARN("[DisRecharge] getRobotPose failed in loop");
        result = 0;
        break;
      }

      double linear = 0.1;   // 设置基础线速度为 0.1m/s

      // 如果有有效的里程计消息，计算时间间隔内产生的实际位移
      if (odom_msg_ != nullptr)
      {
        double dt = (ros::Time::now() - time_start).toSec();
        time_start = ros::Time::now();

        // 累加位移：速度绝对值 * 时间间隔
        if (odom_msg_->twist.twist.linear.x != 0)
        {
          dist_delta += std::abs(odom_msg_->twist.twist.linear.x) * dt;
        }
      }
      else
      {
        ROS_WARN("[DisRecharge] odom_msg_ is nullptr");
      }

      // 发布脱桩io命令
      if (chassis_type_ == "FR")
      {
        yhs_msgs::FrIoCmd io_msg;
        io_msg.io_cmd_enable = true;       // 使能 IO
        io_msg.io_cmd_dis_charge = true;   // 触发脱桩动作
        fr_io_cmd_pub_.publish(io_msg);

        linear = -linear;
      }
      // 发布速度指令使机器人移动
      publishCmdVel(linear, 0.0);
      // 按照设定频率休眠
      loop_rate.sleep();
    }

    // 脱桩动作结束或中断，立即发布 0 速度停止机器人
    publishCmdVel(0.0, 0.0);

    // 如果执行结果为失败，输出警告信息
    if (result == 0)
    {
      ROS_WARN("disChage front has obs, disChage failed!!!");
    }

    // 整个脱桩逻辑执行完毕，释放状态锁，允许下一次调用
    {
      std::lock_guard<std::mutex> lock(mutex_);
      is_disrecharging_ = false;
    }

    res.result = result;    // 赋值响应结果
    return true;            // 服务处理成功
  }

  bool RechargeController::rechargeCallback(yhs_msgs::Recharge::Request &req, yhs_msgs::Recharge::Response &res)
  {
    if (is_charge_done_)
    {
      res.result = 1;
      return true;
    }

    // 更新回充点坐标
    recharge_pose_.x = req.recharge_goal.pose.position.x;
    recharge_pose_.y = req.recharge_goal.pose.position.y;
    tf::Quaternion q(
        req.recharge_goal.pose.orientation.x,
        req.recharge_goal.pose.orientation.y,
        req.recharge_goal.pose.orientation.z,
        req.recharge_goal.pose.orientation.w);
    tf::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    recharge_pose_.yaw = yaw;

    ROS_INFO("recharge point x, y, yaw: (%f %f %f)", req.recharge_goal.pose.position.x, req.recharge_goal.pose.position.y, yaw);

    // 发布map到charger的静态TF
    static tf2_ros::StaticTransformBroadcaster static_broadcaster;
    geometry_msgs::TransformStamped static_transform;

    static_transform.header.stamp = ros::Time::now();
    static_transform.header.frame_id = "map";
    static_transform.child_frame_id = "charger";

    static_transform.transform.translation.x = req.recharge_goal.pose.position.x;
    static_transform.transform.translation.y = req.recharge_goal.pose.position.y;
    static_transform.transform.translation.z = 0.0;

    // 使用四元数表示方向
    tf2::Quaternion quaternion;
    quaternion.setRPY(0, 0, yaw);
    static_transform.transform.rotation.x = quaternion.x();
    static_transform.transform.rotation.y = quaternion.y();
    static_transform.transform.rotation.z = quaternion.z();
    static_transform.transform.rotation.w = quaternion.w();

    static_broadcaster.sendTransform(static_transform);
    ROS_INFO("[RechargeController]: Published static TF from map to charger");

    // 临时坐标点
    geometry_msgs::PoseStamped temp_point;
    temp_point.pose.orientation = req.recharge_goal.pose.orientation;

    double temp_yaw = recharge_pose_.yaw;

    if (chassis_type_ == "FR" || chassis_type_ == "MK")
    {
      temp_yaw = angles::normalize_angle(temp_yaw + 3.1415);
    }

    // 计算开始回充坐标点的位置，距离充点电正前方recharge_dist_m处，方向一致
    temp_point.pose.position.x = recharge_pose_.x + std::cos(temp_yaw) * recharge_dist_;
    temp_point.pose.position.y = recharge_pose_.y + std::sin(temp_yaw) * recharge_dist_;
    temp_point.pose.position.z = 0;

    temp_pose_.x = temp_point.pose.position.x;
    temp_pose_.y = temp_point.pose.position.y;

    ROS_INFO("temp_point point is (%.3f  %.3f)", temp_point.pose.position.x, temp_point.pose.position.y);

    // 取消标志位置0
    cancel_ = false;

    std_msgs::UInt8 type;
    type.data = 0;
    nav_type_pub_.publish(type);

    type.data = 1;
    recharge_type_pub_.publish(type);

    bool to_temp_point = goToTempPoint(temp_point);

    getRobotPose();
    double dx = robot_pose_.x - recharge_pose_.x;
    double dy = robot_pose_.y - recharge_pose_.y;
    to_recharge_pose_dist_ = std::sqrt(dx * dx + dy * dy);

    std::cout << "to_recharge_pose_dist_: " << to_recharge_pose_dist_ << std::endl;

    if (to_temp_point)
    {
      publishCmdVel(0, 0);
      sleep(2);

      // 阿克曼底盘使用2D激光雷达辅助回充
      if (use_2D_scan_)
      {
        centroid_.x = centroid_.y = centroid_.z = 0.0;

        if (fabs(centroid_now_.y) > 0.1 && fabs(centroid_now_.y) <= 0.2)
          y_judge_dist_ = 0.25;

        if (fabs(centroid_now_.y) > 0.2 && fabs(centroid_now_.y) <= 0.3)
          y_judge_dist_ = 0.35;

        if (fabs(centroid_now_.y) > 0.3)
          y_judge_dist_ = 0.45;
      }

      back_has_obs_taltol_time_ = ros::Time::now();
      ros::Rate loop_rate(control_frequency_);

      // 循环
      while (ros::ok())
      {

        // 取消
        if (cancel_)
        {
          res.result = 0;
          cancel_ = 0;
          break;
        }

        // 执行回充
        rechargeControl();

        // 充电成功
        if (is_charge_done_)
        {

          ROS_INFO("recharge done!!!");
          res.result = 1;
          break;
        }

        // 充电失败
        if (is_charge_failed_)
        {

          ROS_WARN("recharge failed!!!");
          res.result = 0;
          break;
        }

        loop_rate.sleep();
      }
      // 停止机器人运动
      publishCmdVel(0.0, 0.0);
      reset();
    }
    return true;
  }

  // DGT底盘信息
  void RechargeController::DgtChassisCB(const yhs_msgs::DgtChassisInfoFb::ConstPtr &msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    is_charge_done_ = msg->io_fb.io_fb_charge_state;
  }

  // FW底盘信息
  void RechargeController::FwChassisCB(const yhs_msgs::FwChassisInfoFb::ConstPtr &msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    is_charge_done_ = msg->bms_flag_fb.bms_flag_fb_charge_flag;
  }

  // MK底盘信息
  void RechargeController::MkChassisCB(const yhs_msgs::MkChassisInfoFb::ConstPtr &msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    is_charge_done_ = msg->bms_flag_info_fb.bms_flag_info_charge_flag;
  }

  // FR底盘信息
  void RechargeController::FrChassisCB(const yhs_msgs::FrChassisInfoFb::ConstPtr &msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    is_charge_done_ = msg->bms_flag_info_fb.bms_flag_info_charge_flag;
  }

  void RechargeController::odomCallback(const nav_msgs::Odometry::ConstPtr &odom_msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_msg_ = odom_msg;
  }

  void RechargeController::publishCmdVel(const double linear_vel, const double angular_vel, const double ackman)
  {
    // 发布控制指令
    geometry_msgs::TwistStamped cmd_vel_pub;
    geometry_msgs::Twist cmd_vel;

    cmd_vel.linear.x = linear_vel;
    cmd_vel.angular.z = angular_vel;

    cmd_vel.angular.y = ackman;

    cmd_vel_pub.header.stamp = ros::Time::now();
    cmd_vel_pub.twist = cmd_vel;
    cmd_vel_pub_.publish(cmd_vel_pub);
  }

  // 老协议
  //  void RechargeController::publishCtrlCmd(const double linear_vel, const double angular_vel, const unsigned char gear, const double slipangle) {
  //    // 发布控制指令

  //   yhs_msgs::FwCtrlCmd msg;

  //   msg.ctrl_cmd_linear = linear_vel;
  //   msg.ctrl_cmd_angular = angular_vel;
  //   msg.ctrl_cmd_gear = gear;
  //   msg.ctrl_cmd_slipangle = slipangle;

  //   ctrl_cmd_pub_.publish(msg);
  // }

  // 新协议
  void RechargeController::publishCtrlCmd(const double linear_vel, const double angular_vel, const unsigned char gear, const double slipangle)
  {
    // 发布控制指令

    yhs_msgs::FwSteeringCtrlCmd msg;

    msg.ctrl_cmd_gear = gear;
    msg.steering_ctrl_cmd_velocity = linear_vel;
    msg.steering_ctrl_cmd_steering = slipangle;

    steering_ctrl_cmd_pub_.publish(msg);
  }

  double RechargeController::pointToLineDistance(const Eigen::Vector2d &A, const Eigen::Vector2d &B, const Eigen::Vector2d &C)
  {
    Eigen::Vector2d AB = B - A;
    Eigen::Vector2d AC = C - A;

    Eigen::Vector2d AB_unit = AB.normalized();

    double projection_length = AC.dot(AB_unit);

    Eigen::Vector2d P = A + projection_length * AB_unit;

    double distance = (C - P).norm();
    return distance;
  }

  double RechargeController::determineSide(const Eigen::Vector2d &A, const Eigen::Vector2d &B, const Eigen::Vector2d &C)
  {
    Eigen::Vector2d AB = B - A;
    Eigen::Vector2d AC = C - A;

    // 计算向量叉积的结果
    double crossProduct = AB.x() * AC.y() - AB.y() * AC.x();

    return crossProduct;
  }

  void RechargeController::rechargeControl()
  {

    // 使用互斥锁保护访问类成员变量的线程安全
    std::lock_guard<std::mutex> lock(mutex_);

    // 获取机器人当前坐标
    if (!getRobotPose())
    {
      is_charge_failed_ = true;
      return;
    }

    // 将回充点的坐标从地图坐标系下转换为机器人坐标系下的坐标
    geometry_msgs::PoseStamped r_p, r_p_t_b_l_p;
    r_p.header.frame_id = "map";
    r_p.pose.position.x = recharge_pose_.x;
    r_p.pose.position.y = recharge_pose_.y;
    r_p.pose.position.z = 0.0;

    r_p.pose.orientation = tf::createQuaternionMsgFromYaw(recharge_pose_.yaw);
    if (!transformPose("base_link", r_p, r_p_t_b_l_p))
    {
      is_charge_failed_ = true;
      return;
    }

    // 计算机器人到回充点的距离和方向
    double dx = robot_pose_.x - recharge_pose_.x;
    double dy = robot_pose_.y - recharge_pose_.y;
    double temp_dist = std::sqrt(dx * dx + dy * dy);
    to_recharge_pose_dist_ = temp_dist;

    double yaw_diff = angles::shortest_angular_distance(robot_pose_.yaw, recharge_pose_.yaw);
    double atan2_yaw = std::atan2(r_p_t_b_l_p.pose.position.y, r_p_t_b_l_p.pose.position.x);

    Vector2d A(recharge_pose_.x, recharge_pose_.y);
    Vector2d B(temp_pose_.x, temp_pose_.y);
    Vector2d C(robot_pose_.x, robot_pose_.y);

    double shortest_dist = pointToLineDistance(A, B, C);
    double left_or_right = determineSide(A, B, C);

    // 需要左右调整变量
    static double left_or_right_init = 0; // 前进到达： <0:left     >0:right    后退到达：>0:left     <0:right

    // 计算机器人需要的线速度和角速度
    double linear_vel = -linear_vel_;
    double angular_vel = 0.0;
    unsigned char gear = 7;
    double slipangle = 0.0;
    double ackman = 0.0;

    if (chassis_type_ == "DGT")
      gear = 3;

    double y_shortest = 0;
    if (use_2D_scan_)
    {
      y_shortest = left_or_right = centroid_now_.y;
      atan2_yaw = std::atan2(centroid_now_.y, centroid_now_.x);

      shortest_dist = y_shortest;
    }

    if (!is_charge_done_)
    {

      // 非阿克曼底盘
      if (chassis_type_ != "FR" && chassis_type_ != "MK")
      {
        // 如果大于yaw_delta，停下来原地旋转
        ROS_INFO("111 yaw_diff: %.3f, yaw_delta_temp_: %.3f", yaw_diff, yaw_delta_temp_);
        if (fabs(yaw_diff) >= yaw_delta_temp_)
        {
          yaw_delta_temp_ = yaw_delta_little_;
          linear_vel = 0.0;
          angular_vel = yaw_diff > 0 ? angular_vel_ : -angular_vel_;

          if (chassis_type_ == "FW")
            gear = 6;
        }

        // 如果大于yaw_delta，调整方向
        else if (fabs(atan2_yaw) >= 0.03)
        {
          slipangle = atan2_yaw > 0 ? -slipangle_ : slipangle_;
        }
      }

      // 阿克曼底盘
      else if (chassis_type_ == "FR" || chassis_type_ == "MK")
      {
        linear_vel = linear_vel_;

        // 不使用2D激光回充
        if (!use_2D_scan_)
        {
          // 左右调整
          if (shortest_dist > 0.03 && !need_left_or_right_adjust_1_ && !need_left_or_right_adjust_2_ && !need_left_or_right_adjust_done_)
          {
            need_left_or_right_adjust_1_ = true;
            left_or_right_init = left_or_right;
          }

          // 调整过程
          if (need_left_or_right_adjust_1_)
          {
            // std::cout << "start 111" << std::endl;
            angular_vel = left_or_right_init > 0 ? 0.5 : -0.5;

            if (left_or_right_init * left_or_right < 0)
            {
              // 往一边调整到位了，开始往反方向调整
              if (shortest_dist > y_judge_dist_)
              {
                need_left_or_right_adjust_2_ = true;
                need_left_or_right_adjust_1_ = false;
              }
            }
          }

          // 往一边调整到位了，持续往反方向调整
          else if (need_left_or_right_adjust_2_)
          {
            // std::cout << "start 222" << std::endl;
            angular_vel = left_or_right_init > 0 ? -0.5 : 0.5;
          }

          // 左右调整过后，开始微调
          else if (fabs(atan2_yaw) >= 0.02)
          {
            // std::cout << "start 000" << std::endl;
            // yaw_delta_temp_ = yaw_delta_little_;
            linear_vel = linear_vel_;
            angular_vel = atan2_yaw > 0 ? angular_vel_ : -angular_vel_;
          }
          else
            ;

          // 最后近距离做后退调整
          if ((temp_dist < 0.15 && fabs(yaw_diff) > yaw_delta_) || start_back_adjust_1_)
          {
            start_back_adjust_1_ = true;
            linear_vel = -linear_vel_;
            angular_vel = yaw_diff > 0 ? -0.4 : 0.4;
          }

          if (fabs(yaw_diff) < yaw_delta_little_)
          {
            need_left_or_right_adjust_2_ = false;
            need_left_or_right_adjust_done_ = true;

            if (start_back_adjust_1_)
            {
              start_back_adjust_1_ = false;
              yaw_delta_ = yaw_delta_big_;
            }
          }
        }

        // 使用2D激光回充
        else
        {
          // 左右调整
          if (fabs(y_shortest) > 0.03 && !need_left_or_right_adjust_1_ && !need_left_or_right_adjust_2_ && !need_left_or_right_adjust_done_ && centroid_now_.x > 1.0)
          {
            need_left_or_right_adjust_1_ = true;
            left_or_right_init = y_shortest;
          }

          // 调整过程
          if (need_left_or_right_adjust_1_)
          {
            angular_vel = left_or_right_init > 0 ? 0.5 : -0.5;

            if (left_or_right_init * left_or_right < 0)
            {
              // 往一边调整到位了，开始往反方向调整
              if (fabs(y_shortest) > y_judge_dist_)
              {
                need_left_or_right_adjust_2_ = true;
                need_left_or_right_adjust_1_ = false;
              }
            }
          }

          // 往一边调整到位了，持续往反方向调整
          else if (need_left_or_right_adjust_2_)
          {
            angular_vel = left_or_right_init > 0 ? -0.5 : 0.5;
          }

          // 左右调整过后，开始微调
          else if (fabs(atan2_yaw) >= 0.01)
          {
            // yaw_delta_temp_ = yaw_delta_little_;
            linear_vel = linear_vel_;
            angular_vel = atan2_yaw > 0 ? angular_vel_ : -angular_vel_;
          }
          else
            ;

          if (fabs(yaw_diff) < yaw_delta_little_ + 0.08)
          {
            need_left_or_right_adjust_2_ = false;
            need_left_or_right_adjust_done_ = true;
          }
        }
      }
    }
    else
    {
      return;
    }

    // 检查运动过程在是否有障碍物
    yhs_msgs::PathIsValid back_path;
    double dist_step = -0.05;
    if (chassis_type_ == "FR")
      dist_step = 0.05;
    for (int i = 0; i < 5; i++)
    {

      geometry_msgs::PoseStamped transformed_point_in, transformed_point_out;
      transformed_point_in.header.stamp = ros::Time();
      transformed_point_in.header.frame_id = "base_link";

      transformed_point_in.pose.position.x = dist_step * i;
      transformed_point_in.pose.orientation.w = 1;

      // 如果转换失败
      if (!transformPose("map", transformed_point_in, transformed_point_out))
      {
        is_charge_failed_ = true;
        return;
      }

      back_path.request.checked_path.poses.push_back(transformed_point_out);
    }

    bool back_is_safe = true;
    if (client_.call(back_path))
    {
      if (back_path.response.result == 0 && temp_dist > check_obs_dist_in_back_)
      {
        ROS_WARN("chage back has obs!!!");
        back_is_safe = false;
      }
      else
        back_has_obs_taltol_time_ = ros::Time::now();
    }
    else
    {
      ROS_ERROR("Failed to call service %s", client_.getService().c_str());
      back_is_safe = false;
    }

    if (!back_is_safe)
    {
      linear_vel = 0.0;
      angular_vel = 0.0;

      // 有障碍物，超时
      if ((ros::Time::now() - back_has_obs_taltol_time_).toSec() > recharge_time_out_)
      {

        is_charge_failed_ = true;
        ROS_WARN("obs except!!!");
        return;
      }
    }

    // 异常处理，偏离充电桩
    if (shortest_dist > shortest_dist_y_ /*|| r_p_t_b_l_p.pose.position.x > shortest_dist_x_*/ || fabs(yaw_diff) > yaw_diff_err_)
    {
      linear_vel = 0.0;
      angular_vel = 0.0;
      is_charge_failed_ = true;
      ROS_WARN("robot position except!!! %.3f, %.3f", shortest_dist, fabs(yaw_diff));
      return;
    }

    // 超时异常
    static ros::Time keep_time = ros::Time::now();
    if (temp_dist > 0.2)
    {
      keep_time = ros::Time::now();
    }
    if ((ros::Time::now() - keep_time).toSec() > over_time_)
    {
      linear_vel = 0.0;
      angular_vel = 0.0;
      is_charge_failed_ = true;
      ROS_WARN("time out except!!!");
      return;
    }

    // 2D激光检测异常
    if (use_2D_scan_ && centroid_.z == 88)
    {
      linear_vel = 0.0;
      angular_vel = 0.0;
      is_charge_failed_ = true;
      ROS_WARN("2D scan check time out except!!!");
      return;
    }

    // FW底盘轮子回正
    if (fabs(angular_fb_) > 13 && (fabs(linear_vel) > 0.01 || fabs(slipangle) > 3) && chassis_type_ == "FW")
    {
      linear_vel = 0.0;
      angular_vel = 0.0;
    }

    if (chassis_type_ == "FR" || chassis_type_ == "MK")
    {
      gear = 6;

      linear_vel = linear_vel;
      angular_vel = angular_vel;

      ackman = 88;
    }

    // 发布控制指令
    if (gear != 7)
      publishCmdVel(linear_vel, angular_vel, ackman);
    else
      publishCtrlCmd(linear_vel, angular_vel, gear, slipangle);
  }

  void RechargeController::reset()
  {
    std::lock_guard<std::mutex> lock(mutex_);

    is_charge_failed_ = false;
    is_charge_done_ = false;
    is_disrecharging_ = false;

    start_back_adjust_1_ = false;
    start_back_adjust_2_ = false;

    need_left_or_right_adjust_1_ = false;
    need_left_or_right_adjust_2_ = false;
    need_left_or_right_adjust_done_ = false;

    yaw_delta_big_ = yaw_delta_biggest_;
    yaw_delta_temp_ = yaw_delta_;

    dist_delta_temp_ = dist_delta_;
    dist_delta_big_ = dist_delta_biggest_;

    ros::NodeHandle private_nh("~");
    private_nh.param("/recharge_controller/y_judge_dist", y_judge_dist_, 0.03);

    time_obs_taltol_ = 0;
    time_chage_done_taltol_ = 0;
  }
} // namespace recharge_controller_ns
