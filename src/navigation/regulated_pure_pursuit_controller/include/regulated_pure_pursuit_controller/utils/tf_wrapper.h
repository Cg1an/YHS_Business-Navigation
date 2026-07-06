#ifndef TF_WRAPPER_HPP
#define TF_WRAPPER_HPP

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

namespace tf_wrapper
{

  /**
   * @brief 将单个位姿点从源坐标系转换到目标坐标系（ROS1 tf::TransformListener 版本）
   * @param point 输入点（geometry_msgs::PoseStamped）
   * @param tf_listener tf::TransformListener 指针
   * @param target_frame 目标坐标系（如 "base_link"）
   * @param source_frame 源坐标系（可选，默认从 point.header.frame_id 读取）
   * @return geometry_msgs::PoseStamped 转换后的点
   * @throws tf::TransformException 如果转换失败
   */
  inline geometry_msgs::PoseStamped transformPointToFrame(
      const geometry_msgs::PoseStamped &point,
      tf::TransformListener *tf_listener,
      const std::string &target_frame,
      const std::string &source_frame = "")
  {
    geometry_msgs::PoseStamped transformed_point;
    try
    {
      // 如果未指定 source_frame，则使用 point 自带的 frame_id
      const std::string &frame_id = source_frame.empty() ? point.header.frame_id : source_frame;

      // 确保时间戳一致（ROS1 中常用 ros::Time(0) 表示最新可用变换）
      geometry_msgs::PoseStamped point_in = point;
      point_in.header.stamp = ros::Time(0);

      // 执行坐标变换
      tf_listener->transformPose(target_frame, point_in, transformed_point);
    }
    catch (const tf::TransformException &ex)
    {
      ROS_ERROR("Failed to transform point: %s", ex.what());
      throw; // 重新抛出异常，由调用方处理
    }
    return transformed_point;
  }

  /**
   * @brief 将路径从源坐标系转换到目标坐标系（ROS1 tf::TransformListener 版本）
   * @param plan 输入路径（std::vector<geometry_msgs::PoseStamped>）
   * @param tf_listener tf::TransformListener 指针（用于坐标变换）
   * @param target_frame 目标坐标系（如 "base_link"）
   * @param source_frame 源坐标系（可选，默认从 pose.header.frame_id 读取）
   * @return std::vector<geometry_msgs::PoseStamped> 转换后的路径
   * @throws tf::TransformException 如果转换失败
   */
  inline std::vector<geometry_msgs::PoseStamped> transformPlanToFrame(
      const std::vector<geometry_msgs::PoseStamped> &plan,
      tf::TransformListener *tf_listener,
      const std::string &target_frame,
      const std::string &source_frame = "")
  {
    std::vector<geometry_msgs::PoseStamped> transformed_plan;
    transformed_plan.reserve(plan.size()); // 预分配空间

    for (const auto &pose : plan)
    {
      geometry_msgs::PoseStamped transformed_pose;
      try
      {
        const std::string &frame_id = source_frame.empty() ? pose.header.frame_id : source_frame;

        // 创建输入姿势的副本并更新时间戳
        geometry_msgs::PoseStamped pose_in = pose;
        pose_in.header.stamp = ros::Time(0); // 使用最新变换

        tf_listener->transformPose(target_frame, pose_in, transformed_pose);
        transformed_plan.push_back(transformed_pose);
      }
      catch (const tf::TransformException &ex)
      {
        ROS_ERROR_THROTTLE(1, "[tf_wrapper]: Failed to transform pose: %s", ex.what());
        throw;
      }
    }
    return transformed_plan;
  }

} // namespace tf_wrapper

#endif // TF_WRAPPER_HPP
