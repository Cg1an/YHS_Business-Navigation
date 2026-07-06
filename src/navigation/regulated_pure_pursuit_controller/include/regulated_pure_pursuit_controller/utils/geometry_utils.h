// Copyright (c) 2019 Intel Corporation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef GEOMETRY_UTILS_HPP
#define GEOMETRY_UTILS_HPP

#include <cmath>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Pose2D.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <nav_msgs/Path.h>

namespace nav_utils
{

  namespace geometry_utils
  {

    // 获取前视点
    geometry_msgs::PoseStamped getLookAheadPoint(const double &lookahead_dist,
                                                 const std::vector<geometry_msgs::PoseStamped> &transformed_plan,
                                                 const bool &is_in_narrow_region)
    {
      // Find the first pose which is at a distance greater than the lookahead distance
      auto goal_pose_it = std::find_if(
          transformed_plan.begin(), transformed_plan.end(), [&](const auto &ps)
          { return std::hypot(ps.pose.position.x, ps.pose.position.y) >= lookahead_dist; });

      // If the number of poses is not far enough, take the last pose
      if (goal_pose_it == transformed_plan.end())
      {
        goal_pose_it = std::prev(transformed_plan.end());
      }

      // 检查是否在狭窄区域且前视点在机器人后方
      if (is_in_narrow_region && goal_pose_it->pose.position.x < 0)
      {
        // 寻找第一个x坐标为正的位姿作为前视点
        auto forward_pose_it = std::find_if(
            transformed_plan.begin(), transformed_plan.end(), [&](const auto &ps)
            { return ps.pose.position.x >= 0 && std::hypot(ps.pose.position.x, ps.pose.position.y) >= lookahead_dist; });

        // 如果找到正向位姿，使用它；否则保持原选择
        if (forward_pose_it != transformed_plan.end())
        {
          goal_pose_it = forward_pose_it;
        }
      }

      return *goal_pose_it;
    }

    // 计算点到直线的垂直距离
    inline double pointToLineDistance(const Eigen::Vector2d &point, const Eigen::Vector2d &line_start, const Eigen::Vector2d &line_end)
    {
      Eigen::Vector2d line_vec = line_end - line_start;
      Eigen::Vector2d point_vec = point - line_start;
      double area = line_vec.x() * point_vec.y() - line_vec.y() * point_vec.x();
      return std::abs(area) / line_vec.norm();
    }

    // 计算路径的弯曲程度
    std::pair<double, double> calculatePathCurvature(const std::vector<geometry_msgs::PoseStamped> &transformed_local_plan,
                                                     const uint8_t &nav_type_,
                                                     const uint8_t &nav_mode_,
                                                     const int &n_zero_dot_three_,
                                                     const int &n_zero_dot_three_not_free_)
    {
      double total_line_distance = 0.0;
      double direction_difference_sum = 0.0; // 一定范围内,路径上每个点的tan角度的绝对值之和
      int value_num = 0;

      Eigen::Vector2d start_point(transformed_local_plan.front().pose.position.x, transformed_local_plan.front().pose.position.y);
      Eigen::Vector2d end_point(transformed_local_plan.back().pose.position.x, transformed_local_plan.back().pose.position.y);

      int n_zero_dot_three_temp = n_zero_dot_three_;
      if (nav_type_ > 0)
        n_zero_dot_three_temp = n_zero_dot_three_not_free_;

      for (int i = 1; i < n_zero_dot_three_temp; i++)
      {
        geometry_msgs::PoseStamped pose = getLookAheadPoint(i * 0.1, transformed_local_plan, false);
        double angular_front = fabs(std::atan2(pose.pose.position.y, pose.pose.position.x));

        if (nav_mode_ == 1)
          angular_front = 3.1416 - angular_front;

        direction_difference_sum += angular_front;
        value_num++;

        Eigen::Vector2d point(pose.pose.position.x, pose.pose.position.y);
        total_line_distance += pointToLineDistance(point, start_point, end_point);
      }
      if (value_num > 1)
      {
        total_line_distance /= value_num;
        direction_difference_sum /= value_num;
      }

      return std::make_pair(total_line_distance, direction_difference_sum);
    }

    // 计算路径两点最大角度差
    inline double calcuteTwoPointsMaxAngleChange(const std::vector<geometry_msgs::PoseStamped> &transformed_local_plan)
    {
      double max_angle = 0.0;
      for (size_t i = 1; i < transformed_local_plan.size() - 1; ++i)
      {
        // 获取三个连续点
        const auto &prev = transformed_local_plan[i - 1].pose.position;
        const auto &curr = transformed_local_plan[i].pose.position;
        const auto &next = transformed_local_plan[i + 1].pose.position;

        // 计算向量
        double dx1 = curr.x - prev.x;
        double dy1 = curr.y - prev.y;
        double dx2 = next.x - curr.x;
        double dy2 = next.y - curr.y;

        // 计算夹角
        double dot = dx1 * dx2 + dy1 * dy2;
        double cross = dx1 * dy2 - dy1 * dx2;
        double angle = atan2(cross, dot);

        if (fabs(angle) > max_angle)
          max_angle = fabs(angle);
      }
      return max_angle;
    }

    /**
     * @brief Get a geometry_msgs Quaternion from a yaw angle
     * @param angle Yaw angle to generate a quaternion from
     * @return geometry_msgs Quaternion
     */
    inline geometry_msgs::Quaternion orientationAroundZAxis(double angle)
    {
      tf2::Quaternion q;
      q.setRPY(0, 0, angle); // void returning function
      return tf2::toMsg(q);
    }

    /**
     * @brief Get the L2 distance between 2 geometry_msgs::Points
     * @param pos1 First point
     * @param pos1 Second point
     * @return double L2 distance
     */
    inline double euclidean_distance(
        const geometry_msgs::Point &pos1,
        const geometry_msgs::Point &pos2)
    {
      double dx = pos1.x - pos2.x;
      double dy = pos1.y - pos2.y;
      return std::hypot(dx, dy);
    }

    /**
     * @brief Get the L2 distance between 2 geometry_msgs::Poses
     * @param pos1 First pose
     * @param pos1 Second pose
     * @return double L2 distance
     */
    inline double euclidean_distance(
        const geometry_msgs::Pose &pos1,
        const geometry_msgs::Pose &pos2)
    {
      double dx = pos1.position.x - pos2.position.x;
      double dy = pos1.position.y - pos2.position.y;
      return std::hypot(dx, dy);
    }

    /**
     * @brief Get the L2 distance between 2 geometry_msgs::PoseStamped
     * @param pos1 First pose
     * @param pos1 Second pose
     * @return double L2 distance
     */
    inline double euclidean_distance(
        const geometry_msgs::PoseStamped &pos1,
        const geometry_msgs::PoseStamped &pos2)
    {
      return euclidean_distance(pos1.pose, pos2.pose);
    }

    /**
     * @brief Get the L2 distance between 2 geometry_msgs::Pose2D
     * @param pos1 First pose
     * @param pos1 Second pose
     * @return double L2 distance
     */
    inline double euclidean_distance(
        const geometry_msgs::Pose2D &pos1,
        const geometry_msgs::Pose2D &pos2)
    {
      double dx = pos1.x - pos2.x;
      double dy = pos1.y - pos2.y;

      return std::hypot(dx, dy);
    }

    /**
     * Find element in iterator with the minimum calculated value
     */
    template <typename Iter, typename Getter>
    inline Iter min_by(Iter begin, Iter end, Getter getCompareVal)
    {
      if (begin == end)
      {
        return end;
      }
      auto lowest = getCompareVal(*begin);
      Iter lowest_it = begin;
      for (Iter it = ++begin; it != end; ++it)
      {
        auto comp = getCompareVal(*it);
        if (comp < lowest)
        {
          lowest = comp;
          lowest_it = it;
        }
      }
      return lowest_it;
    }

    /**
     * Find first element in iterator that is greater integrated distance than comparevalue
     */
    template <typename Iter, typename Getter>
    inline Iter first_after_integrated_distance(Iter begin, Iter end, Getter getCompareVal)
    {
      if (begin == end)
      {
        return end;
      }
      Getter dist = 0.0;
      for (Iter it = begin; it != end - 1; it++)
      {
        dist += euclidean_distance(*it, *(it + 1));
        if (dist > getCompareVal)
        {
          return it + 1;
        }
      }
      return end;
    }

    /**
     * @brief Calculate the length of the provided path, starting at the provided index
     * @param path Path containing the poses that are planned
     * @param start_index Optional argument specifying the starting index for
     * the calculation of path length. Provide this if you want to calculate length of a
     * subset of the path.
     * @return double Path length
     */
    inline double calculate_path_length(const nav_msgs::Path &path, size_t start_index = 0)
    {
      if (start_index + 1 >= path.poses.size())
      {
        return 0.0;
      }
      double path_length = 0.0;
      for (size_t idx = start_index; idx < path.poses.size() - 1; ++idx)
      {
        path_length += euclidean_distance(path.poses[idx].pose, path.poses[idx + 1].pose);
      }
      return path_length;
    }

  } // namespace geometry_utils

} // namespace nav_util

#endif // GEOMETRY_UTILS_HPP
