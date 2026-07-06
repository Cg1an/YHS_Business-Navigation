/*
 * map_saver
 * Copyright (c) 2008, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the <ORGANIZATION> nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <cstdio>
#include "ros/ros.h"
#include "ros/console.h"
#include "nav_msgs/GetMap.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "geometry_msgs/Quaternion.h"

#include <queue>
#include <vector>
#include <omp.h>     // OpenMP 并行计算库
#include <algorithm> // 用于min/max函数

using namespace std;

/**
 * @brief Map generation node.
 */
class MapGenerator
{

public:
  MapGenerator(const std::string &mapname, int threshold_occupied = 100, int threshold_free = 0)
      : mapname_(mapname), saved_map_(false), threshold_occupied_(threshold_occupied), threshold_free_(threshold_free)
  {
    ros::NodeHandle n;
    ros::NodeHandle private_node("~");

    private_node.param("/map_server/is_smooth", is_smooth_, false);
    private_node.param("/map_server/is_remove_noise", is_remove_noise_, false);

    ROS_INFO("Waiting for the map");
    ROS_INFO("is_smooth : %d, is_remove_noise: %d", is_smooth_, is_remove_noise_);

    map_sub_ = n.subscribe("map", 1, &MapGenerator::mapCallback, this);
  }

  void CleanIrregularNoise(std::vector<int8_t> &map, int width, int height)
  {
    // 1. 初始化访问标记数组，记录哪些点已经被处理过
    std::vector<bool> visited(width * height, false);

    // 定义4邻域的偏移量 (上、下、左、右)
    const int dx[4] = {-1, 1, 0, 0};
    const int dy[4] = {0, 0, -1, 1};

    // 2. 预计算候选点 - 只收集需要处理的点(既不是0也不是100的点)
    std::vector<int> candidates;
    for (int y = 1; y < height - 1; ++y)
    { // 跳过边缘
      for (int x = 1; x < width - 1; ++x)
      {
        int idx = y * width + x;
        if (map[idx] != 0 && map[idx] != 100)
        {
          candidates.push_back(idx);
        }
      }
    }

    // 3. 并行处理所有候选点
    #pragma omp parallel for schedule(dynamic) // 动态调度以平衡负载
    for (size_t i = 0; i < candidates.size(); ++i)
    {
      int idx = candidates[i];

      // 如果该点已经被其他线程处理过，则跳过
      if (visited[idx])
        continue;

      // 4. 准备区域收集器，存储当前连通区域的所有点
      std::vector<int> region;
      region.reserve(256);       // 预分配空间，减少动态扩容开销
      region.push_back(idx);     // 加入当前点
      visited[idx] = true;       // 标记为已访问
      bool is_surrounded = true; // 标记该区域是否被自由空间(0)包围

      // 5. 使用类似BFS的方式探索整个连通区域
      // 这里使用vector模拟队列，通过索引访问提高效率
      for (size_t j = 0; j < region.size(); ++j)
      {
        int current = region[j];
        int cy = current / width; // 计算当前点的y坐标
        int cx = current % width; // 计算当前点的x坐标

        // 检查4邻域
        for (int k = 0; k < 4; ++k)
        {
          int nx = cx + dx[k];
          int ny = cy + dy[k];

          // 6. 处理边界情况
          if (nx <= 0 || nx >= width - 1 || ny <= 0 || ny >= height - 1)
          {
            // 如果边界点不是自由空间(0)，则该区域不被自由空间完全包围
            if (map[ny * width + nx] != 0)
            {
              is_surrounded = false;
            }
            continue;
          }

          int nidx = ny * width + nx; // 邻域点的线性索引

          // 7. 处理邻域点
          if (map[nidx] != 0 && map[nidx] != 100 && !visited[nidx])
          {
            // 使用临界区保护共享数据
            #pragma omp critical
            {
              visited[nidx] = true; // 标记为已访问
            }
            region.push_back(nidx); // 加入区域
          }
          else if (map[nidx] == 100)
          {
            // 如果邻域点是障碍物(100)，则该区域不被自由空间完全包围
            is_surrounded = false;
          }
        }
      }

      // 8. 如果该区域被自由空间完全包围，则清除该区域
      if (is_surrounded)
      {
        // 使用临界区保护共享数据
        #pragma omp critical
        {
          for (int cell : region)
          {
            map[cell] = 0; // 设置为自由空间
          }
        }
      }
    }
  }

  void mapCallback(const nav_msgs::OccupancyGridConstPtr &map)
  {
    ROS_INFO("Received a %d X %d map @ %.3f m/pix",
             map->info.width,
             map->info.height,
             map->info.resolution);

    // Step 1: 创建地图数据副本
    std::vector<int8_t> modified_data = map->data;
    const int width = map->info.width;
    const int height = map->info.height;
    std::vector<std::pair<int, int>> cells_to_modify;

    if (is_smooth_)
    {
      ros::Time start_time = ros::Time::now();
      // 第一阶段：处理对称条件及原有逻辑
      std::vector<std::pair<int, int>> phase1_cells;
      for (int y = 2; y < height - 2; ++y) // y从2开始，避免y-2<0
      {
        for (int x = 2; x < width - 2; ++x)
        {
          /*
            ​​20	21	22	23	24
            ​​15	16	17	18	19
            ​​10	11	12	13	14
            ​​ 5	 6	 7	 8	 9
            ​ ​0	 1	 2	 3	 4
            ————————————————————> X
          */
          const int idx = y * width + x;
          if (modified_data[idx] == 100) // 单元格当前是被占用的（值为 100）
          {
            // 原有逻辑：检查邻域和对称条件
            /*
                □
              □ ■ □
                □
            */
            bool has_free_neighbor = // 其 4 邻域（上下左右）至少有一个空闲区域（值为 0）
                (modified_data[idx - width] == 0) ||
                (modified_data[idx + width] == 0) ||
                (modified_data[idx - 1] == 0) ||
                (modified_data[idx + 1] == 0);

            /*
              □ # #
              ■ ■ ■
              # # □
            */
            bool horizontal_symmetric = // 不满足对称条件（水平、垂直或对角线对称）
                (modified_data[idx - 2] == 0) &&
                (modified_data[idx + 2] == 0) &&
                (modified_data[idx - 1] == 100) &&
                (modified_data[idx + 1] == 100);

            /*
                □
                ■
                ■
                ■
                □
            */
            bool vertical_symmetric =
                (modified_data[idx - 2 * width] == 0) &&
                (modified_data[idx + 2 * width] == 0) &&
                (modified_data[idx - width] == 100) &&
                (modified_data[idx + width] == 100);

            /*
              # # □
              # # #
              ■ # #
              # ■ #
              # # □
            */
            bool diagonal_symmetric_1 =
                (modified_data[idx - 2 * width - 2] == 0) &&
                (modified_data[idx + 2 * width + 2] == 0) &&
                (modified_data[idx - width - 1] == 100);

            /*
              □ # #
              # # #
              # # ■
              # ■ #
              □ # #
            */
            bool diagonal_symmetric_2 =
                (modified_data[idx - 2 * width + 2] == 0) &&
                (modified_data[idx + 2 * width - 2] == 0) &&
                (modified_data[idx - width + 1] == 100);

            bool has_symmetric_free = horizontal_symmetric || vertical_symmetric ||
                                      diagonal_symmetric_1 || diagonal_symmetric_2;

            // 原有条件：邻域有空闲且不满足对称条件
            if (has_free_neighbor && !has_symmetric_free)
            {
              phase1_cells.push_back({x, y});
            }
          }
        }
      }
      // 应用第一阶段修改（对称条件处理）
      for (const auto &cell : phase1_cells)
      {
        modified_data[cell.second * width + cell.first] = 0; // 设置为空闲区域（0）
      }

      // 第二阶段：处理凸起点（邻域有3个空闲点）
      std::vector<std::pair<int, int>> phase2_cells;
      for (int y = 2; y < height - 2; ++y)
      {
        for (int x = 2; x < width - 2; ++x)
        {
          const int idx = y * width + x;
          // if (modified_data[idx] == 100)
          if (modified_data[idx] != 0)
          {
            // 统计4邻域空闲点数量
            int free_count = 0;
            free_count += (modified_data[idx - width] == 0) ? 1 : 0; // 下
            free_count += (modified_data[idx + width] == 0) ? 1 : 0; // 上
            free_count += (modified_data[idx - 1] == 0) ? 1 : 0;     // 左
            free_count += (modified_data[idx + 1] == 0) ? 1 : 0;     // 右

            /* 新增条件：邻域有3个空闲点
              # # #
              □ ■ □
              # □ #
            */
            if (free_count == 3)
            {
              phase2_cells.push_back({x, y});
            }
          }
        }
      }
      // 应用第二阶段修改（凸起点处理）
      for (const auto &cell : phase2_cells)
      {
        modified_data[cell.second * width + cell.first] = 0;
      }
      ROS_WARN("smooth map time cost: %f", (ros::Time::now() - start_time).toSec());
    }

    if (is_remove_noise_)
    {
      // DXS ADD: 处理未知区域噪点
      ros::Time start_time = ros::Time::now();

      CleanIrregularNoise(modified_data, width, height); // 清理不规则形状的未知噪点

      ROS_WARN("remove noise time cost: %f", (ros::Time::now() - start_time).toSec());
    }

    // Step 4: 保存处理后的PGM文件
    std::string mapdatafile = mapname_ + ".pgm";
    ROS_INFO("Writing map occupancy data to %s", mapdatafile.c_str());
    FILE *out = fopen(mapdatafile.c_str(), "w");
    if (!out)
    {
      ROS_ERROR("Couldn't save map file to %s", mapdatafile.c_str());
      return;
    }

    fprintf(out, "P5\n# CREATOR: map_saver.cpp %.3f m/pix\n%d %d\n255\n",
            map->info.resolution, width, height);

    // 写入处理后的数据（注意Y轴翻转）
    for (unsigned int y = 0; y < height; y++)
    {
      for (unsigned int x = 0; x < width; x++)
      {
        // 计算翻转后的索引
        unsigned int i = x + (height - y - 1) * width;
        int8_t value = modified_data[i];

        // 按值分类（空闲=0，占用=100，未知=-1）
        if (value == 0)
        {                  // 空闲区域
          fputc(254, out); // 白色
        }
        else if (value == 100)
        {                  // 占用区域
          fputc(000, out); // 黑色
        }
        else
        {                  // 未知区域
          fputc(205, out); // 灰色
        }
      }
    }

    fclose(out);

    std::string mapmetadatafile = mapname_ + ".yaml";
    ROS_INFO("Writing map occupancy data to %s", mapmetadatafile.c_str());
    FILE *yaml = fopen(mapmetadatafile.c_str(), "w");

    /*
      resolution: 0.100000
      origin: [0.000000, 0.000000, 0.000000]
      #
      negate: 0
      occupied_thresh: 0.65
      free_thresh: 0.196
    */

    geometry_msgs::Quaternion orientation = map->info.origin.orientation;
    tf2::Matrix3x3 mat(tf2::Quaternion(
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w));
    double yaw, pitch, roll;
    mat.getEulerYPR(yaw, pitch, roll);

    fprintf(yaml, "image: %s\nresolution: %f\norigin: [%f, %f, %f]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n\n",
            mapdatafile.c_str(), map->info.resolution, map->info.origin.position.x, map->info.origin.position.y, yaw);

    fclose(yaml);

    ROS_INFO("Done\n");
    saved_map_ = true;
  }

  std::string mapname_;
  ros::Subscriber map_sub_;
  bool saved_map_;
  int threshold_occupied_;
  int threshold_free_;
  bool is_smooth_;
  bool is_remove_noise_;
};

#define USAGE "Usage: \n"        \
              "  map_saver -h\n" \
              "  map_saver [--occ <threshold_occupied>] [--free <threshold_free>] [-f <mapname>] [ROS remapping args]"

int main(int argc, char **argv)
{
  ros::init(argc, argv, "map_saver");
  std::string mapname = "map";
  int threshold_occupied = 100;
  int threshold_free = 0;

  for (int i = 1; i < argc; i++)
  {
    if (!strcmp(argv[i], "-h"))
    {
      puts(USAGE);
      return 0;
    }
    else if (!strcmp(argv[i], "-f"))
    {
      if (++i < argc)
        mapname = argv[i];
      else
      {
        puts(USAGE);
        return 1;
      }
    }
    else if (!strcmp(argv[i], "--occ"))
    {
      if (++i < argc)
      {
        threshold_occupied = std::atoi(argv[i]);
        if (threshold_occupied < 1 || threshold_occupied > 100)
        {
          ROS_ERROR("threshold_occupied must be between 1 and 100");
          return 1;
        }
      }
      else
      {
        puts(USAGE);
        return 1;
      }
    }
    else if (!strcmp(argv[i], "--free"))
    {
      if (++i < argc)
      {
        threshold_free = std::atoi(argv[i]);
        if (threshold_free < 0 || threshold_free > 100)
        {
          ROS_ERROR("threshold_free must be between 0 and 100");
          return 1;
        }
      }
      else
      {
        puts(USAGE);
        return 1;
      }
    }
    else
    {
      puts(USAGE);
      return 1;
    }
  }

  if (threshold_occupied <= threshold_free)
  {
    ROS_ERROR("threshold_free must be smaller than threshold_occupied");
    return 1;
  }

  MapGenerator mg(mapname, threshold_occupied, threshold_free);

  while (!mg.saved_map_ && ros::ok())
    ros::spinOnce();

  return 0;
}
