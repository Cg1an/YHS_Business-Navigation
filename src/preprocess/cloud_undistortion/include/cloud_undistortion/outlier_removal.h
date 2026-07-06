#ifndef OUTLIER_REMOVAL_H
#define OUTLIER_REMOVAL_H

#include <ros/ros.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>
#include <unordered_map>
#include <memory>

typedef pcl::PointXYZI PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

class OutlierRemoval
{
public:
  OutlierRemoval();
  ~OutlierRemoval();

  void setGridSize(double grid_size);

  void setMinNeighborGrids(int min_neighbor_grids);

  void setMinPointsPerGrid(int min_points);

  void filter(const PointCloudXYZI::Ptr &input_cloud,
              PointCloudXYZI::Ptr &output_cloud);

  size_t getRemovedPointsCount() const { return removed_points_count_; }
  double getRemovedPointsRatio() const { return removed_ratio_; }

private:
  inline int64_t getGridIndex(const PointType &point) const;

  void getNeighborGrids(int64_t grid_index, std::vector<int64_t> &neighbors) const;

  void gridIndexToCoords(int64_t index, int &x, int &y, int &z) const;

  int64_t coordsToGridIndex(int x, int y, int z) const;

private:
  double grid_size_;        // 网格大小
  double inv_grid_size_;    // 网格大小的倒数，避免除法
  int min_neighbor_grids_;  // 最小邻居网格数
  int min_points_per_grid_; // 每个网格最小点数
  size_t removed_points_count_;
  double removed_ratio_;
  static const int GRID_RANGE = 100000; // 网格范围 (-100000 到 100000)
};

#endif // OUTLIER_REMOVAL_H