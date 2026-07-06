#include "cloud_undistortion/outlier_removal.h"
#include <algorithm>
#include <cmath>

OutlierRemoval::OutlierRemoval()
    : grid_size_(0.2),
      inv_grid_size_(5.0),
      min_neighbor_grids_(2),
      min_points_per_grid_(1),
      removed_points_count_(0),
      removed_ratio_(0.0)
{
}

OutlierRemoval::~OutlierRemoval() {}

void OutlierRemoval::setGridSize(double grid_size)
{
  grid_size_ = std::max(0.05, std::min(grid_size, 2.0));
  inv_grid_size_ = 1.0 / grid_size_;
}

void OutlierRemoval::setMinNeighborGrids(int min_neighbor_grids)
{
  min_neighbor_grids_ = std::max(0, std::min(min_neighbor_grids, 10));
}

void OutlierRemoval::setMinPointsPerGrid(int min_points)
{
  min_points_per_grid_ = std::max(1, std::min(min_points, 10));
}

inline int64_t OutlierRemoval::getGridIndex(const PointType &point) const
{
  const int gx = static_cast<int>(std::floor(point.x * inv_grid_size_));
  const int gy = static_cast<int>(std::floor(point.y * inv_grid_size_));
  const int gz = static_cast<int>(std::floor(point.z * inv_grid_size_));

  if (gx < -GRID_RANGE || gx > GRID_RANGE ||
      gy < -GRID_RANGE || gy > GRID_RANGE ||
      gz < -GRID_RANGE || gz > GRID_RANGE)
  {
    return -1;
  }

  return coordsToGridIndex(gx, gy, gz);
}

int64_t OutlierRemoval::coordsToGridIndex(int x, int y, int z) const
{
  const int64_t range_size = 2 * GRID_RANGE + 1;
  return static_cast<int64_t>(x + GRID_RANGE) +
         static_cast<int64_t>(y + GRID_RANGE) * range_size +
         static_cast<int64_t>(z + GRID_RANGE) * range_size * range_size;
}

void OutlierRemoval::gridIndexToCoords(int64_t index, int &x, int &y, int &z) const
{
  const int64_t range_size = 2 * GRID_RANGE + 1;
  int64_t temp = index;

  x = static_cast<int>(temp % range_size) - GRID_RANGE;
  temp /= range_size;

  y = static_cast<int>(temp % range_size) - GRID_RANGE;
  temp /= range_size;

  z = static_cast<int>(temp) - GRID_RANGE;
}

void OutlierRemoval::getNeighborGrids(int64_t grid_index, std::vector<int64_t> &neighbors) const
{
  neighbors.clear();
  int gx, gy, gz;
  gridIndexToCoords(grid_index, gx, gy, gz);

  for (int dx = -1; dx <= 1; ++dx)
  {
    for (int dy = -1; dy <= 1; ++dy)
    {
      const int nx = gx + dx;
      const int ny = gy + dy;

      if (nx < -GRID_RANGE || nx > GRID_RANGE ||
          ny < -GRID_RANGE || ny > GRID_RANGE)
      {
        continue;
      }

      for (int dz = -1; dz <= 1; ++dz)
      {
        if (dx == 0 && dy == 0 && dz == 0)
          continue;

        const int nz = gz + dz;
        if (nz >= -GRID_RANGE && nz <= GRID_RANGE)
        {
          neighbors.push_back(coordsToGridIndex(nx, ny, nz));
        }
      }
    }
  }
}

void OutlierRemoval::filter(const PointCloudXYZI::Ptr &input_cloud,
                            PointCloudXYZI::Ptr &output_cloud)
{
  if (!input_cloud || input_cloud->empty())
  {
    ROS_WARN("input point cloud is empty, skipping filtering");
    if (output_cloud)
      output_cloud->clear();
    return;
  }

  const size_t cloud_size = input_cloud->size();
  removed_points_count_ = 0;
  removed_ratio_ = 0.0;

  std::unordered_map<int64_t, std::vector<size_t>> grid_map;

  if (cloud_size > 10000)
  {
    grid_map.reserve(cloud_size / 4);
  }

  const auto &points = input_cloud->points;
  for (size_t i = 0; i < cloud_size; ++i)
  {
    const int64_t grid_idx = getGridIndex(points[i]);
    if (grid_idx != -1)
    {
      grid_map[grid_idx].push_back(i);
    }
  }

  std::vector<bool> keep_flags(cloud_size, false);
  std::vector<int64_t> neighbor_cache;
  neighbor_cache.reserve(26);

  for (const auto &grid_pair : grid_map)
  {
    const std::vector<size_t> &point_indices = grid_pair.second;

    const int point_count = static_cast<int>(point_indices.size());
    if (point_count < min_points_per_grid_)
    {
      continue;
    }

    getNeighborGrids(grid_pair.first, neighbor_cache);

    int neighbor_grids_with_points = 0;
    for (const int64_t neighbor_idx : neighbor_cache)
    {
      const auto it = grid_map.find(neighbor_idx);
      if (it != grid_map.end() &&
          static_cast<int>(it->second.size()) >= min_points_per_grid_)
      {
        ++neighbor_grids_with_points;
        if (neighbor_grids_with_points >= min_neighbor_grids_)
        {
          break;
        }
      }
    }

    if (neighbor_grids_with_points >= min_neighbor_grids_)
    {
      for (const size_t point_idx : point_indices)
      {
        keep_flags[point_idx] = true;
      }
    }
  }

  const size_t kept_points = std::count(keep_flags.begin(), keep_flags.end(), true);

  output_cloud->clear();
  output_cloud->reserve(kept_points);

  auto &output_points = output_cloud->points;
  for (size_t i = 0; i < cloud_size; ++i)
  {
    if (keep_flags[i])
    {
      output_points.push_back(points[i]);
    }
  }

  removed_points_count_ = cloud_size - kept_points;
  removed_ratio_ = static_cast<double>(removed_points_count_) / cloud_size;
}