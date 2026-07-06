#include "yhs_pointcloud_preprocessor/outlier_remover.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

#include <sensor_msgs/PointField.h>

#ifdef YHS_USE_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

namespace yhs_pointcloud_preprocessor {
namespace {

struct PointRecord {
  float x;
  float y;
  float z;
  std::size_t source_index;
  int32_t cx;
  int32_t cy;
  int32_t cz;
};

struct GridKey {
  int32_t x;
  int32_t y;
  int32_t z;

  bool operator==(const GridKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct GridKeyHash {
  std::size_t operator()(const GridKey & key) const
  {
    const uint64_t x = static_cast<uint32_t>(key.x);
    const uint64_t y = static_cast<uint32_t>(key.y);
    const uint64_t z = static_cast<uint32_t>(key.z);
    uint64_t h = x * 73856093u;
    h ^= y * 19349663u;
    h ^= z * 83492791u;
    return static_cast<std::size_t>(h);
  }
};

struct CellState {
  int head{-1};
  uint16_t count{0};
};

constexpr int kRadiusNeighborOffsets[27][3] = {
  {0, 0, 0},
  {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
  {1, 1, 0}, {1, -1, 0}, {-1, 1, 0}, {-1, -1, 0},
  {1, 0, 1}, {1, 0, -1}, {-1, 0, 1}, {-1, 0, -1},
  {0, 1, 1}, {0, 1, -1}, {0, -1, 1}, {0, -1, -1},
  {1, 1, 1}, {1, 1, -1}, {1, -1, 1}, {1, -1, -1},
  {-1, 1, 1}, {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1}
};

inline int32_t toCell(float value, double inv_cell_size)
{
  return static_cast<int32_t>(std::floor(static_cast<double>(value) * inv_cell_size));
}

inline float squaredDistance(const PointRecord & a, const PointRecord & b)
{
  const float dx = a.x - b.x;
  const float dy = a.y - b.y;
  const float dz = a.z - b.z;
  return dx * dx + dy * dy + dz * dz;
}

inline bool hasEnoughRadiusNeighbors(const PointRecord & point,
                                     std::size_t point_index,
                                     const std::vector<PointRecord> & points,
                                     const std::unordered_map<GridKey, CellState, GridKeyHash> & grid,
                                     const std::vector<int> & next_index,
                                     float radius_sq,
                                     int min_neighbors)
{
  int neighbor_count = 0;

  for (const auto & offset : kRadiusNeighborOffsets) {
    const GridKey key{point.cx + offset[0], point.cy + offset[1], point.cz + offset[2]};
    const auto cell_it = grid.find(key);
    if (cell_it == grid.end()) {
      continue;
    }

    for (int other_index = cell_it->second.head; other_index >= 0; other_index = next_index[other_index]) {
      if (static_cast<std::size_t>(other_index) == point_index) {
        continue;
      }
      if (squaredDistance(point, points[static_cast<std::size_t>(other_index)]) <= radius_sq) {
        ++neighbor_count;
        if (neighbor_count >= min_neighbors) {
          return true;
        }
      }
    }
  }

  return false;
}

inline bool hasEnoughNeighborGrids(const GridKey & center,
                                   const std::unordered_map<GridKey, CellState, GridKeyHash> & grid,
                                   int min_neighbor_grids,
                                   int min_points_per_grid)
{
  int neighbor_grids = 0;
  for (int dx = -1; dx <= 1 && neighbor_grids < min_neighbor_grids; ++dx) {
    for (int dy = -1; dy <= 1 && neighbor_grids < min_neighbor_grids; ++dy) {
      for (int dz = -1; dz <= 1 && neighbor_grids < min_neighbor_grids; ++dz) {
        if (dx == 0 && dy == 0 && dz == 0) {
          continue;
        }

        const GridKey key{center.x + dx, center.y + dy, center.z + dz};
        const auto neighbor_it = grid.find(key);
        if (neighbor_it != grid.end() && neighbor_it->second.count >= min_points_per_grid) {
          ++neighbor_grids;
        }
      }
    }
  }

  return neighbor_grids >= min_neighbor_grids;
}

inline void keepCellPoints(const CellState & cell,
                           const std::vector<PointRecord> & points,
                           const std::vector<int> & next_index,
                           std::vector<uint8_t> & keep_source)
{
  for (int point_index = cell.head; point_index >= 0; point_index = next_index[point_index]) {
    keep_source[points[static_cast<std::size_t>(point_index)].source_index] = 1;
  }
}

void buildGrid(const std::vector<PointRecord> & points,
               std::unordered_map<GridKey, CellState, GridKeyHash> & grid,
               std::vector<int> & next_index)
{
  grid.clear();
  if (grid.bucket_count() < points.size() * 2) {
    grid.reserve(points.size() * 2);
  }
  next_index.assign(points.size(), -1);

  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & point = points[i];
    const GridKey key{point.cx, point.cy, point.cz};
    CellState & cell = grid[key];
    next_index[i] = cell.head;
    cell.head = static_cast<int>(i);
    if (cell.count < std::numeric_limits<uint16_t>::max()) {
      ++cell.count;
    }
  }
}

void filterRadiusMode(const std::vector<PointRecord> & points,
                      std::vector<uint8_t> & keep_source,
                      std::unordered_map<GridKey, CellState, GridKeyHash> & grid,
                      std::vector<int> & next_index,
                      double search_radius,
                      int min_neighbors,
                      bool use_tbb,
                      int tbb_min_points)
{
  if (min_neighbors == 0) {
    for (const auto & point : points) {
      keep_source[point.source_index] = 1;
    }
    return;
  }

  buildGrid(points, grid, next_index);

  const float radius_sq = static_cast<float>(search_radius * search_radius);

#ifdef YHS_USE_TBB
  if (use_tbb && points.size() >= static_cast<std::size_t>(std::max(1, tbb_min_points))) {
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, points.size(), 256),
      [&](const tbb::blocked_range<std::size_t> & range) {
        for (std::size_t i = range.begin(); i < range.end(); ++i) {
          const auto & point = points[i];
          keep_source[point.source_index] =
            hasEnoughRadiusNeighbors(point, i, points, grid, next_index, radius_sq, min_neighbors) ? 1 : 0;
        }
      });
    return;
  }
#else
  (void)use_tbb;
  (void)tbb_min_points;
#endif

  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & point = points[i];
    keep_source[point.source_index] =
      hasEnoughRadiusNeighbors(point, i, points, grid, next_index, radius_sq, min_neighbors) ? 1 : 0;
  }
}

void filterGridMode(const std::vector<PointRecord> & points,
                    std::vector<uint8_t> & keep_source,
                    std::unordered_map<GridKey, CellState, GridKeyHash> & grid,
                    std::vector<int> & next_index,
                    int min_neighbor_grids,
                    int min_points_per_grid,
                    bool use_tbb,
                    int tbb_min_points)
{
  buildGrid(points, grid, next_index);

#ifdef YHS_USE_TBB
  if (use_tbb && points.size() >= static_cast<std::size_t>(std::max(1, tbb_min_points)) && grid.size() >= 64) {
    using GridEntry = std::unordered_map<GridKey, CellState, GridKeyHash>::value_type;
    std::vector<const GridEntry *> grid_entries;
    grid_entries.reserve(grid.size());
    for (const auto & grid_pair : grid) {
      grid_entries.push_back(&grid_pair);
    }

    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, grid_entries.size(), 64),
      [&](const tbb::blocked_range<std::size_t> & range) {
        for (std::size_t i = range.begin(); i < range.end(); ++i) {
          const auto & grid_pair = *grid_entries[i];
          const CellState & cell = grid_pair.second;
          if (cell.count < min_points_per_grid) {
            continue;
          }
          if (hasEnoughNeighborGrids(grid_pair.first, grid, min_neighbor_grids, min_points_per_grid)) {
            keepCellPoints(cell, points, next_index, keep_source);
          }
        }
      });
    return;
  }
#else
  (void)use_tbb;
  (void)tbb_min_points;
#endif

  for (const auto & grid_pair : grid) {
    const CellState & cell = grid_pair.second;
    if (cell.count < min_points_per_grid) {
      continue;
    }

    if (!hasEnoughNeighborGrids(grid_pair.first, grid, min_neighbor_grids, min_points_per_grid)) {
      continue;
    }

    keepCellPoints(cell, points, next_index, keep_source);
  }
}

void copyCloudMetadata(const sensor_msgs::PointCloud2 & input, sensor_msgs::PointCloud2 & output)
{
  output.header = input.header;
  output.fields = input.fields;
  output.is_bigendian = input.is_bigendian;
  output.point_step = input.point_step;
  output.is_dense = false;
}

void compactKeptRangesFromInput(const sensor_msgs::PointCloud2 & input,
                                const std::vector<uint8_t> & keep_source,
                                std::size_t point_count,
                                std::size_t point_step,
                                sensor_msgs::PointCloud2 & output)
{
  const uint8_t * input_data = input.data.data();
  uint8_t * output_data = output.data.data();
  std::size_t read_index = 0;
  std::size_t write_index = 0;

  while (read_index < point_count) {
    while (read_index < point_count && !keep_source[read_index]) {
      ++read_index;
    }

    const std::size_t run_begin = read_index;
    while (read_index < point_count && keep_source[read_index]) {
      ++read_index;
    }

    const std::size_t run_count = read_index - run_begin;
    if (run_count == 0) {
      continue;
    }

    std::memmove(output_data + write_index * point_step,
                 input_data + run_begin * point_step,
                 run_count * point_step);
    write_index += run_count;
  }
}

}  // namespace

OutlierRemover::OutlierRemover(ros::NodeHandle & nh, ros::NodeHandle & pnh)
: nh_(nh), pnh_(pnh)
{
  pnh_.param("mode", mode_, std::string("radius"));
  pnh_.param("search_radius", search_radius_, 0.35);
  pnh_.param("min_neighbors", min_neighbors_, 3);
  pnh_.param("grid_size", grid_size_, search_radius_);
  pnh_.param("min_neighbor_grids", min_neighbor_grids_, 1);
  pnh_.param("min_points_per_grid", min_points_per_grid_, 1);
  pnh_.param("remove_non_finite", remove_non_finite_, true);
  pnh_.param("use_tbb", use_tbb_, true);
  pnh_.param("tbb_min_points", tbb_min_points_, 8000);
  pnh_.param("min_filter_range", min_filter_range_, 0.0);
  pnh_.param("max_filter_range", max_filter_range_, 0.0);
  pnh_.param("filter_min_x", filter_min_x_, -std::numeric_limits<double>::infinity());
  pnh_.param("filter_max_x", filter_max_x_, std::numeric_limits<double>::infinity());
  pnh_.param("filter_min_y", filter_min_y_, -std::numeric_limits<double>::infinity());
  pnh_.param("filter_max_y", filter_max_y_, std::numeric_limits<double>::infinity());
  pnh_.param("filter_min_z", filter_min_z_, -std::numeric_limits<double>::infinity());
  pnh_.param("filter_max_z", filter_max_z_, std::numeric_limits<double>::infinity());

  std::transform(mode_.begin(), mode_.end(), mode_.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (mode_ != "radius" && mode_ != "grid") {
    ROS_WARN("outlier_remover mode must be 'radius' or 'grid', reset to 'radius'.");
    mode_ = "radius";
  }

  if (search_radius_ <= 0.0) {
    ROS_WARN("outlier_remover search_radius must be positive, reset to 0.35.");
    search_radius_ = 0.35;
  }
  if (min_neighbors_ < 0) {
    ROS_WARN("outlier_remover min_neighbors must be non-negative, reset to 3.");
    min_neighbors_ = 3;
  }
  if (grid_size_ <= 0.0) {
    ROS_WARN("outlier_remover grid_size must be positive, reset to search_radius.");
    grid_size_ = search_radius_;
  }
  if (min_neighbor_grids_ < 0) {
    ROS_WARN("outlier_remover min_neighbor_grids must be non-negative, reset to 1.");
    min_neighbor_grids_ = 1;
  }
  if (min_points_per_grid_ < 1) {
    ROS_WARN("outlier_remover min_points_per_grid must be positive, reset to 1.");
    min_points_per_grid_ = 1;
  }
  if (tbb_min_points_ < 1) {
    ROS_WARN("outlier_remover tbb_min_points must be positive, reset to 8000.");
    tbb_min_points_ = 8000;
  }
#ifndef YHS_USE_TBB
  if (use_tbb_) {
    ROS_WARN("outlier_remover use_tbb is true, but this package was built without TBB. Disable TBB.");
    use_tbb_ = false;
  }
#endif
  if (min_filter_range_ < 0.0) {
    ROS_WARN("outlier_remover min_filter_range must be non-negative, reset to 0.0.");
    min_filter_range_ = 0.0;
  }
  if (max_filter_range_ < 0.0) {
    ROS_WARN("outlier_remover max_filter_range must be non-negative, reset to 0.0.");
    max_filter_range_ = 0.0;
  }
  if (min_filter_range_ > 0.0 && max_filter_range_ > 0.0 && min_filter_range_ > max_filter_range_) {
    ROS_WARN("outlier_remover min_filter_range is greater than max_filter_range, swap them.");
    std::swap(min_filter_range_, max_filter_range_);
  }
  if (filter_min_x_ > filter_max_x_) {
    ROS_WARN("outlier_remover filter_min_x is greater than filter_max_x, swap them.");
    std::swap(filter_min_x_, filter_max_x_);
  }
  if (filter_min_y_ > filter_max_y_) {
    ROS_WARN("outlier_remover filter_min_y is greater than filter_max_y, swap them.");
    std::swap(filter_min_y_, filter_max_y_);
  }
  if (filter_min_z_ > filter_max_z_) {
    ROS_WARN("outlier_remover filter_min_z is greater than filter_max_z, swap them.");
    std::swap(filter_min_z_, filter_max_z_);
  }
}

bool OutlierRemover::filterPointCloud(const sensor_msgs::PointCloud2 & input, sensor_msgs::PointCloud2 & output)
{
  FieldOffsets offsets;
  if (!findXyzFields(input, offsets)) {
    ROS_ERROR_THROTTLE(1.0, "Outlier remover requires FLOAT32 x, y, z fields.");
    return false;
  }

  const std::size_t point_count = static_cast<std::size_t>(input.width) * static_cast<std::size_t>(input.height);
  const std::size_t point_step = static_cast<std::size_t>(input.point_step);
  if (point_count == 0 || input.data.empty()) {
    output = input;
    return true;
  }

  thread_local std::vector<PointRecord> points;
  thread_local std::vector<uint8_t> keep_source;
  thread_local std::vector<int> next_index;
  thread_local std::unordered_map<GridKey, CellState, GridKeyHash> grid;

  points.clear();
  if (points.capacity() < point_count) {
    points.reserve(point_count);
  }
  keep_source.assign(point_count, 0);

  const uint8_t * input_data = input.data.data();
  const double cell_size = (mode_ == "grid") ? grid_size_ : search_radius_;
  const double inv_cell_size = 1.0 / cell_size;
  const double min_filter_range_sq = min_filter_range_ * min_filter_range_;
  const double max_filter_range_sq = max_filter_range_ * max_filter_range_;
  const bool has_min_filter_range = min_filter_range_ > 0.0;
  const bool has_max_filter_range = max_filter_range_ > 0.0;
  for (std::size_t i = 0; i < point_count; ++i) {
    const uint8_t * point_ptr = input_data + i * point_step;
    const float x = readField<float>(point_ptr, offsets.x);
    const float y = readField<float>(point_ptr, offsets.y);
    const float z = readField<float>(point_ptr, offsets.z);

    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      keep_source[i] = remove_non_finite_ ? 0 : 1;
      continue;
    }

    const bool outside_roi = x < filter_min_x_ || x > filter_max_x_ ||
                             y < filter_min_y_ || y > filter_max_y_ ||
                             z < filter_min_z_ || z > filter_max_z_;
    const double range_sq = static_cast<double>(x) * static_cast<double>(x) +
                            static_cast<double>(y) * static_cast<double>(y) +
                            static_cast<double>(z) * static_cast<double>(z);
    const bool outside_range =
      (has_min_filter_range && range_sq < min_filter_range_sq) ||
      (has_max_filter_range && range_sq > max_filter_range_sq);
    if (outside_roi || outside_range) {
      keep_source[i] = 1;
      continue;
    }

    points.push_back({x, y, z, i, toCell(x, inv_cell_size), toCell(y, inv_cell_size), toCell(z, inv_cell_size)});
  }

  if (!points.empty()) {
    if (mode_ == "grid") {
      filterGridMode(points, keep_source, grid, next_index, min_neighbor_grids_, min_points_per_grid_,
                     use_tbb_, tbb_min_points_);
    } else {
      filterRadiusMode(points, keep_source, grid, next_index, search_radius_, min_neighbors_,
                       use_tbb_, tbb_min_points_);
    }
  }

  std::size_t valid_count = 0;
  for (std::size_t i = 0; i < point_count; ++i) {
    if (keep_source[i]) {
      ++valid_count;
    }
  }
  const std::size_t removed_count = point_count - valid_count;

  if (valid_count == point_count) {
    output = input;
  } else {
    const bool sparse_removal = removed_count * 20 < point_count;
    if (sparse_removal) {
      output = input;
      compactKeptRangesFromInput(output, keep_source, point_count, point_step, output);
    } else {
      copyCloudMetadata(input, output);
      output.data.resize(valid_count * point_step);
      compactKeptRangesFromInput(input, keep_source, point_count, point_step, output);
    }

    output.data.resize(valid_count * point_step);
    output.width = static_cast<uint32_t>(valid_count);
    output.height = 1;
    output.row_step = output.point_step * output.width;
    output.is_dense = false;
  }

  ROS_INFO_STREAM_THROTTLE(1.0, "outlier_remover summary: mode=" << mode_
                           << " use_tbb=" << (use_tbb_ ? "true" : "false")
                           << " input_points=" << point_count
                           << " filtered_points=" << points.size()
                           << " output_points=" << valid_count
                           << " removed_points=" << removed_count);
  return true;
}

bool OutlierRemover::findXyzFields(const sensor_msgs::PointCloud2 & cloud, FieldOffsets & offsets)
{
  for (const auto & field : cloud.fields) {
    if (field.name == "x" && field.datatype == sensor_msgs::PointField::FLOAT32) {
      offsets.x = static_cast<int>(field.offset);
    } else if (field.name == "y" && field.datatype == sensor_msgs::PointField::FLOAT32) {
      offsets.y = static_cast<int>(field.offset);
    } else if (field.name == "z" && field.datatype == sensor_msgs::PointField::FLOAT32) {
      offsets.z = static_cast<int>(field.offset);
    }
  }

  return offsets.x >= 0 && offsets.y >= 0 && offsets.z >= 0;
}

}  // namespace yhs_pointcloud_preprocessor
