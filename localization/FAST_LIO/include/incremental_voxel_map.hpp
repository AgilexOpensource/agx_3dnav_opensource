// Copyright 2026 AgileX Robotics
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <unordered_map>

#include <pcl/point_cloud.h>

namespace fast_lio
{

// One centroid per occupied voxel. Each insert visits only the incoming scan;
// it never sorts or filters the entire saved map on the odometry thread.
template <typename PointT>
class IncrementalVoxelMap
{
public:
  explicit IncrementalVoxelMap(double voxel_size = 0.2)
  {
    setVoxelSize(voxel_size);
  }

  void setVoxelSize(double voxel_size)
  {
    if (!std::isfinite(voxel_size) || voxel_size <= 0.0)
      throw std::invalid_argument("voxel size must be finite and positive");
    if (!cloud_.empty())
      throw std::logic_error("cannot change voxel size after inserting points");
    voxel_size_ = voxel_size;
  }

  void insert(const pcl::PointCloud<PointT> &scan)
  {
    for (const auto &point : scan)
    {
      Key key;
      if (!coordinate(point.x, key.x) || !coordinate(point.y, key.y) ||
          !coordinate(point.z, key.z) || !std::isfinite(point.intensity))
        continue;

      auto found = voxels_.find(key);
      if (found == voxels_.end())
      {
        found = voxels_.emplace(key, Cell{cloud_.size(), 0, 0, 0, 0, 0}).first;
        cloud_.push_back(point);
      }
      auto &cell = found->second;

      cell.x += point.x;
      cell.y += point.y;
      cell.z += point.z;
      cell.intensity += point.intensity;
      ++cell.count;
      auto &centroid = cloud_[cell.index];
      centroid.x = cell.x / cell.count;
      centroid.y = cell.y / cell.count;
      centroid.z = cell.z / cell.count;
      centroid.intensity = cell.intensity / cell.count;
    }
  }

  const pcl::PointCloud<PointT> &cloud() const { return cloud_; }

private:
  struct Key
  {
    std::int64_t x, y, z;
    bool operator==(const Key &other) const
    {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct KeyHash
  {
    std::size_t operator()(const Key &key) const
    {
      std::size_t seed = std::hash<std::int64_t>{}(key.x);
      for (auto value : {key.y, key.z})
        seed ^= std::hash<std::int64_t>{}(value) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
      return seed;
    }
  };

  struct Cell
  {
    std::size_t index;
    std::uint64_t count;
    double x, y, z, intensity;
  };

  bool coordinate(double value, std::int64_t &index) const
  {
    const double voxel = std::floor(value / voxel_size_);
    // Strict upper bound avoids undefined conversion at the rounded INT64_MAX.
    constexpr double int64_limit = 9223372036854775808.0;
    if (!std::isfinite(voxel) || voxel < -int64_limit || voxel >= int64_limit)
      return false;
    index = static_cast<std::int64_t>(voxel);
    return true;
  }

  double voxel_size_;
  pcl::PointCloud<PointT> cloud_;
  std::unordered_map<Key, Cell, KeyHash> voxels_;
};

}  // namespace fast_lio
