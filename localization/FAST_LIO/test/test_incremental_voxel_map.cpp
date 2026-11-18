// Copyright 2026 AgileX Robotics
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <pcl/point_types.h>

#include "incremental_voxel_map.hpp"

using Cloud = pcl::PointCloud<pcl::PointXYZI>;
using Map = fast_lio::IncrementalVoxelMap<pcl::PointXYZI>;

static pcl::PointXYZI point(float x, float y, float z, float intensity)
{
  pcl::PointXYZI p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = intensity;
  return p;
}

TEST(IncrementalVoxelMap, KeepsPointWeightedCentroidsAcrossFrames)
{
  Map map(1.0);
  Cloud first;
  first.push_back(point(0.1, 0.2, 0.3, 10));
  first.push_back(point(0.3, 0.4, 0.5, 20));
  map.insert(first);
  Cloud second;
  second.push_back(point(0.8, 0.9, 0.7, 60));
  map.insert(second);
  ASSERT_EQ(map.cloud().size(), 1u);
  EXPECT_NEAR(map.cloud()[0].x, 0.4, 1e-6);
  EXPECT_NEAR(map.cloud()[0].y, 0.5, 1e-6);
  EXPECT_NEAR(map.cloud()[0].z, 0.5, 1e-6);
  EXPECT_NEAR(map.cloud()[0].intensity, 30.0, 1e-6);
}

TEST(IncrementalVoxelMap, SeparatesNegativeCoordinatesAndVoxelBoundaries)
{
  Map map(1.0);
  Cloud scan;
  scan.push_back(point(-0.1, 0, 0, 1));
  scan.push_back(point(-1.0, 0, 0, 3));
  scan.push_back(point(0.0, 0, 0, 2));
  scan.push_back(point(1.0, 0, 0, 4));
  scan.push_back(point(0.0, 1, 0, 5));
  scan.push_back(point(0.0, 0, 1, 6));
  map.insert(scan);
  ASSERT_EQ(map.cloud().size(), 5u);
  EXPECT_NEAR(map.cloud()[0].x, -0.55, 1e-6);
}

TEST(IncrementalVoxelMap, RepeatedScansDoNotGrowMap)
{
  Map map(0.25);
  Cloud scan;
  for (int i = 0; i < 10000; ++i)
    scan.push_back(point(i * 0.25f, 1, 2, 3));
  for (int i = 0; i < 100; ++i)
    map.insert(scan);
  EXPECT_EQ(map.cloud().size(), scan.size());
}

TEST(IncrementalVoxelMap, IgnoresInvalidAndUnrepresentablePoints)
{
  Map map;
  Cloud scan;
  scan.push_back(point(std::numeric_limits<float>::quiet_NaN(), 0, 0, 1));
  scan.push_back(point(0, std::numeric_limits<float>::infinity(), 0, 1));
  scan.push_back(point(std::numeric_limits<float>::max(), 0, 0, 1));
  scan.push_back(point(0, 0, 0, std::numeric_limits<float>::infinity()));
  scan.push_back(point(1, 2, 3, 4));
  map.insert(scan);
  ASSERT_EQ(map.cloud().size(), 1u);
  EXPECT_FLOAT_EQ(map.cloud()[0].x, 1.0f);
}

TEST(IncrementalVoxelMap, RejectsInvalidSizeAndChangingAnExistingMap)
{
  EXPECT_THROW(Map(0), std::invalid_argument);
  EXPECT_THROW(Map(-1), std::invalid_argument);
  EXPECT_THROW(Map(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
  Map map;
  map.setVoxelSize(1.0);
  Cloud scan;
  scan.push_back(point(0, 0, 0, 0));
  map.insert(scan);
  EXPECT_THROW(map.setVoxelSize(0.5), std::logic_error);
}
