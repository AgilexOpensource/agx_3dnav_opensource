// Copyright 2026 AgileX Robotics
#include <future>
#include <stdexcept>
#include <gtest/gtest.h>
#include <pcl/point_types.h>
#include "async_voxel_map.hpp"

using Map = fast_lio::AsyncVoxelMap<pcl::PointXYZI>;
using Cloud = Map::Cloud;

static Cloud scan(float x)
{
  Cloud cloud;
  pcl::PointXYZI point;
  point.x = x;
  point.y = point.z = 0;
  point.intensity = 42;
  cloud.push_back(point);
  return cloud;
}

TEST(AsyncVoxelMap, SlowMapIoDoesNotBlockOrDiscardIncomingFrames)
{
  Map map;
  map.setVoxelSize(1.0);
  map.insert(scan(0));
  std::promise<void> entered, resume;
  auto resume_future = resume.get_future().share();
  auto saved = map.withCloud([&](const Cloud &cloud) {
    entered.set_value();
    resume_future.wait();
    return cloud.size();
  });
  if (entered.get_future().wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
    resume.set_value();
    FAIL() << "Map worker did not start";
  }
  for (int i = 1; i <= 100; ++i) map.insert(scan(i * 2));
  resume.set_value();
  EXPECT_EQ(saved.get(), 1u);
  EXPECT_EQ(map.withCloud([](const Cloud &cloud) { return cloud.size(); }).get(), 101u);
}

TEST(AsyncVoxelMap, OwnsInputCloudsWhileWorkerIsBusy)
{
  Map map;
  map.setVoxelSize(1.0);
  Cloud input = scan(1);
  map.insert(input);
  input[0].x = 100;
  const auto first = map.withCloud([](const Cloud &cloud) { return cloud[0].x; }).get();
  EXPECT_FLOAT_EQ(first, 1.0f);
}

TEST(AsyncVoxelMap, FlushesAcceptedFramesOnDestruction)
{
  std::promise<std::size_t> result;
  auto future = result.get_future();
  {
    Map map;
    map.setVoxelSize(1.0);
    for (int i = 0; i < 100; ++i) map.insert(scan(i * 2));
    map.withCloud([&result](const Cloud &cloud) { result.set_value(cloud.size()); });
  }
  EXPECT_EQ(future.get(), 100u);
}

TEST(AsyncVoxelMap, PropagatesIoErrorsAndKeepsProcessing)
{
  Map map;
  auto failure = map.withCloud([](const Cloud &) { throw std::runtime_error("disk failure"); });
  EXPECT_THROW(failure.get(), std::runtime_error);
  map.insert(scan(1));
  EXPECT_EQ(map.withCloud([](const Cloud &cloud) { return cloud.size(); }).get(), 1u);
}
