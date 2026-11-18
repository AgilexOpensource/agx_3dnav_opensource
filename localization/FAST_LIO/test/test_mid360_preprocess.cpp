// Copyright 2026 AgileX Robotics
#include <cstring>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "preprocess.h"

namespace
{
// Match the driver's packed wire layout, including the unaligned double at 18.
sensor_msgs::msg::PointCloud2::UniquePtr scan(const std::vector<double> &offsets_ms)
{
  auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  msg->header.stamp = rclcpp::Time(1700000000000000000LL);
  msg->header.frame_id = "livox_frame";
  const char *names[] = {"x", "y", "z", "intensity", "tag", "line", "timestamp"};
  const unsigned offsets[] = {0, 4, 8, 12, 16, 17, 18};
  for (unsigned i = 0; i < 7; ++i)
  {
    sensor_msgs::msg::PointField field;
    field.name = names[i];
    field.offset = offsets[i];
    field.count = 1;
    field.datatype = i < 4 ? sensor_msgs::msg::PointField::FLOAT32 :
      (i == 6 ? sensor_msgs::msg::PointField::FLOAT64 : sensor_msgs::msg::PointField::UINT8);
    msg->fields.push_back(field);
  }
  msg->height = 1;
  msg->width = offsets_ms.size();
  msg->point_step = 26;
  msg->row_step = msg->point_step * msg->width;
  msg->data.resize(msg->row_step);
  for (std::size_t i = 0; i < offsets_ms.size(); ++i)
  {
    auto *data = msg->data.data() + i * msg->point_step;
    // Deliberately nonuniform azimuths: timestamps must be independent of angle.
    const float xyz_i[] = {1.f, i % 2 ? -1.f : 1.f, 0.5f, 42.f};
    std::memcpy(data, xyz_i, sizeof(xyz_i));
    data[17] = i % 4;
    const double timestamp = 1700000000000000000.0 + offsets_ms[i] * 1e6;
    std::memcpy(data + 18, &timestamp, sizeof(timestamp));
  }
  return msg;
}

Preprocess preprocessor(int stride = 1)
{
  Preprocess preprocess;
  preprocess.lidar_type = MID360;
  preprocess.time_unit = NS;
  preprocess.N_SCANS = 4;
  preprocess.point_filter_num = stride;
  return preprocess;
}
}  // namespace

TEST(Mid360Preprocess, UsesDriverTimestampsAndDecimatesWithoutLosingScanEnd)
{
  auto preprocess = preprocessor(2);
  auto msg = scan({0, 10, 20, 30, 40, 50, 60, 90});
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  preprocess.process(msg, output);
  ASSERT_EQ(output->size(), 5u);
  const float expected[] = {0, 20, 40, 60, 90};
  for (std::size_t i = 0; i < output->size(); ++i)
  {
    EXPECT_NEAR(output->points[i].curvature, expected[i], 0.001);
    EXPECT_FLOAT_EQ(output->points[i].intensity, 42.f);
  }
}

TEST(Mid360Preprocess, SortsPacketTimesForScanEndAndSkipsInvalidPoints)
{
  auto preprocess = preprocessor();
  auto msg = scan({90, 0, 30, -1, 50, 70});
  msg->data[4 * 26 + 17] = 255;  // Invalid laser line must never index an array.
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(msg->data.data() + 5 * 26, &nan, sizeof(nan));
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  preprocess.process(msg, output);
  ASSERT_EQ(output->size(), 3u);
  EXPECT_NEAR(output->front().curvature, 0, 0.001);
  EXPECT_NEAR(output->points[1].curvature, 30, 0.001);
  EXPECT_NEAR(output->back().curvature, 90, 0.001);
}

TEST(Mid360Preprocess, RejectsCloudsWithoutDriverTimestamps)
{
  auto preprocess = preprocessor();
  auto msg = scan({0, 90});
  msg->fields.pop_back();
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  preprocess.process(msg, output);
  EXPECT_TRUE(output->empty());
}

TEST(Mid360Preprocess, HandlesEmptyCloudAndInvalidStride)
{
  auto preprocess = preprocessor(0);
  auto msg = scan({});
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  preprocess.process(msg, output);
  EXPECT_TRUE(output->empty());
  msg = scan({0, 90});
  preprocess.process(msg, output);
  ASSERT_EQ(output->size(), 2u);
  EXPECT_NEAR(output->back().curvature, 90, 0.001);
}
