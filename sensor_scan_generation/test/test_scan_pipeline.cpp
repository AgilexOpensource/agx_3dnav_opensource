// Copyright 2026 AgileX Robotics
#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "sensor_scan_generation/sensor_scan_generation.hpp"

using namespace std::chrono_literals;

class ScanPipeline : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    observer_ = std::make_shared<rclcpp::Node>("scan_pipeline_test");
    cloud_pub_ = observer_->create_publisher<sensor_msgs::msg::PointCloud2>("/test_input_cloud", 20);
    odom_pub_ = observer_->create_publisher<nav_msgs::msg::Odometry>("/test_input_odom", 20);
    cloud_sub_ = observer_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/test_output_cloud", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { clouds_.push_back(*msg); });
    odom_sub_ = observer_->create_subscription<nav_msgs::msg::Odometry>(
      "/test_output_odom", 20,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { odometry_.push_back(*msg); });
    tf_sub_ = observer_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/test_output_tf", 20,
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
        for (const auto &tf : msg->transforms) transforms_.push_back(tf);
      });
    executor_.add_node(observer_);
    static_br_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(observer_);
    tf2::Quaternion q;
    q.setRPY(0, 0, 0.1);
    origin_ = tf2::Transform(q, tf2::Vector3(0.2, 0.0, 0.105));
    const tf2::Transform footprint_to_base(tf2::Quaternion::getIdentity(), tf2::Vector3(0, 0, 0.1));
    lidar_to_footprint_ = (footprint_to_base * origin_).inverse();
    geometry_msgs::msg::TransformStamped base, lidar;
    base.header.frame_id = "base_footprint";
    base.child_frame_id = "base_link";
    base.transform = tf2::toMsg(footprint_to_base);
    lidar.header.frame_id = "base_link";
    lidar.child_frame_id = "livox_frame";
    lidar.transform = tf2::toMsg(origin_);
    static_br_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{base, lidar});
  }

  void TearDown() override
  {
    if (generator_) executor_.remove_node(generator_);
    executor_.remove_node(observer_);
    generator_.reset();
    observer_.reset();
  }

  void start(bool direct = true, bool in_process = false, bool publish_scan = false)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_fastlio_input", direct),
      rclcpp::Parameter("in_process_input", in_process),
      rclcpp::Parameter("publish_scan", publish_scan)});
    options.arguments({"--ros-args",
      "-r", "/Odometry:=/test_input_odom", "-r", "/registered_odometry:=/test_input_odom",
      "-r", "/cloud_registered:=/test_input_cloud", "-r", "/registered_scan:=/test_input_cloud",
      "-r", "/lidar_frame_pcd:=/test_output_cloud", "-r", "/odom:=/test_output_odom",
      "-r", "/tf:=/test_output_tf", "-r", "/scan:=/test_output_scan"});
    generator_ = std::make_shared<sensor_scan_generation::SensorScanGeneration>(options);
    executor_.add_node(generator_);
    ASSERT_TRUE(wait([this, in_process] {
      return (in_process ||
             (odom_pub_->get_subscription_count() > 0 && cloud_pub_->get_subscription_count() > 0)) &&
             cloud_sub_->get_publisher_count() > 0 && odom_sub_->get_publisher_count() > 0;
    }));
    // Give the transient static transforms time to reach the listener thread.
    wait([] { return false; }, 100ms);
  }

  bool wait(const std::function<bool()> &ready, std::chrono::milliseconds timeout = 3000ms)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      if (ready()) return true;
      std::this_thread::sleep_for(2ms);
    }
    return ready();
  }

  nav_msgs::msg::Odometry sourceOdom(const rclcpp::Time &stamp)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "camera_init";
    tf2::Quaternion q;
    q.setRPY(0.04, -0.08, 0.4);
    pose_ = tf2::Transform(q, tf2::Vector3(1, -2, 0.5));
    tf2::toMsg(pose_, msg.pose.pose);
    return msg;
  }

  sensor_msgs::msg::PointCloud2 sourceCloud(const rclcpp::Time &stamp)
  {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    for (int i = 0; i < 4096; ++i) {
      pcl::PointXYZI p;
      p.x = i * 0.001f + 1;
      p.y = (i % 17) * 0.1f - 2;
      p.z = (i % 13) * 0.1f;
      p.intensity = i % 255;
      cloud.push_back(p);
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = stamp;
    msg.header.frame_id = "camera_init";
    return msg;
  }

  void expectSameCloud(const sensor_msgs::msg::PointCloud2 &expected)
  {
    ASSERT_FALSE(clouds_.empty());
    const auto &actual = clouds_.back();
    EXPECT_EQ(actual.header.stamp, expected.header.stamp);
    EXPECT_EQ(actual.header.frame_id, "livox_frame");
    EXPECT_EQ(actual.width * actual.height, expected.width * expected.height);
    EXPECT_EQ(actual.point_step, expected.point_step);
    pcl::PointCloud<pcl::PointXYZI> a, b;
    pcl::fromROSMsg(actual, a);
    pcl::fromROSMsg(expected, b);
    ASSERT_EQ(a.size(), b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
      EXPECT_NEAR(a[i].x, b[i].x, 2e-6);
      EXPECT_NEAR(a[i].y, b[i].y, 2e-6);
      EXPECT_NEAR(a[i].z, b[i].z, 2e-6);
      EXPECT_FLOAT_EQ(a[i].intensity, b[i].intensity);
    }
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Node::SharedPtr observer_;
  std::shared_ptr<sensor_scan_generation::SensorScanGeneration> generator_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_br_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  std::vector<sensor_msgs::msg::PointCloud2> clouds_;
  std::vector<nav_msgs::msg::Odometry> odometry_;
  std::vector<geometry_msgs::msg::TransformStamped> transforms_;
  tf2::Transform origin_, lidar_to_footprint_, pose_;
};

TEST_F(ScanPipeline, PublishesOdometryAndTfWithoutAnyPointCloud)
{
  start();
  const auto msg = sourceOdom(observer_->now());
  odom_pub_->publish(msg);
  ASSERT_TRUE(wait([this] { return !odometry_.empty() && !transforms_.empty(); }));
  EXPECT_TRUE(clouds_.empty());
  EXPECT_EQ(transforms_.back().header.stamp, msg.header.stamp);
  EXPECT_EQ(transforms_.back().header.frame_id, "odom");
  const auto expected = origin_ * pose_ * lidar_to_footprint_;
  EXPECT_NEAR(odometry_.back().pose.pose.position.x, expected.getOrigin().x(), 1e-9);
  EXPECT_NEAR(odometry_.back().pose.pose.position.y, expected.getOrigin().y(), 1e-9);
}

TEST_F(ScanPipeline, DirectInputKeepsEveryPointAndMatchesLegacyTransforms)
{
  start();
  const auto stamp = observer_->now();
  const auto odom = sourceOdom(stamp);
  const auto cloud = sourceCloud(stamp);
  sensor_msgs::msg::PointCloud2 registered, expected;
  pcl_ros::transformPointCloud("odom", origin_, cloud, registered);
  pcl_ros::transformPointCloud("livox_frame", (origin_ * pose_).inverse(), registered, expected);
  odom_pub_->publish(odom);
  cloud_pub_->publish(cloud);
  ASSERT_TRUE(wait([this] { return !clouds_.empty(); }));
  expectSameCloud(expected);
}

TEST_F(ScanPipeline, WaitsForExactCloudPoseButKeepsTfMoving)
{
  start();
  const auto first = observer_->now();
  const auto second = first + rclcpp::Duration::from_seconds(0.1);
  odom_pub_->publish(sourceOdom(first));
  cloud_pub_->publish(sourceCloud(second));
  ASSERT_TRUE(wait([this] { return !odometry_.empty(); }));
  wait([] { return false; }, 50ms);
  EXPECT_TRUE(clouds_.empty());
  odom_pub_->publish(sourceOdom(second));
  ASSERT_TRUE(wait([this] { return !clouds_.empty() && odometry_.size() >= 2; }));
  EXPECT_EQ(clouds_.back().header.stamp, second);
}

TEST_F(ScanPipeline, LegacyRegisteredInputRemainsCompatible)
{
  start(false);
  const auto stamp = observer_->now();
  auto odom = sourceOdom(stamp);
  tf2::toMsg(origin_ * pose_, odom.pose.pose);
  odom.header.frame_id = "odom";
  const auto cloud = sourceCloud(stamp);
  sensor_msgs::msg::PointCloud2 registered, expected;
  pcl_ros::transformPointCloud("odom", origin_, cloud, registered);
  pcl_ros::transformPointCloud("livox_frame", (origin_ * pose_).inverse(), registered, expected);
  odom_pub_->publish(odom);
  cloud_pub_->publish(registered);
  ASSERT_TRUE(wait([this] { return !clouds_.empty(); }));
  expectSameCloud(expected);
}

TEST_F(ScanPipeline, InProcessPathProjectsEveryPointWithoutDdsInputs)
{
  std::vector<sensor_msgs::msg::LaserScan> scans;
  const auto scan_sub = observer_->create_subscription<sensor_msgs::msg::LaserScan>(
    "/test_output_scan", rclcpp::SensorDataQoS(),
    [&scans](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { scans.push_back(*msg); });
  start(true, true, true);
  EXPECT_EQ(cloud_pub_->get_subscription_count(), 0u);
  EXPECT_EQ(odom_pub_->get_subscription_count(), 0u);
  const auto stamp = observer_->now();
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->header.stamp = stamp;
  odom->header.frame_id = "camera_init";
  odom->pose.pose.orientation.w = 1;
  pcl::PointCloud<pcl::PointXYZI> points;
  for (const auto &xyz : std::vector<std::vector<float>>{
      {1, 0, 0.5}, {2, 0, 0.5}, {0, 1, 0.5}, {0.01, 0, 0.5}, {1, 0, 0.1}, {-1, 0, 2}})
  {
    pcl::PointXYZI point;
    point.x = xyz[0];
    point.y = xyz[1];
    point.z = xyz[2];
    points.push_back(point);
  }
  auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(points, *cloud);
  cloud->header.stamp = stamp;
  cloud->header.frame_id = "camera_init";
  generator_->processFastlio(cloud, odom);
  ASSERT_TRUE(wait([&scans, this] { return !scans.empty() && !clouds_.empty(); }));
  EXPECT_EQ(clouds_.back().width * clouds_.back().height, points.size());
  const auto &scan = scans.back();
  EXPECT_EQ(scan.header.stamp, cloud->header.stamp);
  EXPECT_EQ(scan.header.frame_id, "livox_frame");
  ASSERT_EQ(scan.ranges.size(), 723u);
  const auto forward = static_cast<std::size_t>((0 - scan.angle_min) / scan.angle_increment);
  EXPECT_FLOAT_EQ(scan.ranges[forward], 1.0f);
  EXPECT_EQ(std::count_if(scan.ranges.begin(), scan.ranges.end(),
    [](float range) { return std::isfinite(range); }), 2);
}
