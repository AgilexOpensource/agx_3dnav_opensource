// Copyright 2026 AgileX Robotics

#include "sensor_scan_generation/sensor_scan_generation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace sensor_scan_generation
{

SensorScanGeneration::SensorScanGeneration(const rclcpp::NodeOptions & options)
: Node("sensor_scan_generation", options){
    lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "livox_frame");
    base_footprint_frame_ =
        this->declare_parameter<std::string>("base_footprint_frame", "base_footprint");
    chassis_frame_ = this->declare_parameter<std::string>("chassis_frame", "base_link");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    use_fastlio_input_ = this->declare_parameter<bool>("use_fastlio_input", false);
    const bool in_process = this->declare_parameter<bool>("in_process_input", false);
    publish_scan_ = this->declare_parameter<bool>("publish_scan", false);
    scan_frame_ = this->declare_parameter<std::string>("scan.target_frame", "");
    min_height_ = this->declare_parameter<double>("scan.min_height", 0.2);
    max_height_ = this->declare_parameter<double>("scan.max_height", 1.0);
    angle_min_ = this->declare_parameter<double>("scan.angle_min", -3.14159);
    angle_max_ = this->declare_parameter<double>("scan.angle_max", 3.14159);
    angle_increment_ = this->declare_parameter<double>("scan.angle_increment", 0.0087);
    scan_time_ = this->declare_parameter<double>("scan.scan_time", 0.1);
    range_min_ = this->declare_parameter<double>("scan.range_min", 0.05);
    range_max_ = this->declare_parameter<double>("scan.range_max", 70.0);
    use_inf_ = this->declare_parameter<bool>("scan.use_inf", true);
    inf_epsilon_ = this->declare_parameter<double>("scan.inf_epsilon", 1.0);
    if (publish_scan_ &&
        (!std::isfinite(angle_increment_) || angle_increment_ <= 0 ||
        !std::isfinite(angle_min_) || !std::isfinite(angle_max_) ||
        angle_max_ <= angle_min_ || min_height_ > max_height_ || range_min_ > range_max_))
    {
        throw std::invalid_argument("Invalid laser scan projection parameters");
    }
    tf_odom_to_fastlio_.setIdentity();
    sync_tolerance_sec_ = this->declare_parameter<double>("sync_tolerance_sec", 0.05);
    sync_tolerance_sec_ = std::max(0.001, sync_tolerance_sec_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    pub_laser_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lidar_frame_pcd", rclcpp::SensorDataQoS().keep_last(2));
    pub_base_footprint_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(10).reliable());
    if (publish_scan_) {
        pub_scan_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS().keep_last(5));
    }

    if (!in_process) {
        const auto input_qos = rclcpp::SensorDataQoS().keep_last(20).reliable();
        laser_cloud_sub_ =
            std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>();
        odometry_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>();
        laser_cloud_sub_->subscribe(
            this, use_fastlio_input_ ? "/cloud_registered" : "/registered_scan",
            (use_fastlio_input_ ? rclcpp::SensorDataQoS().keep_last(5) : input_qos).get_rmw_qos_profile());
        odometry_sub_->subscribe(
            this, use_fastlio_input_ ? "/Odometry" : "/registered_odometry",
            input_qos.get_rmw_qos_profile());

        // TF must follow odometry even when a cloud is delayed or absent. Register
        // this callback before the synchronizer so TF is sent before its scan.
        odometry_sub_->registerCallback(
            std::bind(&SensorScanGeneration::odometryHandler, this, std::placeholders::_1));
        const auto cloud_callback = std::bind(
            &SensorScanGeneration::synchronizedHandler, this,
            std::placeholders::_1, std::placeholders::_2);
        if (use_fastlio_input_) {
            // FAST-LIO publishes both messages with exactly the same scan-end stamp.
            exact_synchronizer_ =
                std::make_shared<message_filters::Synchronizer<ExactSyncPolicy>>(
                ExactSyncPolicy(20));
            exact_synchronizer_->connectInput(*laser_cloud_sub_, *odometry_sub_);
            exact_synchronizer_->registerCallback(cloud_callback);
        } else {
            SyncPolicy sync_policy(30);
            sync_policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_tolerance_sec_));
            synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(sync_policy);
            synchronizer_->connectInput(*laser_cloud_sub_, *odometry_sub_);
            synchronizer_->registerCallback(cloud_callback);
        }
    }

    RCLCPP_INFO(
        this->get_logger(),
        MAG "SensorScanGeneration node is START (%s input, independent odometry TF)" RST,
        use_fastlio_input_ ? "direct FAST-LIO, exact synchronization" : "registered, approximate synchronization");
}

void SensorScanGeneration::processFastlio(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud,
    const nav_msgs::msg::Odometry::ConstSharedPtr & odometry)
{
    // Called synchronously by FAST-LIO before any large cloud is sent via DDS.
    odometryHandler(odometry);
    synchronizedHandler(cloud, odometry);
}

SensorScanGeneration::~SensorScanGeneration()
{
    RCLCPP_INFO(this->get_logger(), MAG "SensorScanGeneration node is OVER" RST);
}

void SensorScanGeneration::synchronizedHandler(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr pcd_msg,
    const nav_msgs::msg::Odometry::ConstSharedPtr odometry_msg)
{
    const auto started = std::chrono::steady_clock::now();
    const rclcpp::Time scan_stamp(pcd_msg->header.stamp);
    const rclcpp::Time odometry_stamp(odometry_msg->header.stamp);
    const double stamp_delta = std::abs((scan_stamp - odometry_stamp).seconds());
    if (stamp_delta > sync_tolerance_sec_) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Dropping unsynchronized scan/odometry pair: delta=%.3f s, limit=%.3f s",
            stamp_delta, sync_tolerance_sec_);
        return;
    }

    if (!initializeStaticTransform()) {
        return;
    }

    tf2::Transform tf_input_to_lidar;
    tf2::fromMsg(odometry_msg->pose.pose, tf_input_to_lidar);

    sensor_msgs::msg::PointCloud2 out;
    // Legacy: (A * pose)^-1 * (A * cloud) == pose^-1 * cloud.
    // Direct FAST-LIO input removes the intermediate full-cloud transform and
    // DDS hop without changing the points or the final lidar-frame coordinates.
    pcl_ros::transformPointCloud(lidar_frame_, tf_input_to_lidar.inverse(), *pcd_msg, out);
    out.header.stamp = pcd_msg->header.stamp;
    out.header.frame_id = lidar_frame_;

    if (publish_scan_) {
        publishScan(out);
    }
    if (pub_laser_cloud_->get_subscription_count() > 0 ||
        pub_laser_cloud_->get_intra_process_subscription_count() > 0)
    {
        pub_laser_cloud_->publish(out);
    }

    const double processing_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    const double age_ms = (this->get_clock()->now() - scan_stamp).seconds() * 1000.0;
    if (age_ms > 200.0 || processing_ms > 100.0) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Scan pipeline latency: age=%.1f ms, transform/publish=%.1f ms, points=%u",
            age_ms, processing_ms, out.width * out.height);
    }
}

void SensorScanGeneration::publishScan(const sensor_msgs::msg::PointCloud2 & cloud)
{
    const sensor_msgs::msg::PointCloud2 *scan_cloud = &cloud;
    sensor_msgs::msg::PointCloud2 transformed;
    if (!scan_frame_.empty() && scan_frame_ != cloud.header.frame_id) {
        try {
            const auto transform = tf_buffer_->lookupTransform(
                scan_frame_, cloud.header.frame_id, rclcpp::Time(cloud.header.stamp));
            tf2::Transform tf;
            tf2::fromMsg(transform.transform, tf);
            pcl_ros::transformPointCloud(scan_frame_, tf, cloud, transformed);
            scan_cloud = &transformed;
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Cannot project scan in %s: %s", scan_frame_.c_str(), ex.what());
            return;
        }
    }
    sensor_msgs::msg::LaserScan scan;
    scan.header = scan_cloud->header;
    scan.angle_min = angle_min_;
    scan.angle_max = angle_max_;
    scan.angle_increment = angle_increment_;
    scan.time_increment = 0.0;
    scan.scan_time = scan_time_;
    scan.range_min = range_min_;
    scan.range_max = range_max_;
    const auto count = static_cast<std::size_t>(std::ceil(
        (scan.angle_max - scan.angle_min) / scan.angle_increment));
    scan.ranges.assign(count, use_inf_ ? std::numeric_limits<float>::infinity() :
        scan.range_max + inf_epsilon_);
    sensor_msgs::PointCloud2ConstIterator<float> x(*scan_cloud, "x"), y(*scan_cloud, "y"), z(*scan_cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
            *z < min_height_ || *z > max_height_)
        {
            continue;
        }
        const double range = std::hypot(*x, *y);
        if (range < range_min_ || range > range_max_) {
            continue;
        }
        const double angle = std::atan2(*y, *x);
        if (angle < scan.angle_min || angle > scan.angle_max) {
            continue;
        }
        const auto index = static_cast<std::size_t>((angle - scan.angle_min) / scan.angle_increment);
        if (index < scan.ranges.size() && range < scan.ranges[index]) {
            scan.ranges[index] = range;
        }
    }
    pub_scan_->publish(scan);
}

void SensorScanGeneration::odometryHandler(
    const nav_msgs::msg::Odometry::ConstSharedPtr odometry_msg)
{
    if (!initializeStaticTransform()) {
        return;
    }
    tf2::Transform tf_input_to_lidar;
    tf2::fromMsg(odometry_msg->pose.pose, tf_input_to_lidar);
    const auto tf_odom_to_lidar = tf_odom_to_fastlio_ * tf_input_to_lidar;
    const auto tf_odom_to_base = tf_odom_to_lidar * tf_lidar_to_base_footprint_;
    const auto &parent_frame = use_fastlio_input_ ? odom_frame_ : odometry_msg->header.frame_id;
    const rclcpp::Time stamp(odometry_msg->header.stamp);
    publishTransform(tf_odom_to_base, parent_frame, base_footprint_frame_, stamp);
    publishOdometry(tf_odom_to_base, parent_frame, base_footprint_frame_, stamp);
}

bool SensorScanGeneration::initializeStaticTransform()
{
    if (static_transform_initialized_) {
        return true;
    }

    try {
        const auto transform_stamped = tf_buffer_->lookupTransform(
            lidar_frame_, base_footprint_frame_, tf2::TimePointZero);
        tf2::fromMsg(transform_stamped.transform, tf_lidar_to_base_footprint_);
        if (use_fastlio_input_) {
            const auto origin = tf_buffer_->lookupTransform(
                chassis_frame_, lidar_frame_, tf2::TimePointZero);
            tf2::fromMsg(origin.transform, tf_odom_to_fastlio_);
        }
        static_transform_initialized_ = true;
        return true;
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Dropping registered odometry: TF lookup %s <- %s failed: %s",
            lidar_frame_.c_str(), base_footprint_frame_.c_str(), ex.what());
        return false;
    }
}

void SensorScanGeneration::publishTransform(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = stamp;
  transform_msg.header.frame_id = parent_frame;
  transform_msg.child_frame_id = child_frame;
  transform_msg.transform = tf2::toMsg(transform);
  br_->sendTransform(transform_msg);
}

void SensorScanGeneration::publishOdometry(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame,
  const rclcpp::Time & stamp)
{
  nav_msgs::msg::Odometry out;
  out.header.stamp = stamp;
  out.header.frame_id = parent_frame;
  out.child_frame_id = child_frame;

  const auto & origin = transform.getOrigin();
  out.pose.pose.position.x = origin.x();
  out.pose.pose.position.y = origin.y();
  out.pose.pose.position.z = origin.z();
  out.pose.pose.orientation = tf2::toMsg(transform.getRotation());

  const double dt = has_previous_odometry_ ? (stamp - previous_odometry_stamp_).seconds() : 0.0;

  if (dt > 0) {
    const auto linear_velocity =
      (transform.getOrigin() - previous_odom_to_base_footprint_.getOrigin()) / dt;

    const tf2::Quaternion q_diff =
      transform.getRotation() * previous_odom_to_base_footprint_.getRotation().inverse();
    const auto angular_velocity = q_diff.getAxis() * q_diff.getAngle() / dt;

    out.twist.twist.linear.x = linear_velocity.x();
    out.twist.twist.linear.y = linear_velocity.y();
    out.twist.twist.linear.z = linear_velocity.z();
    out.twist.twist.angular.x = angular_velocity.x();
    out.twist.twist.angular.y = angular_velocity.y();
    out.twist.twist.angular.z = angular_velocity.z();
  }

  previous_odom_to_base_footprint_ = transform;
  previous_odometry_stamp_ = stamp;
  has_previous_odometry_ = true;

  pub_base_footprint_odometry_->publish(out);
}

}   // namespace sensor_scan_generation

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(sensor_scan_generation::SensorScanGeneration)
