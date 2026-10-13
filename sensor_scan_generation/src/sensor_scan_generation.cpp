// Copyright 2026 AgileX Robotics

#include "sensor_scan_generation/sensor_scan_generation.hpp"

#include <algorithm>
#include <cmath>

namespace sensor_scan_generation
{

SensorScanGeneration::SensorScanGeneration(const rclcpp::NodeOptions & options)
: Node("sensor_scan_generation", options){
    lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "livox_frame");
    base_footprint_frame_ =
        this->declare_parameter<std::string>("base_footprint_frame", "base_footprint");
    chassis_frame_ = this->declare_parameter<std::string>("chassis_frame", "base_link");
    sync_tolerance_sec_ = this->declare_parameter<double>("sync_tolerance_sec", 0.05);
    sync_tolerance_sec_ = std::max(0.001, sync_tolerance_sec_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    pub_laser_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lidar_frame_pcd", rclcpp::SensorDataQoS().keep_last(2));
    pub_base_footprint_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(10).reliable());

    const auto input_qos = rclcpp::SensorDataQoS().keep_last(20).reliable();
    laser_cloud_sub_ =
        std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>();
    odometry_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>();
    laser_cloud_sub_->subscribe(
        this, "/registered_scan", input_qos.get_rmw_qos_profile());
    odometry_sub_->subscribe(
        this, "/registered_odometry", input_qos.get_rmw_qos_profile());

    SyncPolicy sync_policy(30);
    sync_policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_tolerance_sec_));
    synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        sync_policy);
    synchronizer_->connectInput(*laser_cloud_sub_, *odometry_sub_);
    synchronizer_->registerCallback(
        std::bind(
            &SensorScanGeneration::synchronizedHandler, this,
            std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
        this->get_logger(),
        MAG "SensorScanGeneration node is START (scan/odometry tolerance: %.3f s)" RST,
        sync_tolerance_sec_);
}

SensorScanGeneration::~SensorScanGeneration()
{
    RCLCPP_INFO(this->get_logger(), MAG "SensorScanGeneration node is OVER" RST);
}

void SensorScanGeneration::synchronizedHandler(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr pcd_msg,
    const nav_msgs::msg::Odometry::ConstSharedPtr odometry_msg)
{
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

    if (!initializeStaticTransform(scan_stamp)) {
        return;
    }

    tf2::Transform tf_odom_to_lidar;
    tf2::fromMsg(odometry_msg->pose.pose, tf_odom_to_lidar);
    const tf2::Transform tf_odom_to_base_footprint =
        tf_odom_to_lidar * tf_lidar_to_base_footprint_;

    sensor_msgs::msg::PointCloud2 out;
    pcl_ros::transformPointCloud(lidar_frame_, tf_odom_to_lidar.inverse(), *pcd_msg, out);
    out.header.stamp = pcd_msg->header.stamp;
    out.header.frame_id = lidar_frame_;

    publishTransform(
        tf_odom_to_base_footprint, odometry_msg->header.frame_id,
        base_footprint_frame_, scan_stamp);
    publishOdometry(
        tf_odom_to_base_footprint, odometry_msg->header.frame_id,
        base_footprint_frame_, scan_stamp);
    pub_laser_cloud_->publish(out);
}

bool SensorScanGeneration::initializeStaticTransform(const rclcpp::Time & time)
{
    if (static_transform_initialized_) {
        return true;
    }

    try {
        const auto transform_stamped = tf_buffer_->lookupTransform(
            lidar_frame_, base_footprint_frame_, time, rclcpp::Duration::from_seconds(0.2));
        tf2::fromMsg(transform_stamped.transform, tf_lidar_to_base_footprint_);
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
