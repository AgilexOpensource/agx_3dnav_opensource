// Copyright 2026 AgileX Robotics

#ifndef SENSOR_SCAN_GENERATION__SENSOR_SCAN_GENERATION_HPP_
#define SENSOR_SCAN_GENERATION__SENSOR_SCAN_GENERATION_HPP_

#include <memory>
#include <string>

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/sync_policies/exact_time.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "pcl_ros/transforms.hpp"

#define RST  "\033[0m"
#define BLU  "\033[34m"
#define MAG  "\033[35m"

namespace sensor_scan_generation
{

class SensorScanGeneration : public rclcpp::Node
{
public:
    explicit SensorScanGeneration(const rclcpp::NodeOptions & options);
    ~SensorScanGeneration();
    void processFastlio(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud,
        const nav_msgs::msg::Odometry::ConstSharedPtr & odometry);

private:
    std::string lidar_frame_;
    std::string base_footprint_frame_;
    std::string chassis_frame_;
    std::string odom_frame_;
    bool use_fastlio_input_;
    bool publish_scan_;
    std::string scan_frame_;
    double min_height_, max_height_, angle_min_, angle_max_, angle_increment_;
    double scan_time_, range_min_, range_max_, inf_epsilon_;
    bool use_inf_;
    tf2::Transform tf_odom_to_fastlio_;
    tf2::Transform tf_lidar_to_base_footprint_;
    bool static_transform_initialized_{false};
    double sync_tolerance_sec_;

    tf2::Transform previous_odom_to_base_footprint_;
    rclcpp::Time previous_odometry_stamp_{0, 0, RCL_ROS_TIME};
    bool has_previous_odometry_{false};

    std::unique_ptr<tf2_ros::TransformBroadcaster> br_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_scan_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_base_footprint_odometry_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    using SyncPolicy = message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;
    using ExactSyncPolicy = message_filters::sync_policies::ExactTime<
        sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> laser_cloud_sub_;
    std::shared_ptr<message_filters::Subscriber<nav_msgs::msg::Odometry>> odometry_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
    std::shared_ptr<message_filters::Synchronizer<ExactSyncPolicy>> exact_synchronizer_;

    void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odometry_msg);
    void publishScan(const sensor_msgs::msg::PointCloud2 & cloud);

    void synchronizedHandler(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr pcd_msg,
        const nav_msgs::msg::Odometry::ConstSharedPtr odometry_msg);

    bool initializeStaticTransform();

    void publishTransform(
        const tf2::Transform & transform, const std::string & parent_frame,
        const std::string & child_frame, const rclcpp::Time & stamp);

    void publishOdometry(
        const tf2::Transform & transform, const std::string & parent_frame,
        const std::string & child_frame,
        const rclcpp::Time & stamp);
};

}  // namespace sensor_scan_generation

#endif  // SENSOR_SCAN_GENERATION__SENSOR_SCAN_GENERATION_HPP_
