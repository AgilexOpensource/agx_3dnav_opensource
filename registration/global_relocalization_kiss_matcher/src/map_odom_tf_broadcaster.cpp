#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace global_kiss_matcher_relocalization
{

class MapOdomTfBroadcaster : public rclcpp::Node
{
public:
  MapOdomTfBroadcaster()
  : Node("map_odom_tf_broadcaster")
  {
    const double broadcast_rate_hz = declare_parameter<double>("broadcast_rate_hz", 20.0);
    // Disabled by default: a slow registration must not interrupt the TF heartbeat.
    // Localization validity is controlled explicitly by /localization/valid.
    result_timeout_sec_ = declare_parameter<double>("result_timeout_sec", 0.0);
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    result_sub_ = create_subscription<geometry_msgs::msg::TransformStamped>(
      "/localization/map_to_odom", qos,
      [this](geometry_msgs::msg::TransformStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_result_ = *msg;
        has_result_ = true;
      });
    valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/localization/valid", qos,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        valid_ = msg->data;
      });
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    const double safe_rate = broadcast_rate_hz > 0.0 ? broadcast_rate_hz : 20.0;
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / safe_rate),
      std::bind(&MapOdomTfBroadcaster::broadcast, this));
  }

private:
  void broadcast()
  {
    geometry_msgs::msg::TransformStamped result;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!valid_ || !has_result_) {
        return;
      }
      result = latest_result_;
    }

    const rclcpp::Time result_stamp(result.header.stamp, get_clock()->get_clock_type());
    const double result_age = (now() - result_stamp).seconds();
    if (result_age < 0.0 ||
      (result_timeout_sec_ > 0.0 && result_age > result_timeout_sec_)) {
      return;
    }
    result.header.stamp = now();
    broadcaster_->sendTransform(result);
  }

  double result_timeout_sec_;
  bool valid_ = false;
  bool has_result_ = false;
  geometry_msgs::msg::TransformStamped latest_result_;
  std::mutex mutex_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr result_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr valid_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace global_kiss_matcher_relocalization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(
    std::make_shared<global_kiss_matcher_relocalization::MapOdomTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
