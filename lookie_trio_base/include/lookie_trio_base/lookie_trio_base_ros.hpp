#ifndef LOOKIE_TRIO_BASE__LOOKIE_TRIO_BASE_ROS_HPP_
#define LOOKIE_TRIO_BASE__LOOKIE_TRIO_BASE_ROS_HPP_

#include <atomic>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "ugv_sdk/mobile_robot/scout_robot.hpp"

namespace westonrobot
{
class LookieTrioBaseRos : public rclcpp::Node
{
public:
  explicit LookieTrioBaseRos(const std::string & node_name);

  bool Initialize();
  void Run();
  void Stop();

private:
  void LoadParameters();

  std::string port_name_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string odom_topic_name_;

  bool is_lookie_trio_mini_ = false;
  bool is_omni_wheel_ = false;
  bool simulated_robot_ = false;
  int sim_control_rate_ = 50;
  double battery_voltage_scale_ = 0.1;
  bool shared_actuator_low_state_ = true;
  double motor_temperature_scale_ = -1.0;

  bool is_omni_ = false;
  std::shared_ptr<ScoutRobot> robot_;
  std::shared_ptr<ScoutMiniOmniRobot> omni_robot_;

  std::atomic<bool> keep_running_;
};
}  // namespace westonrobot

#endif  // LOOKIE_TRIO_BASE__LOOKIE_TRIO_BASE_ROS_HPP_
