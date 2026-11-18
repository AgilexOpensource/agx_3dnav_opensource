/*
 * lookie_neo_base_ros.hpp
 *
 * Created on: 3 2, 2022 16:38
 * Description:
 *
 * Copyright (c) 2022 Agilex Robot Pte. Ltd.
 */

#ifndef LOOKIE_NEO_BASE_ROS_HPP
#define LOOKIE_NEO_BASE_ROS_HPP

#include <atomic>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "lookie_neo_base/lookie_neo_robot.hpp"

namespace westonrobot {
class LookieNeoBaseRos : public rclcpp::Node {
 public:
  LookieNeoBaseRos(std::string node_name);

  bool Initialize();
  void Run();
  void Stop();

 private:
  std::string port_name_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string odom_topic_name_;

  bool is_lookie_neo_mini_ = false;
  // bool is_omni_wheel_ = false;

  bool simulated_robot_ = false;
  int sim_control_rate_ = 50;


  std::shared_ptr<LookieNeoRobot> robot_;
  // std::shared_ptr<LookieNeoMiniOmniRobot> omni_robot_;

  std::atomic<bool> keep_running_;

  void LoadParameters();
};
}  // namespace westonrobot

#endif /* LOOKIE_NEO_BASE_ROS_HPP */
