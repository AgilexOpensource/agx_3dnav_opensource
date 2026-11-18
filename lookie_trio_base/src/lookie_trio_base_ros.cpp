#include "lookie_trio_base/lookie_trio_base_ros.hpp"

#include <iostream>
#include <memory>
#include <string>

#include "lookie_trio_base/lookie_trio_messenger.hpp"
#include "ugv_sdk/utilities/protocol_detector.hpp"

namespace westonrobot
{
LookieTrioBaseRos::LookieTrioBaseRos(const std::string & node_name)
: rclcpp::Node(node_name), keep_running_(false)
{
  this->declare_parameter("port_name", rclcpp::ParameterValue("can0"));
  this->declare_parameter("odom_frame", rclcpp::ParameterValue("odom"));
  this->declare_parameter("base_frame", rclcpp::ParameterValue("base_link"));
  this->declare_parameter("odom_topic_name", rclcpp::ParameterValue("odom"));
  this->declare_parameter(
    "is_lookie_trio_mini",
    rclcpp::ParameterValue(false));
  this->declare_parameter("is_omni_wheel", rclcpp::ParameterValue(false));
  this->declare_parameter("simulated_robot", rclcpp::ParameterValue(false));
  this->declare_parameter("control_rate", rclcpp::ParameterValue(50));
  this->declare_parameter(
    "battery_voltage_scale",
    rclcpp::ParameterValue(0.1));
  this->declare_parameter(
    "shared_actuator_low_state",
    rclcpp::ParameterValue(true));
  this->declare_parameter(
    "motor_temperature_scale",
    rclcpp::ParameterValue(-1.0));

  LoadParameters();
}

void LookieTrioBaseRos::LoadParameters()
{
  this->get_parameter_or<std::string>("port_name", port_name_, "can0");
  this->get_parameter_or<std::string>("odom_frame", odom_frame_, "odom");
  this->get_parameter_or<std::string>("base_frame", base_frame_, "base_link");
  this->get_parameter_or<std::string>(
    "odom_topic_name", odom_topic_name_,
    "odom");
  this->get_parameter_or<bool>(
    "is_lookie_trio_mini", is_lookie_trio_mini_,
    false);
  this->get_parameter_or<bool>("is_omni_wheel", is_omni_wheel_, false);
  this->get_parameter_or<bool>("simulated_robot", simulated_robot_, false);
  this->get_parameter_or<int>("control_rate", sim_control_rate_, 50);
  this->get_parameter_or<double>(
    "battery_voltage_scale",
    battery_voltage_scale_, 0.1);
  this->get_parameter_or<bool>(
    "shared_actuator_low_state",
    shared_actuator_low_state_, true);
  this->get_parameter_or<double>(
    "motor_temperature_scale",
    motor_temperature_scale_, -1.0);

  std::cout << "Loading LookieTrio parameters:" << std::endl;
  std::cout << "- port name: " << port_name_ << std::endl;
  std::cout << "- odom frame name: " << odom_frame_ << std::endl;
  std::cout << "- base frame name: " << base_frame_ << std::endl;
  std::cout << "- odom topic name: " << odom_topic_name_ << std::endl;
  std::cout << "- is LookieTrio mini: " << std::boolalpha
            << is_lookie_trio_mini_ << std::endl;
  std::cout << "- is omni wheel: " << std::boolalpha << is_omni_wheel_
            << std::endl;
  std::cout << "- simulated robot: " << std::boolalpha << simulated_robot_
            << std::endl;
  std::cout << "- simulation control rate: " << sim_control_rate_
            << std::endl;
  std::cout << "- battery voltage scale: " << battery_voltage_scale_
            << std::endl;
  std::cout << "- shared actuator low state: " << std::boolalpha
            << shared_actuator_low_state_ << std::endl;
  std::cout << "- motor temperature scale: " << motor_temperature_scale_
            << std::endl;
  std::cout << "----------------------------" << std::endl;
}

bool LookieTrioBaseRos::Initialize()
{
  std::cout << "Robot base: LookieTrio"
            << (is_lookie_trio_mini_ ? " Mini" : "") << std::endl;

  ProtocolDetector detector;
  if (!detector.Connect(port_name_)) {
    return false;
  }

  const auto protocol = detector.DetectProtocolVersion(5);
  if (protocol != ProtocolVersion::AGX_V1 &&
    protocol != ProtocolVersion::AGX_V2)
  {
    std::cout << "Detected protocol: UNKNOWN" << std::endl;
    return false;
  }

  std::cout << "Detected protocol: "
            << (protocol == ProtocolVersion::AGX_V1 ? "AGX_V1" : "AGX_V2")
            << std::endl;

  if (!is_omni_wheel_) {
    is_omni_ = false;
    robot_ = std::make_shared<ScoutRobot>(protocol, is_lookie_trio_mini_);
    std::cout << "Creating LookieTrio interface" << std::endl;
  } else {
    is_omni_ = true;
    omni_robot_ = std::make_shared<ScoutMiniOmniRobot>(protocol);
    std::cout << "Creating LookieTrio omni-wheel interface" << std::endl;
  }
  return true;
}

void LookieTrioBaseRos::Stop() {keep_running_ = false;}

void LookieTrioBaseRos::Run()
{
  if (!is_omni_) {
    auto messenger =
      std::make_unique<LookieTrioMessenger<ScoutRobot>>(robot_, this);
    messenger->SetOdometryFrame(odom_frame_);
    messenger->SetBaseFrame(base_frame_);
    messenger->SetOdometryTopicName(odom_topic_name_);
    messenger->SetBatteryVoltageScale(battery_voltage_scale_);
    messenger->SetSharedActuatorLowState(shared_actuator_low_state_);
    messenger->SetMotorTemperatureScale(motor_temperature_scale_);
    if (simulated_robot_) {
      messenger->SetSimulationMode(sim_control_rate_);
    }

    if (port_name_.find("can") == std::string::npos) {
      std::cout << "Please check that the specified port is a CAN port"
                << std::endl;
      return;
    }
    if (!robot_->Connect(port_name_)) {
      std::cout << "Failed to connect to the robot CAN bus" << std::endl;
      return;
    }
    robot_->EnableCommandedMode();
    std::cout << "Using CAN bus to communicate with LookieTrio" << std::endl;

    messenger->SetupSubscription();
    keep_running_ = true;
    rclcpp::Rate rate(50);
    while (keep_running_) {
      messenger->PublishStateToROS();
      rclcpp::spin_some(shared_from_this());
      rate.sleep();
    }
    return;
  }

  auto messenger =
    std::make_unique<LookieTrioMessenger<ScoutMiniOmniRobot>>(
    omni_robot_,
    this);
  messenger->SetOdometryFrame(odom_frame_);
  messenger->SetBaseFrame(base_frame_);
  messenger->SetOdometryTopicName(odom_topic_name_);
  messenger->SetBatteryVoltageScale(battery_voltage_scale_);
  messenger->SetSharedActuatorLowState(shared_actuator_low_state_);
  messenger->SetMotorTemperatureScale(motor_temperature_scale_);
  if (simulated_robot_) {
    messenger->SetSimulationMode(sim_control_rate_);
  }

  if (port_name_.find("can") == std::string::npos) {
    std::cout << "Please check that the specified port is a CAN port"
              << std::endl;
    return;
  }
  if (!omni_robot_->Connect(port_name_)) {
    std::cout << "Failed to connect to the robot CAN bus" << std::endl;
    return;
  }
  omni_robot_->EnableCommandedMode();
  std::cout << "Using CAN bus to communicate with LookieTrio" << std::endl;

  messenger->SetupSubscription();
  keep_running_ = true;
  rclcpp::Rate rate(50);
  while (keep_running_) {
    messenger->PublishStateToROS();
    rclcpp::spin_some(shared_from_this());
    rate.sleep();
  }
}
}  // namespace westonrobot
