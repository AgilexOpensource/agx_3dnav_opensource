#ifndef LOOKIE_TRIO_BASE__LOOKIE_TRIO_MESSENGER_HPP_
#define LOOKIE_TRIO_BASE__LOOKIE_TRIO_MESSENGER_HPP_

#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "lookie_trio_base/msg/lookie_trio_light_cmd.hpp"
#include "lookie_trio_base/msg/lookie_trio_rc_state.hpp"
#include "lookie_trio_base/msg/lookie_trio_status.hpp"
#include "ugv_sdk/mobile_robot/scout_robot.hpp"

namespace westonrobot
{
template<typename RobotType>
class LookieTrioMessenger
{
public:
  LookieTrioMessenger(std::shared_ptr<RobotType> robot, rclcpp::Node * node)
  : robot_(std::move(robot)), node_(node) {}

  void SetOdometryFrame(const std::string & frame) {odom_frame_ = frame;}
  void SetBaseFrame(const std::string & frame) {base_frame_ = frame;}
  void SetOdometryTopicName(const std::string & name) {odom_topic_name_ = name;}
  void SetBatteryVoltageScale(double scale) {battery_voltage_scale_ = scale;}
  void SetSharedActuatorLowState(bool shared)
  {
    shared_actuator_low_state_ = shared;
  }
  void SetMotorTemperatureScale(double scale)
  {
    motor_temperature_scale_ = scale;
  }

  void SetSimulationMode(int loop_rate)
  {
    simulated_robot_ = true;
    sim_control_rate_ = loop_rate;
  }

  void SetupSubscription()
  {
    odom_pub_ =
      node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic_name_, 50);
    status_pub_ = node_->create_publisher<lookie_trio_base::msg::LookieTrioStatus>(
      "/lookie_trio_status", 10);
    rc_state_pub_ = node_->create_publisher<lookie_trio_base::msg::LookieTrioRCState>(
      "/rc_status", 10);

    motion_cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 5,
      std::bind(
        &LookieTrioMessenger::TwistCmdCallback, this,
        std::placeholders::_1));
    light_cmd_sub_ =
      node_->create_subscription<lookie_trio_base::msg::LookieTrioLightCmd>(
      "/light_control", 5,
      std::bind(
        &LookieTrioMessenger::LightCmdCallback, this,
        std::placeholders::_1));

    tf_broadcaster_ =
      std::make_shared<tf2_ros::TransformBroadcaster>(node_);
  }

  void PublishStateToROS()
  {
    current_time_ = node_->get_clock()->now();

    static bool init_run = true;
    if (init_run) {
      last_time_ = current_time_;
      init_run = false;
      return;
    }
    const double dt = (current_time_ - last_time_).seconds();
    const auto state = robot_->GetRobotState();

    lookie_trio_base::msg::LookieTrioStatus status_msg;
    lookie_trio_base::msg::LookieTrioRCState rc_status_msg;
    status_msg.header.stamp = current_time_;
    status_msg.linear_velocity = -state.motion_state.linear_velocity;
    status_msg.angular_velocity = state.motion_state.angular_velocity;
    status_msg.vehicle_state = state.system_state.vehicle_state;
    status_msg.control_mode = state.system_state.control_mode;
    status_msg.error_code = state.system_state.error_code;
    status_msg.battery_voltage =
      state.system_state.battery_voltage * battery_voltage_scale_;

    rc_status_msg.stick_left_h = state.rc_state.stick_left_h;
    rc_status_msg.stick_left_v = state.rc_state.stick_left_v;
    rc_status_msg.stick_right_h = state.rc_state.stick_right_h;
    rc_status_msg.stick_right_v = state.rc_state.stick_right_v;
    rc_status_msg.swa = state.rc_state.swa;
    rc_status_msg.swb = state.rc_state.swb;
    rc_status_msg.swc = state.rc_state.swc;
    rc_status_msg.swd = state.rc_state.swd;
    rc_status_msg.var_a = state.rc_state.var_a;

    const auto actuator = robot_->GetActuatorState();
    for (int index = 0; index < 3; ++index) {
      status_msg.actuator_states[index].rpm =
        actuator.actuator_hs_state[index].rpm;
      status_msg.actuator_states[index].current =
        actuator.actuator_hs_state[index].current;

      const int low_state_index = shared_actuator_low_state_ ? 0 : index;
      status_msg.actuator_states[index].driver_voltage =
        actuator.actuator_ls_state[low_state_index].driver_voltage;
      status_msg.actuator_states[index].driver_temperature =
        actuator.actuator_ls_state[low_state_index].driver_temp;
      status_msg.actuator_states[index].motor_temperature =
        static_cast<int8_t>(
        actuator.actuator_ls_state[low_state_index].motor_temp *
        motor_temperature_scale_);
    }

    status_msg.light_control_enabled = state.light_state.enable_cmd_ctrl;
    status_msg.front_light_state.mode = state.light_state.front_light.mode;
    status_msg.front_light_state.custom_value =
      state.light_state.front_light.custom_value;
    status_msg.rear_light_state.mode = state.light_state.rear_light.mode;
    status_msg.rear_light_state.custom_value =
      state.light_state.rear_light.custom_value;

    status_pub_->publish(status_msg);
    rc_state_pub_->publish(rc_status_msg);
    PublishOdometryToROS(state.motion_state, dt);
    last_time_ = current_time_;
  }

private:
  std::shared_ptr<RobotType> robot_;
  rclcpp::Node * node_;

  std::string odom_frame_;
  std::string base_frame_;
  std::string odom_topic_name_;

  bool simulated_robot_ = false;
  int sim_control_rate_ = 50;
  double battery_voltage_scale_ = 1.0;
  bool shared_actuator_low_state_ = false;
  double motor_temperature_scale_ = 1.0;

  std::mutex twist_mutex_;
  geometry_msgs::msg::Twist current_twist_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<lookie_trio_base::msg::LookieTrioStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<lookie_trio_base::msg::LookieTrioRCState>::SharedPtr rc_state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motion_cmd_sub_;
  rclcpp::Subscription<lookie_trio_base::msg::LookieTrioLightCmd>::SharedPtr light_cmd_sub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  double position_x_ = 0.0;
  double position_y_ = 0.0;
  double theta_ = 0.0;

  rclcpp::Time last_time_;
  rclcpp::Time current_time_;

  void TwistCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!simulated_robot_) {
      SetLookieTrioMotionCommand(robot_, msg);
    } else {
      std::lock_guard<std::mutex> guard(twist_mutex_);
      current_twist_ = *msg;
    }
  }

  template<typename T,
    std::enable_if_t<!std::is_base_of<ScoutMiniOmniRobot, T>::value,
    bool> = true>
  void SetLookieTrioMotionCommand(
    std::shared_ptr<T> base,
    const geometry_msgs::msg::Twist::SharedPtr & msg)
  {
    base->SetMotionCommand(msg->linear.x, msg->angular.z);
  }

  template<typename T,
    std::enable_if_t<std::is_base_of<ScoutMiniOmniRobot, T>::value,
    bool> = true>
  void SetLookieTrioMotionCommand(
    std::shared_ptr<T> base,
    const geometry_msgs::msg::Twist::SharedPtr & msg)
  {
    base->SetMotionCommand(msg->linear.x, msg->angular.z, msg->linear.y);
  }

  void LightCmdCallback(
    const lookie_trio_base::msg::LookieTrioLightCmd::SharedPtr msg)
  {
    if (!simulated_robot_) {
      if (msg->cmd_ctrl_allowed) {
        AgxLightMode front_mode = AgxLightMode::CONST_OFF;
        uint8_t front_value = 0;
        switch (msg->front_mode) {
          case lookie_trio_base::msg::LookieTrioLightCmd::LIGHT_CONST_OFF:
            front_mode = AgxLightMode::CONST_OFF;
            break;
          case lookie_trio_base::msg::LookieTrioLightCmd::LIGHT_CONST_ON:
            front_mode = AgxLightMode::CONST_ON;
            break;
          case lookie_trio_base::msg::LookieTrioLightCmd::LIGHT_BREATH:
            front_mode = AgxLightMode::BREATH;
            break;
          case lookie_trio_base::msg::LookieTrioLightCmd::LIGHT_CUSTOM:
            front_mode = AgxLightMode::CUSTOM;
            front_value = msg->front_custom_value;
            break;
          default:
            break;
        }
        robot_->SetLightCommand(
          front_mode, front_value,
          AgxLightMode::CONST_ON, 0);
      } else {
        robot_->DisableLightControl();
      }
    } else {
      std::cout << "Simulated LookieTrio received light control command"
                << std::endl;
    }
  }

  geometry_msgs::msg::Quaternion CreateQuaternionMsgFromYaw(double yaw)
  {
    tf2::Quaternion quaternion;
    quaternion.setRPY(0, 0, yaw);
    return tf2::toMsg(quaternion);
  }

  void PublishOdometryToROS(const MotionStateMessage & msg, double dt)
  {
    const double linear_speed = msg.linear_velocity;
    const double angular_speed = msg.angular_velocity;
    double lateral_speed = 0.0;
    if (std::is_base_of<ScoutMiniOmniRobot, RobotType>::value) {
      lateral_speed = msg.lateral_velocity;
    }

    const double delta_x = linear_speed * std::cos(theta_) * dt;
    const double delta_y =
      (linear_speed * std::sin(theta_) + lateral_speed) * dt;
    const double delta_theta = angular_speed * dt;
    position_x_ += delta_x;
    position_y_ += delta_y;
    theta_ += delta_theta;

    const geometry_msgs::msg::Quaternion odom_quaternion =
      CreateQuaternionMsgFromYaw(theta_);

    geometry_msgs::msg::TransformStamped transform_msg;
    transform_msg.header.stamp = current_time_;
    transform_msg.header.frame_id = odom_frame_;
    transform_msg.child_frame_id = base_frame_;
    transform_msg.transform.translation.x = position_x_;
    transform_msg.transform.translation.y = position_y_;
    transform_msg.transform.translation.z = 0.0;
    transform_msg.transform.rotation = odom_quaternion;
    tf_broadcaster_->sendTransform(transform_msg);

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = current_time_;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = base_frame_;
    odom_msg.pose.pose.position.x = position_x_;
    odom_msg.pose.pose.position.y = position_y_;
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation = odom_quaternion;
    odom_msg.twist.twist.linear.x = linear_speed;
    odom_msg.twist.twist.linear.y = lateral_speed;
    odom_msg.twist.twist.angular.z = angular_speed;
    odom_pub_->publish(odom_msg);
  }
};
}  // namespace westonrobot

#endif  // LOOKIE_TRIO_BASE__LOOKIE_TRIO_MESSENGER_HPP_
