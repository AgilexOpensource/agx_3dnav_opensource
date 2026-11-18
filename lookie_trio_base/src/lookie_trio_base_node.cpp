#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "lookie_trio_base/lookie_trio_base_ros.hpp"

using westonrobot::LookieTrioBaseRos;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto robot = std::make_shared<LookieTrioBaseRos>("lookie_trio");
  if (robot->Initialize()) {
    robot->Run();
  }

  rclcpp::shutdown();
  return 0;
}
