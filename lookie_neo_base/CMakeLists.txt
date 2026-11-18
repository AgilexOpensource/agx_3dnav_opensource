cmake_minimum_required(VERSION 3.8)
project(lookie_neo_base)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ugv_sdk REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LookieNeoActuatorState.msg"
  "msg/LookieNeoLightCmd.msg"
  "msg/LookieNeoLightState.msg"
  "msg/LookieNeoRCState.msg"
  "msg/LookieNeoStatus.msg"
  DEPENDENCIES std_msgs
)

add_executable(lookie_neo_base_node
  src/lookie_neo_base_ros.cpp
  src/lookie_neo_base_node.cpp
)
target_include_directories(lookie_neo_base_node PRIVATE include)
ament_target_dependencies(lookie_neo_base_node
  rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros tf2_geometry_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(lookie_neo_base_node ugv_sdk "${cpp_typesupport_target}")

install(TARGETS lookie_neo_base_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
