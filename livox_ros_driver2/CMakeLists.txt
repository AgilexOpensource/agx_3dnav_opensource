cmake_minimum_required(VERSION 3.14)

project(livox_ros_driver2)

# C standard
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# C++ standard
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

list(INSERT CMAKE_MODULE_PATH 0 "${PROJECT_SOURCE_DIR}/cmake/modules")


# Compiler options
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
    -Wno-unused-parameter
  )
endif()


# Project version
include(cmake/version.cmake)

project(
  ${PROJECT_NAME}
  VERSION ${LIVOX_ROS_DRIVER2_VERSION}
  LANGUAGES CXX
)

message(STATUS "${PROJECT_NAME} version: ${LIVOX_ROS_DRIVER2_VERSION}")


# ROS2 macro
add_definitions(-DBUILDING_ROS2)


#######################################################
# Dependencies
#######################################################

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

find_package(PCL REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(nlohmann_json REQUIRED)


# APR
find_package(PkgConfig)

pkg_check_modules(APR apr-1)
pkg_check_modules(TINYXML2 REQUIRED tinyxml2)


#######################################################
# ROS2 Messages
#######################################################

set(LIVOX_INTERFACES livox_interfaces2)


rosidl_generate_interfaces(
  ${LIVOX_INTERFACES}

  "msg/CustomPoint.msg"
  "msg/CustomMsg.msg"

  DEPENDENCIES
    builtin_interfaces
    std_msgs

  LIBRARY_NAME
    ${PROJECT_NAME}
)


#######################################################
# Livox SDK
#######################################################

find_library(
  LIVOX_LIDAR_SDK_LIBRARY

  NAMES livox_lidar_sdk_shared

  PATHS
    /usr/local/lib

  REQUIRED
)


find_path(
  LIVOX_LIDAR_SDK_INCLUDE_DIR

  NAMES
    livox_lidar_api.h
    livox_lidar_def.h

  REQUIRED
)



#######################################################
# Build Driver Library
#######################################################

ament_auto_add_library(
  ${PROJECT_NAME}

  SHARED

  src/livox_ros_driver2.cpp
  src/lddc.cpp
  src/driver_node.cpp
  src/lds.cpp
  src/lds_lidar.cpp

  src/comm/comm.cpp
  src/comm/ldq.cpp
  src/comm/semaphore.cpp
  src/comm/lidar_imu_data_queue.cpp
  src/comm/cache_index.cpp
  src/comm/pub_handler.cpp

  src/parse_cfg_file/parse_cfg_file.cpp
  src/parse_cfg_file/parse_livox_lidar_cfg.cpp

  src/call_back/lidar_common_callback.cpp
  src/call_back/livox_lidar_callback.cpp
)



#######################################################
# ROS2 Interface Link
#######################################################

rosidl_get_typesupport_target(
  cpp_typesupport_target

  ${LIVOX_INTERFACES}

  "rosidl_typesupport_cpp"
)



#######################################################
# Link Libraries
#######################################################

target_link_libraries(
  ${PROJECT_NAME}

  ${cpp_typesupport_target}

  ${LIVOX_LIDAR_SDK_LIBRARY}

  ${PCL_LIBRARIES}

  ${APR_LIBRARIES}
)



#######################################################
# Include Directory
#######################################################

target_include_directories(
  ${PROJECT_NAME}

  PUBLIC

  ${PCL_INCLUDE_DIRS}

  ${APR_INCLUDE_DIRS}

  ${LIVOX_LIDAR_SDK_INCLUDE_DIR}

  3rdparty

  src
)



#######################################################
# Component Node
#######################################################

rclcpp_components_register_node(
  ${PROJECT_NAME}

  PLUGIN
    "livox_ros::DriverNode"

  EXECUTABLE
    ${PROJECT_NAME}_node
)

  add_executable(get_lidar_host src/get_lidar_host.cpp)
  target_link_libraries(get_lidar_host
    ${PROJECT_NAME}
    ${TINYXML2_LIBRARIES}
    nlohmann_json::nlohmann_json
    ament_index_cpp::ament_index_cpp
  )
  ament_target_dependencies(get_lidar_host rclcpp ament_index_cpp)
  
  # 安装
  install(TARGETS get_lidar_host DESTINATION lib/${PROJECT_NAME})


#######################################################
# Test
#######################################################

if(BUILD_TESTING)

  find_package(ament_lint_auto REQUIRED)

  ament_lint_auto_find_test_dependencies()

endif()



#######################################################
# Install
#######################################################

ament_auto_package(
  INSTALL_TO_SHARE

  config

  launch_ROS2
)
