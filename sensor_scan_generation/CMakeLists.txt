cmake_minimum_required(VERSION 3.10)
project(sensor_scan_generation)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 只要有编译警告就当作错误处理
add_definitions(-Wall -Werror)

# 防止Vscode头文件报红
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## 去package.xml查找依赖 ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

ament_auto_find_build_dependencies()

###########
## 编译 ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

# 显式链接 tf2_geometry_msgs (提供 tf2::fromMsg 等函数)
target_link_libraries(${PROJECT_NAME} tf2_geometry_msgs::tf2_geometry_msgs)

# 为每个组件注册单独的可执行节点
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sensor_scan_generation::SensorScanGeneration"
  EXECUTABLE sensor_scan_generation_node
)

#############
## 测试 ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_pipeline test/test_scan_pipeline.cpp TIMEOUT 40
    APPEND_LIBRARY_DIRS "$<TARGET_FILE_DIR:${PROJECT_NAME}>")
  target_link_libraries(test_scan_pipeline ${PROJECT_NAME})
  ament_target_dependencies(test_scan_pipeline
    rclcpp nav_msgs sensor_msgs tf2 tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions)
  set_tests_properties(test_scan_pipeline PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=152;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/sensor_scan_generation_test_logs")
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
  )
  ament_lint_auto_find_test_dependencies()
endif()

#############
## 加载到install中 ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  # config
  launch
)
