# Mini cobot 仿真

## 1、 环境要求

- **操作系统**：Ubuntu 22.04
- **ROS 2**：Humble Hawksbill
- **Gazebo**：Fortress
- **编译工具**：colcon, CMake, GCC/G++
- **CUDA**：12.8

## 2、环境配置

① 安装基础工具

```
sudo apt update
sudo apt install -y \
  git wget curl vim gnupg lsb-release software-properties-common \
  build-essential cmake ninja-build pkg-config \
  python3-pip python3-colcon-common-extensions python3-rosdep
```

② 下载代码

```
mkdir -p agilex_ws/src
cd agilex_ws/src
git clone https://github.com/smalleha/summer_school_2026.git
```

③ 安装依赖库

KISS-Matcher

```
cd ~/agilex_ws/src/registration/KISS-Matcher
make deps
make cppinstall
```

 small_gicp

```
cd ~/agilex_ws/src/small_gicp
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
sudo cmake --install build
sudo ldconfig
```

3d_bbs

如果编译时，提示3d_bbs 找不到cuda，可以将3d_bbs关闭；打开3d_bbs中的CMakeLists.txt；将ON改成OFF

```cmake
## find CUDA
#option(BUILD_CUDA "Build GPU ver" ON)
option(BUILD_CUDA "Build GPU ver" OFF)
if (BUILD_CUDA)
  find_package(CUDA REQUIRED)
  include_directories(${CUDA_INCLUDE_DIRS})
  link_directories(${CUDA_LIBRARY_DIRS})
endif()

```

## 3、编译代码

```
cd agilex_ws/
colcon build --symlink-install
```

## 4、快速开始

启动仿真环境

```
ros2 launch mini_cobot_moveit_config gazebo_moveit.launch.py
```

启动FAST-LIO 里程计

```
ros2 launch fast_lio mapping.launch.py
```

启动3D点云转2D激光

```
ros2 launch me_nav2_bringup pointcloud_to_laserscan_launch.py
```

启动数据转换代码

```
ros2 launch lio_interface lio_interface_launch.py

ros2 launch sensor_scan_generation sensor_scan_generation_launch.py
```

启动SLAM Toolbox

```
ros2 launch scout_bringup slam_toolbox.launch.py
```

启动nav2导航

```
ros2 launch scout_bringup scout_nav2_bringup.launch.py
```

保存3D地图

```
ros2 service call /map_save std_srvs/srv/Trigger
```

保存2D地图

```
ros2 run nav2_map_server map_saver_cli -f map111
```



# 致谢

本项目是参考以下开源项目构建

1. [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) — 紧耦合 LiDAR-IMU 里程计
2. [Point-LIO](https://github.com/hku-mars/Point-LIO) — 高带宽 LiDAR-IMU 里程计
3. [Nav2](https://github.com/ros-planning/navigation2) — ROS 2 导航框架
4. [small_gicp](https://github.com/koide3/small_gicp) — 高效并行化 GICP 配准
5. [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) — 快速全局点云配准 (ICRA 2025)
6. [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) — 2D SLAM
7. [Livox SDK2](https://github.com/Livox-SDK/Livox-SDK2) — Livox LiDAR SDK
8. [Sophus](https://github.com/strasdat/Sophus) — 李群 C++ 库
9. [Lidar_nav2](https://github.com/Ikunio/Lidar_nav2_ws) — 导航实现

本项目依据 [MIT License](./LICENSE) 开源。









