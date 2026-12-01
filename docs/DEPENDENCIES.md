# 依赖说明

目标环境：Ubuntu 22.04 + ROS 2 Humble。下面的清单来自各包的 `package.xml`。

## 1. ROS 2 包（apt）

```bash
sudo apt update
sudo apt install -y \
  ros-humble-nav2-bringup ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
  ros-humble-nav2-msgs ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
  ros-humble-rviz2 ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-tf2-ros ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs \
  ros-humble-tf2-sensor-msgs ros-humble-gtsam
```

## 2. 系统库

```bash
sudo apt install -y build-essential cmake ninja-build pkg-config git \
  libeigen3-dev libtbb-dev liblz4-dev libflann-dev libpcl-dev libapr1-dev \
  libtinyxml2-dev nlohmann-json3-dev libomp-dev libboost-all-dev \
  libsqlite3-dev liboctomap-dev libyaml-cpp-dev
```

## 3. 源码依赖（需另行安装到系统）

| 依赖 | 用途 | 安装方式 |
| --- | --- | --- |
| Livox-SDK2 | `livox_ros_driver2` | 源码 cmake 安装 |
| OpenMP | KISS-Matcher 与 GICP | `libomp-dev` |
| ROBIN / TBB / GTSAM | KISS-Matcher（随 `registration/KISS-Matcher` 提供源码） | `libtbb-dev` + 源码安装 `robin` + `ros-humble-gtsam` |

## 4. rosdep 与跳过项

需要跳过的 key：

```bash
# 在工作空间根目录执行
rosdep install --from-paths src --ignore-src -r -y \
  --skip-keys="piper_moveit_config_v5 ament_python cmake_modules ugv_sdk"
```

## 5. 构建

把本仓库放到 colcon 工作空间的 `src/` 下，在工作空间根目录执行：

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

只重建导航链路所需的最小集合：

```bash
colcon build --symlink-install --packages-up-to agx_3dnav_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

内存较小的机器可加 `--parallel-workers 2` 并设置 `MAKEFLAGS=-j6`。

## 6. 已知构建风险

| 包 | 风险 | 处理 |
| --- | --- | --- |
| `global_relocalization_kiss_matcher` | 缺 `robin`/`TBB`/`GTSAM` 时 CMake 失败 | 按第 3 节安装 |
| `livox_ros_driver2` | 缺 Livox-SDK2 时失败 | 先装 SDK |
