# Tracer Lite 激光建图、全局重定位与 Nav2 导航

本工作空间面向 **AgileX Tracer Lite + Livox MID360** 实车，提供从激光惯性里程计、二维建图、地图保存，到任意位置全局重定位和 Nav2 导航的完整 ROS 2 链路。当前主流程基于 Ubuntu 22.04 与 ROS 2 Humble。

> 本文以仓库中当前实际使用的 launch、配置和脚本为准。`sim_mapping.sh` 以及部分实验包保留用于参考，不属于当前实车主流程。

## 1. 系统架构

```mermaid
flowchart LR
    MID360[Livox MID360] -->|/livox/lidar<br/>/livox/imu| FASTLIO[FAST-LIO]
    FASTLIO -->|/cloud_registered<br/>/Odometry| LIOIF[lio_interface]
    LIOIF -->|/registered_scan<br/>/registered_odometry| SSG[sensor_scan_generation]
    SSG -->|/lidar_frame_pcd| P2L[pointcloud_to_laserscan]
    SSG -->|/odom<br/>odom → base_footprint| NAV2[Nav2]
    P2L -->|/scan| SLAM[SLAM Toolbox]
    SLAM -->|2D map| MAP2D[map.yaml + map.pgm]
    LIOIF -->|registered point cloud| MAP3D[map.pcd]
    MAP2D --> NAV2
    MAP3D --> RELOC[KISS-Matcher + QUATRO + GICP]
    LIOIF --> RELOC
    RELOC -->|map → odom<br/>/localization/valid| GATE[Nav2 lifecycle gate]
    GATE --> NAV2
    NAV2 -->|/cmd_vel| TRACER[Tracer Lite]
```

主 TF 树如下：

```text
map -> odom -> base_footprint -> base_link -> livox_frame
```

- `map -> odom`：建图时由 SLAM Toolbox 发布；导航时由全局重定位模块发布。
- `odom -> base_footprint`：由 `sensor_scan_generation` 根据激光里程计发布。
- `base_footprint -> base_link -> livox_frame`：静态外参，由启动文件发布。

同一个 TF 变换只能有一个有效发布者。不要同时运行建图定位与导航重定位来发布 `map -> odom`。

## 2. 环境与网络

### 2.1 软件环境

- Ubuntu 22.04
- ROS 2 Humble
- GCC/G++、CMake、colcon
- PCL、Eigen、OpenMP、TBB 等点云配准依赖
- 可选：CUDA（仅用于 `3d_bbs` GPU 功能，主导航流程不依赖 CUDA）

### 2.2 硬件接口

- Tracer 底盘默认使用 CAN 接口 `can_chassis`。
- MID360 当前由 `livox_ros_driver2/config/MID360s_config.json` 配置：
  - 上位机地址：`192.168.1.242`
  - 雷达地址：`192.168.1.143`
  - 点云格式：ROS `PointCloud2`
  - 发布帧：`livox_frame`
  - 期望频率：10 Hz

`lidar_mapping.sh` 和 `lidar_nav.sh` 中仍有对旧地址 `192.168.1.219` 的预检查。该检查只输出警告，不决定驱动实际绑定地址；驱动实际使用的地址以 `MID360s_config.json` 为准。建议把网卡地址、JSON 配置和脚本检查地址统一，避免出现“脚本警告但驱动能启动”或“脚本不警告但收不到点云”的情况。

检查网卡与雷达连通性：

```bash
ip -br address
ping -c 3 192.168.1.143
```

## 3. 工作空间准备与编译

部分配置和保存脚本当前使用绝对路径，因此推荐保持以下目录：

```text
/home/agilex/robot1_lite_nav_ws/
└── src/
```

如果从头部署：

```bash
mkdir -p /home/agilex/robot1_lite_nav_ws
cd /home/agilex/robot1_lite_nav_ws
git clone https://github.com/smalleha/summer_school_2026.git src
cd src
chmod +x setup_and_build.sh lidar_mapping.sh lidar_nav.sh save_map.sh
./setup_and_build.sh --check-only
```

### 3.1 推荐：自动安装依赖并编译

将依赖构建线程数和 `colcon` 并行 worker 数设为 10，并把整个构建进程限制在逻辑 CPU 0～9：

```bash
cd /home/agilex/robot1_lite_nav_ws/src
taskset -c 0-9 ./setup_and_build.sh --jobs 10
```

常用选项：

```text
--check-only      只检查系统与依赖
--clean           清理当前工作空间的 build/install/log 后再编译
--skip-build      只配置依赖，不执行 colcon build
--jobs N          第三方依赖构建线程数和 colcon 并行 worker 数
--no-livox-sdk    不安装 Livox SDK2
--no-robin        不安装 robin-map
--no-ugv-sdk      不安装 ugv_sdk
```

脚本在找不到 `nvcc` 时会自动关闭 `3d_bbs` 的 CUDA 构建，不影响本文描述的主导航链路。

### 3.2 手动编译

下面的方式将包级构建设为串行，并将单个 CMake/Make 构建限制为 10 线程，能避免 `colcon` 包并发与包内并发相乘导致 CPU、内存被占满：

```bash
cd /home/agilex/robot1_lite_nav_ws
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=10
export MAKEFLAGS=-j10
taskset -c 0-9 colcon build --symlink-install --executor sequential
source install/setup.bash
```

只编译全局重定位及相关接口：

```bash
cd /home/agilex/robot1_lite_nav_ws
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=10
export MAKEFLAGS=-j10
taskset -c 0-9 colcon build --symlink-install --executor sequential \
  --packages-up-to global_relocalization_kiss_matcher
source install/setup.bash
```

每次新开终端都需要：

```bash
source /opt/ros/humble/setup.bash
source /home/agilex/robot1_lite_nav_ws/install/setup.bash
```

## 4. 实车建图

### 4.1 一键启动

确认底盘 CAN、MID360 网络均正常后：

```bash
cd /home/agilex/robot1_lite_nav_ws/src
./lidar_mapping.sh
```

脚本会在一个 GNOME Terminal 中依次启动：

1. Tracer 底盘驱动；
2. Livox MID360 驱动；
3. FAST-LIO；
4. `lio_interface`；
5. `sensor_scan_generation`；
6. 点云转二维激光 `/scan`；
7. SLAM Toolbox；
8. Nav2/RViz 可视化。

等待点云和 TF 稳定后再遥控机器人。建图时保持低速、匀速，转弯尽量平缓，并让机器人经过具有稳定几何特征的位置。大面积玻璃、长直走廊、动态人群、强振动和快速原地旋转都会降低建图质量。

> 当前 `lidar_mapping.sh` 最后一项启动了 `robot1_lite_nav2.launch.py`，而该 launch 内含静态地图服务器。它可能与 SLAM Toolbox 同时发布 `/map`。如果 RViz 地图跳变、保存到了旧地图，或 `ros2 topic info /map --verbose` 显示两个发布者，请关闭 Nav2 标签页，仅单独启动 RViz；建图阶段应让 SLAM Toolbox 成为唯一的 `/map` 和 `map -> odom` 来源。

### 4.2 点云稀疏时优先检查

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /cloud_registered
ros2 topic hz /registered_scan
ros2 topic hz /lidar_frame_pcd
ros2 topic hz /scan
```

当前二维切片在 `tracer_ros2/tracer_bringup/launch/pointcloud_to_laserscan_launch.py` 中使用约 `0.2 m ~ 1.0 m` 的高度范围。环境障碍物不在这个高度、雷达外参错误、点云帧错误或网络丢包，都会使 `/scan` 看起来稀疏。调参前应先确认 `/livox/lidar` 和 `/cloud_registered` 本身连续、密集且时间戳正常。

也可直接统计消息时间戳频率：

```bash
cd /home/agilex/robot1_lite_nav_ws/src
python3 topic_stamp_hz.py /registered_scan
python3 topic_stamp_hz.py /lidar_frame_pcd
```

### 4.3 保存地图

停稳机器人并等待地图收敛后：

```bash
cd /home/agilex/robot1_lite_nav_ws/src
./save_map.sh
```

脚本会更新两套必须配对使用的地图：

- 二维导航地图：`tracer_ros2/tracer_bringup/maps/map.yaml` 和 `map.pgm`
- 三维重定位地图：`tracer_ros2/tracer_bringup/pcd/map.pcd`

二维图和三维 PCD 必须来自同一次建图、使用同一坐标原点。只替换其中一个文件会导致全局匹配看似成功但机器人在二维地图上的位置错误，或者始终无法通过 GICP 验证。

仓库中的 `map11.*`、`map22.*` 是历史地图，当前主启动文件并未加载它们。若要切换地图，需要同时修改二维地图路径和全局重定位 PCD 路径，并确保两者配套。

## 5. 导航与任意位置全局找回

### 5.1 一键启动

```bash
cd /home/agilex/robot1_lite_nav_ws/src
./lidar_nav.sh
```

脚本启动：

1. Tracer 底盘；
2. MID360、FAST-LIO 和数据转换链路；
3. KISS-Matcher 全局重定位；
4. Nav2 与 RViz。

当前 Nav2 使用：

- 二维地图：`tracer_ros2/tracer_bringup/maps/map.yaml`
- 三维地图：`tracer_ros2/tracer_bringup/pcd/map.pcd`
- 参数：`tracer_ros2/tracer_bringup/config/nav2_params.yaml`
- 重定位参数：`registration/global_relocalization_kiss_matcher/config/global_kiss_matcher_relocalization.yaml`

Nav2 不是启动后立即激活。`robot1_lite_nav2.launch.py` 将 `autostart` 设为 `false`，生命周期门控节点会监听 `/localization/valid`：定位连续有效约 1.5 秒后启动或恢复 Nav2；定位连续无效约 2 秒后暂停 Nav2；两次生命周期切换至少间隔约 5 秒。因此在全局定位尚未确认前无法正常下发导航目标，这是安全设计而非 Nav2 启动失败。

检查状态：

```bash
ros2 topic echo /localization/valid --once
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
```

### 5.2 全局重定位策略

当前全局找回流程为：

1. 累积新的 `/registered_scan` 扫描；
2. 使用 KISS-Matcher + QUATRO 生成全局候选位姿；
3. 依次用粗、中、细三档 GICP 验证；
4. 使用独立扫描窗口重复确认，避免单帧偶然匹配；
5. 确认成功后发布 `/localization/map_to_odom` 和 `/localization/valid=true`；
6. 连续跟踪失败达到阈值后自动清空旧窗口并重新进行全局找回。

手动触发一次全局重定位：

```bash
ros2 service call /localization/trigger_global_relocalization std_srvs/srv/Trigger '{}'
```

RViz 的 `2D Pose Estimate`（`/initialpose`）只作为搜索种子，不会直接强制覆盖定位结果。消息必须使用 `map` 坐标系，并经过连续 GICP 验证后才会接受。随机给出与真实位置完全无关的点不会“校准回去”，这是为了避免错误位姿污染 TF；需要任意位置找回时，优先调用上述全局重定位服务并让机器人静止，必要时在原地小角度转动以获得更完整的环境几何。

## 6. 关键话题、服务与 TF

| 名称 | 类型/方向 | 作用 |
|---|---|---|
| `/livox/lidar` | PointCloud2，输入 | MID360 原始点云 |
| `/livox/imu` | Imu，输入 | MID360 IMU |
| `/cloud_registered` | PointCloud2 | FAST-LIO 配准点云 |
| `/Odometry` | Odometry | FAST-LIO 原始里程计 |
| `/registered_scan` | PointCloud2 | 转换到 `odom` 的重定位输入 |
| `/registered_odometry` | Odometry | `odom -> livox_frame` 配套里程计 |
| `/lidar_frame_pcd` | PointCloud2 | 转到雷达/车体局部帧的点云 |
| `/scan` | LaserScan | SLAM Toolbox 与 Nav2 障碍层输入 |
| `/odom` | Odometry | Nav2 局部里程计输入 |
| `/localization/map_to_odom` | TransformStamped | 重定位输出的 `map -> odom` |
| `/localization/valid` | Bool | 定位健康状态及 Nav2 门控依据 |
| `/cmd_vel` | Twist | Nav2 输出到底盘 |
| `/map_save` | Trigger | 保存三维 PCD 地图 |
| `/localization/trigger_global_relocalization` | Trigger | 清理旧状态并重新全局找回 |

检查 TF：

```bash
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_link livox_frame
```

## 7. 常见问题排查

### 7.1 `Transform data too old when converting from map to odom`

这类错误表示传感器消息时间戳与 TF 缓存中的可用变换不同步，而不是简单的“容差太小”。优先按以下顺序检查：

1. 检查所有机器的系统时间，实车多机部署时启用 Chrony/NTP；
2. 确认没有节点使用仿真时间：`ros2 param get /controller_server use_sim_time`；
3. 比较 `/registered_scan`、`/odom` 和 TF 的时间戳，不要把旧消息重新盖上当前时间；
4. 确认 `map -> odom`、`odom -> base_footprint` 各自只有一个发布者；
5. 检查 CPU 是否长期满载、点云处理是否积压；
6. 数据链正常后，再小幅调整 Nav2 的 `transform_tolerance`，不要用过大的容差掩盖时间源错误。

常用诊断命令：

```bash
ros2 topic info /map --verbose
ros2 topic info /odom --verbose
ros2 topic info /tf --verbose
ros2 topic hz /registered_scan
ros2 topic hz /odom
ros2 run tf2_tools view_frames
```

### 7.2 定位一直无效，Nav2 不激活

```bash
ros2 topic echo /localization/valid --once
ros2 topic hz /registered_scan
ros2 topic echo /localization/map_to_odom --once
ros2 service call /localization/trigger_global_relocalization std_srvs/srv/Trigger '{}'
```

重点确认：

- `map.pcd` 能被加载且不是空文件；
- `/registered_scan` 持续产生新扫描，而非反复发送同一时间戳；
- 二维 `map.yaml/map.pgm` 与 `map.pcd` 来自同一次建图；
- 雷达外参和点云坐标系没有改变；
- 机器人附近具有足够的三维结构，且动态物体不占主要部分。

### 7.3 能定位但不能规划或运动

依次检查：

```bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 topic hz /scan
ros2 topic echo /cmd_vel --once
ros2 topic info /cmd_vel --verbose
```

若已有 `/cmd_vel` 但底盘不动，检查 `can_chassis`、底盘驱动、急停和控制权；若没有 `/cmd_vel`，检查 Nav2 生命周期、代价地图、目标是否在可通行区域，以及完整 TF 链。

### 7.4 `/scan` 稀疏或代价地图障碍缺失

- 在 RViz 同时查看 `/cloud_registered`、`/lidar_frame_pcd` 和 `/scan`，找到数据在哪一步丢失；
- 核对 `base_link -> livox_frame` 外参，当前默认约为 `x=0.2 m, z=0.105 m`；
- 根据实际雷达安装高度调整点云转 LaserScan 的高度切片；
- 检查 Livox 数据频率、网卡丢包和 FAST-LIO 处理延迟；
- 不要为了增加点数无限扩大高度范围，否则地面、顶棚和悬空物会被投影为二维障碍。

## 8. 关键配置文件

| 文件 | 用途 |
|---|---|
| `lidar_mapping.sh` | 实车建图一键启动 |
| `lidar_nav.sh` | 实车定位与导航一键启动 |
| `save_map.sh` | 同时保存当前二维和三维地图 |
| `setup_and_build.sh` | 环境检查、依赖安装与工作空间编译 |
| `livox_ros_driver2/config/MID360s_config.json` | MID360 IP、数据格式和发布频率 |
| `localization/FAST_LIO/config/mid360.yaml` | FAST-LIO MID360 参数 |
| `tracer_ros2/tracer_bringup/launch/robot1_lite_nav2.launch.py` | 地图服务器、Nav2、TF 与生命周期门控 |
| `tracer_ros2/tracer_bringup/config/nav2_params.yaml` | Nav2 规划、控制与代价地图参数 |
| `tracer_ros2/tracer_bringup/launch/pointcloud_to_laserscan_launch.py` | 三维点云切片为二维 LaserScan |
| `registration/global_relocalization_kiss_matcher/config/global_kiss_matcher_relocalization.yaml` | 全局搜索、GICP 验证及自动恢复参数 |

修改 YAML、JSON 或 launch 后，若包使用 `--symlink-install`，Python/配置通常可直接生效；修改 C++ 后必须重新编译相应包并重新 `source install/setup.bash`。

## 9. 工作空间目录

| 目录 | 说明 |
|---|---|
| `tracer_ros2/` | Tracer 底盘、建图与 Nav2 启动配置 |
| `robot_bringup/` | MID360/FAST-LIO/转换链路的统一启动入口 |
| `livox_ros_driver2/` | Livox ROS 2 驱动 |
| `localization/FAST_LIO/` | 激光惯性里程计与三维地图保存 |
| `lio_interface/` | FAST-LIO 点云和里程计的坐标/消息接口 |
| `sensor_scan_generation/` | 同步点云与里程计，生成局部点云、`/odom` 和 TF |
| `registration/global_relocalization_kiss_matcher/` | 主用全局重定位与持续 GICP 跟踪 |
| `registration/KISS-Matcher/` | 全局点云对应与鲁棒配准库 |
| `small_gicp/` | 高性能 GICP/VGICP 库 |
| `localization/point_lio/` | 可选 Point-LIO 实现 |
| `registration/3d_bbs/` | 可选分支定界三维全局定位实验包 |
| `registration/*relocalization*` | 其他重定位方案与实验实现 |
| `rf2o_laser_odometry/` | 可选二维激光里程计 |
| `pcd2pgm-master/` | PCD 转二维栅格地图工具 |
| `agx_arm_sim/`、`ign_sim_pointcloud_tool/` | 仿真和点云辅助工具 |
| `ROS2_Tuition_MD/` | ROS 2 学习资料 |

`sim_mapping.sh` 仍引用当前工作空间中不存在的 `mini_cobot_moveit_config`、`me_nav2_bringup` 和 `scout_bringup`，属于旧仿真流程。直接执行前需要补齐这些外部包，或按当前 Tracer 实车包重写该脚本。

## 10. 致谢与许可证

本工作空间整合或参考了以下开源项目：

1. [FAST-LIO2](https://github.com/hku-mars/FAST_LIO)
2. [Point-LIO](https://github.com/hku-mars/Point-LIO)
3. [Nav2](https://github.com/ros-navigation/navigation2)
4. [small_gicp](https://github.com/koide3/small_gicp)
5. [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher)
6. [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
7. [Livox SDK2](https://github.com/Livox-SDK/Livox-SDK2)
8. [Sophus](https://github.com/strasdat/Sophus)
9. [Lidar_nav2](https://github.com/Ikunio/Lidar_nav2_ws)

根目录当前没有统一的 `LICENSE` 文件。各第三方组件和子包继续遵循其各自仓库及源码中声明的许可证；分发或二次开发前请逐一核对。
