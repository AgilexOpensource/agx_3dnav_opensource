# 接入说明

本文说明把导航栈接到一台机器人上需要提供什么。机器人相关的取值全部集中在
`agx_3dnav_bringup/config/robot.yaml`（或 `robot_config:=` 指定的文件），导航包本身不需要改。

## 1. 坐标系

有两个节点把帧名写死在代码里，无法只靠参数加前缀：

| 节点 | 写死内容 |
| --- | --- |
| `FAST_LIO`（`mapping_scan:=true` 的进程内扫描） | `SensorScanGeneration` 只接收 `scan.*` 与 `scan_pipeline.target_frame`；`base_footprint_frame`、`chassis_frame`、`odom_frame` 用节点默认值 `base_footprint` / `base_link` / `odom` |
| `lio_interface` | `odom`、`base_link`、`livox_frame` |

因此导航固定使用下面这棵树：

```mermaid
graph TD
  map -->|map→odom 重定位| odom
  odom -->|FAST-LIO| base_footprint
  base_footprint -->|static z| base_link
  base_link -->|static xyz| livox_frame
```

机器人自己的 URDF 树如果也用这些帧名（不带前缀），`odom→base_footprint` 只能由一方发布：
关掉底盘里程计的 TF，由 FAST-LIO 发布；URDF 已发布 `base_footprint→base_link→livox_frame` 时，
`nav` / `mapping` 加 `static_tf:=false`。URDF 带前缀（例如 `<ns>/base_footprint`）时两棵树可以并存，
需要在 RViz 里同时看机器人模型时，再加一条 `base_footprint→<ns>/base_footprint` 的静态 TF
（前提是 `<ns>/base_footprint` 没有别的父节点）。

## 2. 机器人参数（robot_config）

| 键 | 含义 | 来源 |
| --- | --- | --- |
| `base_link_height` | `base_footprint→base_link` 的 z | 机器人 URDF |
| `lidar_xyz` | `base_link→livox_frame` 的平移 | 机器人 URDF，不要手量 |
| `livox_config` | MID360 网络配置 JSON，相对路径相对 `robot_config` 所在目录 | 空值用 `livox_ros_driver2` 自带配置 |
| `livox_auto_ip` | 为 true 时以 `livox_config` 为模板，启动驱动前自动发现雷达并填入主机与雷达 IP（`livox_auto_ip.py` 调用驱动的 `get_lidar_host`），生成到 `$ROS_HOME/agx_3dnav_bringup/livox_config.json` | 默认 true；雷达与主机网卡需在同一网段；手动指定 IP 时设为 false 并给出完整的 `livox_config` |
| `livox_interface` | 连雷达的网卡名 | 空值依次尝试本机已启用的 IPv4 网卡（192.168.1.x 与有线网卡优先） |
| `footprint` | 车体轮廓 `[[x, y], ...]`（`base_footprint` 下），写入两张代价地图 | 机器人外形，含凸出部件 |
| `nav2_params_file` | Nav2 参数文件：`nav2_diff.yaml`（差速，DWB）、`nav2_diff_mppi.yaml`（差速，MPPI）、`nav2_omni.yaml`（全向，DWB） | 底盘运动学 |
| `cmd_vel_topic` | 底盘订阅的速度话题 | 空值或 `/cmd_vel` 表示底盘直接订阅 Nav2 输出 |
| `max_linear_velocity`、`max_angular_velocity` | `cmd_vel_bridge` 的最终限幅，线速度为平面合速度 | 略高于 Nav2 参数文件的 `velocity_smoother` 上限 |

每一项都可以用同名 launch 参数覆盖（`lidar_xyz` 对应 `lidar_x/y/z`）。`static_tf.launch.py` 发布外参；
`lio.launch.py`、`mapping.launch.py`、`nav.launch.py` 已经包含它（`static_tf:=false` 关闭）。

接入新机器人时确认：

- 底盘不发布 `odom→base_footprint` TF（见第 1 节）；
- 底盘订阅 `geometry_msgs/Twist`，全向底盘响应 `linear.y`；
- 底盘的 `/odom`、`/scan` 等话题放在命名空间里，不与导航重名；
- 雷达水平正装（外参只有平移）。

根目录 `scripts/nav.sh`、`scripts/mapping.sh` 用环境变量 `NAV_ARGS` 追加 launch 参数，
`ROBOT_LAUNCH` 指定第一个标签页启动机器人本体的命令，`NAV_BRINGUP` 指定提供同名 launch 的包
（默认 `agx_3dnav_bringup`）。

## 3. 话题

| 导航内部 | 方向 | 机器人侧 | 处理方式 |
| --- | --- | --- | --- |
| `/cmd_vel` | 出 | `cmd_vel_topic` | 两者不同时由 `cmd_vel_bridge.py` 中继 + 限幅 + 超时零速 |
| `/nav_map` | 内部 | — | `map_server` 重映射 `/map→/nav_map`，Nav2 静态层同话题；默认加载 `map_dir`（`$ROS_HOME/agx_3dnav_bringup/maps`）下的 `map.yaml` |
| `/odom`、`/scan`、`/registered_scan` | 内部 | — | 由 FAST-LIO 与 `lio_interface` 产生，不使用底盘里程计 |

## 4. 启动顺序

| 顺序 | 组件 | 关键输出 | 依赖 |
| --- | --- | --- | --- |
| 1 | `static_tf` | `base_footprint→base_link→livox_frame` | — |
| 2 | `livox_ros_driver2` | `/livox/lidar`、`/livox/imu` | 主机与雷达同网段；自动发现 IP 后启动 |
| 3 | `fast_lio` | `/Odometry`、`/cloud_registered`、`/odom`、`/scan`、`odom→base_footprint` | 雷达 + 静态 TF |
| 4 | `lio_interface` | `/registered_scan`、`/registered_odometry` | FAST-LIO |
| 5 | 全局重定位 | `/localization/valid`、`/localization/map_to_odom`、`map→odom` | `/registered_scan` 与先验 PCD |
| 6 | Nav2 | 规划/控制 | `map→odom→base_footprint` 连通 + gate 放行 |

Nav2 以 `autostart=false` 启动，`localization_nav2_gate` 在 `/localization/valid`
稳定为真后调用 `/lifecycle_manager_navigation/manage_nodes`；定位丢失超过
`invalid_debounce_sec` 时再次暂停。

## 5. 建图链路

`mapping.launch.py` 的链路：

- FAST-LIO `mapping_scan:=true`：扫描、`/odom`、TF 都在同一进程内生成，扫描与 TF
  时间戳一致，避免 SLAM Toolbox 丢帧。
- 只由 SLAM Toolbox 发布 `/map`，不同时跑静态 `map_server`。
- `mapping_fastdds.xml` 提高共享内存段，减少大点云排队。

`legacy_scan:=true` 改用 `lio_interface + sensor_scan_generation +
pointcloud_to_laserscan` 三个独立节点生成扫描。

## 6. 验证清单

```bash
# 1. 环境
source scripts/env.sh
ros2 pkg prefix agx_3dnav_bringup fast_lio livox_ros_driver2 \
  global_relocalization_kiss_matcher nav2_bringup slam_toolbox

# 2. 换场地后的图资一致性（不需 ROS 环境，纯文件检查）
python3 scripts/check_map.py \
  --map ~/.ros/agx_3dnav_bringup/maps/map.yaml \
  --pcd ~/.ros/agx_3dnav_bringup/maps/map.pcd

# 3. 导航链
ros2 launch agx_3dnav_bringup lio.launch.py mode:=nav robot_config:=<yaml>
ros2 topic hz /Odometry /odom /scan
ros2 run tf2_ros tf2_echo odom livox_frame
ros2 param get /laser_mapping common.imu_sensor_qos   # 期望 True
ros2 param get /laser_mapping scan_pipeline.enabled   # 期望 True

# 4. 重定位与 Nav2（RViz 里用 2D Pose Estimate 给初值）
ros2 launch agx_3dnav_bringup relocalization.launch.py
ros2 topic echo /localization/valid
ros2 run tf2_ros tf2_echo map odom
ros2 launch agx_3dnav_bringup nav2.launch.py robot_config:=<yaml>

# 5. 速度链路（Nav2 启动后手动发一条）
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}"
ros2 topic echo <cmd_vel_topic>
```

## 7. 排查

| 现象 | 先看 |
| --- | --- |
| 没有 `/livox/lidar` | 日志里 `livox_auto_ip` 的结果：未发现雷达时检查供电、网线、主机网卡 IPv4 是否与雷达同网段，或用 `livox_interface` 指定网卡 |
| Nav2 一直 inactive | `/localization/valid` 是否为 true；`map→odom` 是否发布 |
| 底盘不动 | `robot_config` 的 `cmd_vel_topic` 是否与底盘一致；`cmd_vel_bridge` 是否收到 `/cmd_vel`；限幅是否把速度截成 0 |
| 定位或路径来回跳 | 是否有两个节点发布 `odom→base_footprint`：`ros2 topic info -v /tf` 看发布者里是否有底盘驱动；`tf2_echo map base_footprint` 会在两个位置之间跳 |
| TF 报 “multiple parents” | 底盘与 FAST-LIO 是否都发布了 `odom→base_footprint`；额外加的桥接静态 TF 是否与底盘 TF 冲突 |
| SLAM Toolbox 大量丢帧 | 是否用了 `legacy_scan:=true`；检查 `/scan` 与 TF 时间戳 |
| 点云地图保存失败 | `fastlio_mid360.yaml` 的 `map_file_path` 是否为相对路径且工作目录可写 |
| 换场地后重定位一直失败 | 先跑 `scripts/check_map.py`：墙线覆盖是否 ≥ 95%（二维墙格 0.35 m 内有三维点）；是否警告地面倾角 > 1°（地图未做重力对齐，需重建；墙线比对不支持该倾角时只作提示、不警告）；两张图是否来自同一次建图 |

## 8. 二维切片的调参

`config/scan_projector.yaml` 的 `min_height`/`max_height` 是**相对 `target_frame:
livox_frame`** 的高度，不是相对地面。当前值为 `0.2 ~ 1.0`，
换雷达安装高度或车型后应复核：

```bash
ros2 run tf2_ros tf2_echo base_footprint livox_frame   # 看雷达离地高度
ros2 topic echo --once /scan --field ranges            # 切片是否切到目标高度
```

`point_filter_num`、`blind`、`filter_size_surf` 同理会随雷达安装与场地变化。
