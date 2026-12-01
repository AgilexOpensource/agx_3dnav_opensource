# agx_3dnav_bringup

导航栈的启动与参数包：MID360 + FAST-LIO 建图、全局重定位、Nav2 导航。机器人相关的取值
（外参、车体轮廓、Nav2 参数、底盘速度话题）来自 `robot_config` 文件；雷达 IP 启动时自动发现。

## 机器人适配

| 事项 | 做法 |
| --- | --- |
| 导航坐标系 | 固定 `map / odom / base_footprint / base_link / livox_frame` |
| 外参 | `robot_config` 的 `base_link_height`、`lidar_xyz`，由 `static_tf.launch.py` 发布 |
| 雷达网络 | 启动时自动发现雷达并填入主机与雷达 IP（`livox_auto_ip`），模板为 `livox_config`，空值用驱动自带配置 |
| 底盘 | `robot_config` 的 `footprint` 写入代价地图，`nav2_params_file` 按运动学选 Nav2 参数（差速 / 全向）|
| 底盘速度 | Nav2 发布 `/cmd_vel`；`robot_config` 的 `cmd_vel_topic` 非空时由 `cmd_vel_bridge.py` 限幅、超时零速后转发 |
| 地图话题 | `map_server` 重映射到 `/nav_map`，Nav2 参数文件的静态层与之对齐 |
| 启动顺序 | FAST-LIO → LIO 接口 → 重定位（KISS-Matcher）→ Nav2（gate 等重定位有效后才拉起） |

接入自己的机器人：复制 `config/robot.yaml`，按机器人 URDF 填好后传 `robot_config:=<yaml>`；
也可以用同名 launch 参数逐项覆盖（`base_link_height`、`lidar_x/y/z`、`livox_config`、`livox_auto_ip`、`livox_interface`、`footprint`、
`nav2_params_file`、`cmd_vel_topic`、`max_linear_velocity`、`max_angular_velocity`）。

## 目录

```
agx_3dnav_bringup/
├── launch/
│   ├── robot_config.py          robot_config 读取与参数覆盖（被下面所有 launch 复用）
│   ├── static_tf.launch.py      base_footprint→base_link→livox_frame
│   ├── lio.launch.py            livox + FAST-LIO（nav / mapping 两种模式）
│   ├── relocalization.launch.py 全局重定位（KISS-Matcher）+ map→odom 广播
│   ├── nav2.launch.py           Nav2 + map_server + gate + 可选 cmd_vel 桥 + RViz
│   ├── nav.launch.py            导航总入口（含上述全部）
│   └── mapping.launch.py        建图：LIO + SLAM Toolbox + RViz
├── config/
│   ├── robot.yaml               机器人适配参数（通用外参，接入时替换）
│   ├── fastlio_mid360.yaml      FAST-LIO 参数（map_file_path 为相对路径）
│   ├── scan_projector.yaml      点云→激光的切片参数（顶层键必须仍是 Pointcloud2d_3d）
│   ├── nav2_diff.yaml           Nav2 参数：差速，DWB（默认）
│   ├── nav2_diff_mppi.yaml      Nav2 参数：差速，MPPI
│   ├── nav2_omni.yaml           Nav2 参数：全向，DWB
│   ├── slam_toolbox_params.yaml 建图参数
│   └── mapping_fastdds.xml      建图用 Fast DDS 共享内存配置
├── rviz/                        nav2.rviz（已禁用 RobotModel）、slambox.rviz
└── scripts/
    ├── cmd_vel_bridge.py        速度中继 + 限幅 + 看门狗
    ├── livox_auto_ip.py         启动驱动前自动填主机与雷达 IP
    └── localization_nav2_gate.py 用 /localization/valid 控制 Nav2 生命周期
```

## 地图

地图是现场数据，不放在包内。一个地图目录存一套配套的地图：`map.yaml` + `map.pgm`（二维栅格，
Nav2 规划）与 `map.pcd`（三维先验点云，全局重定位）。默认目录为
`$ROS_HOME/agx_3dnav_bringup/maps`（未设 `ROS_HOME` 时为 `~/.ros/...`），用 `map_dir:=` 换一套；
仓库根目录的 `scripts/save_map.sh` 写入同一目录（`MAP_DIR=` 指定），覆盖前把旧的一套移到 `backup/<时间戳>/`（也可直接作为 `map_dir`）。

## 常用命令

```bash
# 定位导航（推荐分步，便于定位问题）
ros2 launch agx_3dnav_bringup lio.launch.py mode:=nav robot_config:=/path/robot.yaml
ros2 launch agx_3dnav_bringup relocalization.launch.py
ros2 launch agx_3dnav_bringup nav2.launch.py rviz:=true robot_config:=/path/robot.yaml

# 或者一条命令拉起整条链
ros2 launch agx_3dnav_bringup nav.launch.py robot_config:=/path/robot.yaml

# 建图
ros2 launch agx_3dnav_bringup mapping.launch.py robot_config:=/path/robot.yaml
```

常用参数：

- `robot_config:=/path/robot.yaml`：机器人适配参数，空值用本包 `config/robot.yaml`。
- `map_dir:=/path/site_a`：换一套地图（目录下的 `map.yaml` 与 `map.pcd`）。
- `map:=/path/map.yaml`、`prior_pcd_file:=/path/map.pcd`：单独指定二维地图或先验点云，优先于 `map_dir`。
- `legacy_scan:=true`：建图改用 `lio_interface + sensor_scan_generation + pointcloud_to_laserscan` 生成扫描。
