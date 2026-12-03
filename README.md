# agx_3dnav_opensource —— 激光建图、全局重定位与 Nav2 导航

基于 **Livox MID360 + FAST-LIO + 全局重定位（KISS-Matcher）+ Nav2** 的导航栈，以及 SLAM Toolbox
二维建图链路，环境为 Ubuntu 22.04 + ROS 2 Humble。

机器人相关的取值（雷达外参、车体轮廓、Nav2 参数、底盘速度话题）来自 `agx_3dnav_bringup` 的
`robot_config` 文件。

## 目录结构

```
agx_3dnav_opensource/
├── agx_3dnav_bringup/       launch、Nav2/建图参数、机器人适配参数 robot.yaml（详见该包 README）
├── localization/FAST_LIO/   激光惯性里程计（含 /map_save、进程内 /scan）
├── registration/
│   ├── global_relocalization_kiss_matcher/  全局重定位节点 + map→odom 广播
│   └── KISS-Matcher/        KISS-Matcher，由重定位包 add_subdirectory 编入
├── livox_ros_driver2/       MID360 驱动
├── lio_interface/           FAST-LIO → /registered_scan（重定位输入）
├── sensor_scan_generation/  被 FAST-LIO 链接的扫描生成库；legacy_scan 时独立运行
├── small_gicp/              重定位精配准库
├── scripts/                 env / mapping / nav / save_map / check_map
└── docs/                    上手教程、接入说明、依赖说明（performance/ 为建图与导航的性能评估）
```

## 构建

依赖安装见 [docs/DEPENDENCIES.md](docs/DEPENDENCIES.md)（Nav2、SLAM Toolbox、Livox-SDK2 等）。
把本仓库放到某个 colcon 工作空间的 `src/` 下（单独一个 `~/nav_ws/src/` 即可），在工作空间根目录构建：

```bash
colcon build --symlink-install --packages-up-to agx_3dnav_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
# 内存 16 GB 以下的机器：限并发，否则并行编译会被 OOM 杀掉
MAKEFLAGS=-j6 colcon build --symlink-install --parallel-workers 2 --packages-up-to agx_3dnav_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

**第一次上手（没做过 SLAM）先读 [docs/TUTORIAL.md](docs/TUTORIAL.md)。**

## 接入机器人

复制 `agx_3dnav_bringup/config/robot.yaml`，按机器人 URDF 填好外参、MID360 网络配置与底盘速度话题，
启动时传 `robot_config:=<yaml>`。默认值是通用外参，只适合台架调试。详见
[docs/INTEGRATION.md](docs/INTEGRATION.md)。

## 运行

以下命令在本仓库根目录执行，前提是底盘驱动已经在运行（订阅 `robot_config` 里的 `cmd_vel_topic`）：

```bash
source scripts/env.sh   # ROS + 工作空间 install（从本仓库向上查找）
export NAV_ARGS="robot_config:=$HOME/my_robot.yaml"
scripts/mapping.sh      # 建图：雷达/FAST-LIO + SLAM Toolbox + RViz
scripts/save_map.sh     # 保存二维地图与三维先验点云，并检查两者是否配套
scripts/nav.sh          # 定位导航：雷达与 LIO、全局重定位、Nav2 分标签页启动
```

两个启动脚本还接受 `ROBOT_LAUNCH`（第一个标签页启动机器人本体的命令）与 `NAV_BRINGUP`
（提供同名 launch 的包，默认 `agx_3dnav_bringup`）。地图（`map.yaml` + `map.pgm` + `map.pcd`）保存在
`$ROS_HOME/agx_3dnav_bringup/maps`（默认 `~/.ros/...`），`MAP_DIR=` 与 launch 参数 `map_dir:=`
可换目录；地图属于现场数据，不在仓库里。

单进程入口：

```bash
ros2 launch agx_3dnav_bringup nav.launch.py robot_config:=$HOME/my_robot.yaml
ros2 launch agx_3dnav_bringup mapping.launch.py robot_config:=$HOME/my_robot.yaml
```

### 全局重定位

**开机定位需要人工给初值**：启动后在 RViz 用 **2D Pose Estimate** 大致点出机器人的位置和朝向，
节点以它为初值做 GICP 跟踪，连续 3 次成功后发布 `/localization/valid=true`，Nav2 随后启动。

KISS-Matcher 无初值全局配准是辅助手段：开机时也会尝试，跟踪连续失败后用于恢复，候选同样要经过
GICP 校验和多窗口一致性确认。短时间累积的稀疏扫描与先验点云之间的特征对应往往不足，因此不要依赖它
完成开机定位。详见 [docs/TUTORIAL.md](docs/TUTORIAL.md) 2.4 节。

## 数据流

```mermaid
flowchart LR
  L[MID360] --> F[FAST-LIO]
  F -->|/Odometry /cloud_registered| I[lio_interface]
  F -->|/odom /scan TF odom→base_footprint| N[Nav2]
  I -->|/registered_scan| R[全局重定位]
  R -->|/localization/valid| G[lifecycle gate]
  R -->|/localization/map_to_odom| T[map→odom 广播]
  G -->|manage_nodes| N
  N -->|/cmd_vel| B[cmd_vel_bridge（可选）]
  B -->|cmd_vel_topic| C[底盘]
  M[map_server] -->|/nav_map| N
```

## 接入要点

- **导航坐标系固定**：`map / odom / base_footprint / base_link / livox_frame`，FAST-LIO 与
  `lio_interface` 把帧名写死在代码里，不能加前缀。与机器人 URDF 树的衔接见
  [docs/INTEGRATION.md](docs/INTEGRATION.md)。
- **外参来自机器人 URDF**，写进 `robot_config`，见 [docs/INTEGRATION.md](docs/INTEGRATION.md)。
- **`/cmd_vel` 与底盘话题不同时**：`robot_config` 的 `cmd_vel_topic` 非空即启动 `cmd_vel_bridge`，
  带限幅与超时零速。
- **地图统一 `/nav_map`**：`map_server` 重映射，Nav2 静态层与 RViz 都订阅该话题。

## 扩展点

| 想做的事 | 改哪里 |
| --- | --- |
| 接入新机器人 | 写一份 `robot_config`，或在 launch 上传同名参数 |
| 换地图/先验点云 | `map_dir:=`（一套地图的目录），或 `map:=`、`prior_pcd_file:=` 单独指定 |
| 换重定位算法 | 新 launch 里替换 `global_relocalization_kiss_matcher` 节点，保留 `/localization/valid` 与 `/localization/map_to_odom` 接口 |
| 调 Nav2 | `robot_config` 的 `nav2_params_file` 指向的文件：`config/nav2_diff.yaml`（差速）、`nav2_diff_mppi.yaml`、`nav2_omni.yaml`（全向） |
| 换切片参数 | `config/scan_projector.yaml`（顶层键必须保持 `Pointcloud2d_3d`） |
| 多机器人 | 目前一个 ROS 图只跑一套导航；如需并行，先给导航话题/TF 加前缀并同步改 `lio_interface` 与 `sensor_scan_generation` |

## 已知限制

- 导航侧话题与 TF 是全局的，暂不支持多实例。
