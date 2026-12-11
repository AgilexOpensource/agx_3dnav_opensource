# 零基础上手指南：把导航栈从"能启动"跑到"能导航"

这份文档假设你**没做过 SLAM**。目标不是讲理论，而是让你按阶段推进，每一阶段都有一个明确的
绿灯标准——达到了才进下一步，不达到就按该阶段的红灯表排查。所有命令都在本仓库根目录执行。
下文的 `<yaml>` 指你为机器人写的 `robot_config`（见 [INTEGRATION.md](INTEGRATION.md)）。

---

## 1. 心智模型：这套栈到底在干什么

先说最容易被绕晕的地方：**你的系统里有两张"地图"，用途完全不同。**

| | 三维点云 `map.pcd` | 二维栅格 `map.yaml` + `map.pgm` |
| --- | --- | --- |
| 数据形态 | 几百万个带坐标的点 | 一张灰度图片，每像素 5 cm |
| 谁用 | 重定位节点（全局搜索 + GICP） | Nav2 的规划器与代价地图 |
| 回答什么问题 | "我在这栋楼的哪个位置？"（粗，米级） | "从 A 到 B 怎么走不撞墙？"（细，厘米级） |
| 怎么产生 | 建图时 FAST-LIO 累积 | 建图时 slam_toolbox 累积 |

两条链路：

```mermaid
flowchart LR
  subgraph 建图[阶段 A：建图（只需做一次）]
    L1[MID360 点云] --> F1[FAST-LIO] --> P1[map.pcd]
    F1 --> S1[/scan + odom/] --> ST[slam_toolbox] --> G1[map.pgm/yaml]
  end
  subgraph 运行[阶段 B：日常运行]
    L2[MID360 点云] --> F2[FAST-LIO] --> O2[odom 里程计]
    F2 --> K[全局搜索<br/>用 map.pcd 比对] --> MO[map → odom]
    O2 --> MO
    MO --> N[Nav2<br/>用 map.yaml 规划]
    N --> C[cmd_vel] --> D[底盘]
  end
```

一句话：**FAST-LIO 提供"我走了多远"（里程计，会漂），全局重定位用先验点云把"我到底在哪"
（重定位）纠正回来，Nav2 拿纠正后的位置在二维栅格上规划。** 缺任何一环，导航都会表现为
"机器人以为自己在这儿，其实在那儿"。

---

## 2. 六个必须懂的概念（对着你的数据讲）

### 2.1 TF 树：`map → odom → base_footprint → base_link → livox_frame`

ROS 里"某个坐标系下的坐标"必须靠 TF 树换算。你的树有五层，**每层由不同的程序发布**：

| 变换 | 谁发 | 含义 | 特点 |
| --- | --- | --- | --- |
| `map → odom` | `map_odom_tf_broadcaster`（重定位成功后） | 修正里程计累积误差 | 会突跳，这是正常的 |
| `odom → base_footprint` | FAST-LIO 进程内 `SensorScanGeneration` | 机器人相对起点的位姿 | 连续、平滑、慢慢漂 |
| `base_footprint → base_link` | `static_tf.launch.py` | 地面到车体中心的高度 | 常量，来自 URDF |
| `base_link → livox_frame` | `static_tf.launch.py` | 雷达安装位置 | 常量，来自 URDF |

**为什么 `odom → base_footprint` 由 FAST-LIO 发而不是底盘发？** 因为底盘轮式里程计在没有
打滑时还行，一打滑就废；激光雷达测的是真实几何位移。这也是把 `SensorScanGeneration`
塞进 FAST-LIO 进程内的原因——扫描和 TF **同一时间戳**打出，Nav2 做 costmap 时不会因为
时间不同步而把点云糊掉。

⚠️ 导航用的是无前缀的固定帧名（FAST-LIO 源码里硬编码）。机器人 URDF 如果也有
`odom → base_footprint`，同一个 frame 会有两个父节点；URDF 带前缀（如 `<ns>/base_footprint`）时
两棵树可以并存、默认**不连接**。详见 [INTEGRATION.md](INTEGRATION.md) 第 1 节。

### 2.2 点云不是激光扫描

MID360 一次给你几万个三维点。但 Nav2 的代价地图只吃 `sensor_msgs/LaserScan`——二维、
一个平面、360 个角度值。所以要"切片"：

```
/cloud_registered  ──(取 z 在 [0.2, 1.0] m 之间的点)──▶  /scan
```

`min_height / max_height` 是**相对于 `livox_frame`**（雷达自身）的，写在
`config/scan_projector.yaml`。这两个值决定了"哪些高度的东西算障碍物"：

- 太低（< 0.1）→ 把地面噪点当地板，机器人以为处处有墙；
- 太高（> 1.2）→ 桌子腿、椅子横档被忽略，机器人直接撞上去；
- 雷达离地高度 = `base_link_height` + `lidar_xyz` 的 z。以离地 0.19 m 为例，
  0.2–1.0 m 覆盖的是地面以上约 0.39–1.19 m，正好是桌沿、门框、人腿的高度。

### 2.3 里程计漂移是物理事实，不是 bug

激光里程计靠相邻两帧点云的几何匹配推位移。匹配本身很准（厘米级/帧），但**误差会累积**：
走 100 m 后可能偏 0.5 m，转几十个弯后朝向可能偏 10°。这就是为什么要重定位。

### 2.4 重定位 = 把 `map → odom` 掰回来

重定位节点做的事：拿当前几秒累积的点云，去 `map.pcd` 里找"这段形状最像哪儿"（先用
KISS-Matcher 做无初值全局粗配准，再用三级 GICP 精配准）。找到后算出 `map → odom`，从此 `map`
坐标系下的机器人位姿就是准的。里程计本身没被修改，只是被"加上了一个偏移"。

你的配置里几个关键数（`global_kiss_matcher_relocalization.yaml`）：

- `initial_confirmation_count: 3` —— 要用 **3 个不同的扫描窗口**都匹配到同一位置才认账，
  挡住走廊这类对称场景里的错误候选；
- `gicp_min_consecutive_successes: 3` —— 确认后还要连续 3 次 GICP 成功才发 valid；
- `initial_result_max_translation_delta: 2.0` —— 首次修正允许一次 2 m 的大跳，之后收紧到 0.5 m；
- `loop.num_inliers_threshold: 10` —— KISS-Matcher 候选至少要有这么多内点才会被采用；
- `use_global_initialization: true` —— 默认开机就自己找；设 false 则退回"等 /initialpose"。

**开机定位需要人工给初值**：在 RViz 里用 **2D Pose Estimate** 点出机器人大致的位置和朝向，
节点以它为初值直接进入 GICP 跟踪，连续 3 次成功后发 valid。节点启动后也会同时尝试 KISS-Matcher
无初值全局搜索（`use_global_initialization: true`），它主要用于跟丢后的恢复。

KISS-Matcher 依赖特征对应。几秒内累积的扫描点云较稀疏，与先验点云匹配出的内点数常常达不到
`loop.num_inliers_threshold`，因此开机时别等它自己定位，直接给初值。初值只需大致准确
（偏差在 `initial_result_max_translation_delta` / `initial_result_max_rotation_delta` 以内），
GICP 会把它修正到地图分辨率级别。

### 2.5 Nav2 要什么

Nav2 只关心三件事：**一张静态地图**（`/nav_map`）、**当前位姿**（`map → base_footprint`
这条 TF 链要通）、**速度指令通道**（发 `/cmd_vel`）。所以启动顺序必须是"TF 链先通，Nav2
后起"——脚本里 `+14s` 才起 Nav2 就是这个原因。

### 2.6 为什么用 `save_to_pcd` 存点云而不是 `pcd2pgm`

`pcd2pgm` 把点云压成二维栅格，会丢掉高度信息，重定位精度会掉。你们这套的做法是：
三维建图交给 FAST-LIO 直接存 `.pcd`（供重定位），二维建图交给 slam_toolbox 存 `.pgm`
（供 Nav2）。两条数据来自同一次建图。

---

## 3. 上机四阶段

**不要一上来就 `nav.sh`。** 分四步，每步都有绿灯标准。

### 阶段 0：只有底盘，确认坐标系没冲突

```bash
# 启动机器人本体（底盘驱动、robot_state_publisher 等），命令取决于你的机器人
# 另开终端
ros2 run tf2_tools view_frames        # 生成 frames.pdf，看树结构
```

✅ **绿灯**：机器人自己的 TF 链完整，没有两个父节点警告；底盘订阅的速度话题与
`robot_config` 的 `cmd_vel_topic` 一致。

❌ **红灯**：`TF_OLD_DATA` 刷屏 → 底盘没发 TF 或时间戳用了 sim time，先解决底盘，别往下走。

### 阶段 1：雷达 + FAST-LIO，只验证点云对不对

```bash
# 终端 1：机器人本体保持运行
# 终端 2（注意先 source 环境）
source scripts/env.sh
ros2 launch agx_3dnav_bringup lio.launch.py mode:=nav robot_config:=<yaml>
```

RViz 里加三个显示：`/cloud_registered`（PointCloud2）、`/Odometry`（Odometry）、TF。

✅ **绿灯**：
1. 点云贴在墙上，**没有重影**（重影 = 雷达外参错或时间不同步）；
2. 手推机器人走一圈，`/Odometry` 轨迹与实际路径形状一致，回到原点时误差 < 5 cm；
3. `ros2 topic hz /scan` ≈ 10 Hz 且角度范围满 360°。

❌ **红灯**：
- 点云整体倾斜 → `base_link → livox_frame` 的 roll/pitch 不对（URDF 提取有误）；
- 快速转头时点云撕裂 → 雷达与 IMU 时间戳单位/偏移不对，看 `preprocess.timestamp_unit`
  （默认微秒）与 `common.time_offset_lidar_to_imu`（默认 0）；
- 点云漂浮在墙外 0.2 m → 外参平移错了，重新核对机器人 URDF 里 `base_link` 到雷达的平移；
- `/scan` 只有一半角度 → 切片高度把地面切进去了，`/scan` 大半是地板回波被过滤，调
  `min_height`。

**这一步必须过，否则后面全是错的。** 这是新手最容易跳过、也最容易浪费两天的一步。

### 阶段 2：建图（场地变了必须先做这一步）

**换场地时，二维栅格和三维点云必须一起重建。** 只换其中一张的后果是"机器人用旧楼的点云
定位、用新楼的栅格规划"——表现为定位日志看起来正常，但路径总是绕着看不见的墙走，极难排查。
地图目录（默认 `~/.ros/agx_3dnav_bringup/maps`）里的 `map.*` 是上一次建图的数据，到新场地后全部作废；
多个场地用 `MAP_DIR=` 分目录保存，导航时用 `map_dir:=` 选择。

```bash
NAV_ARGS="robot_config:=<yaml>" scripts/mapping.sh
```

这个脚本开一个建图标签页（FAST-LIO + slam_toolbox + RViz）；设了 `ROBOT_LAUNCH` 时先开一个
机器人本体的标签页。
建图期间**没有重定位**，`map` 坐标系原点就是你按下启动那一刻的车体位置。

**走路方式直接决定地图质量**，按这几条来：

1. **速度 0.2–0.3 m/s**，转弯更慢。激光里程计最怕快速旋转，转快了会丢帧、地图撕裂。
2. **必须走回环**：走一圈要回到走过的地方再原路返回，slam_toolbox 靠回环把累积误差拉平。
   只走一条直线不回头，地图末端会明显歪。
3. **覆盖所有将来要导航的区域**，包括目的地的门口——地图边缘 1 m 内不要当终点。
4. **别在纯白墙、玻璃幕墙、自动门前久留**。激光打上去没有回波，那里必然出现"鬼影"或空洞。
   玻璃是硬伤，只能贴反光贴、放纸箱或加反光板，软件解决不了。
5. **人群少的时候建图**。走动的人会被写进地图变成永久障碍，以后导航会莫名绕路。
6. **起点选在有特征的地方**（门口、墙角、家具旁），别选在长走廊正中——以后每次重定位都要
   从这个区域开始匹配，特征越多越容易成功。

走完停稳，**先别关任何终端**，另开一个终端执行：

```bash
scripts/save_map.sh
```

它做四件事：把旧地图整套移到 `backup/<时间戳>/`、存二维栅格到地图目录的 `map.yaml`、请求 `/map_save`
存三维点云并移到同目录的 `map.pcd`、最后跑一致性检查。

✅ **绿灯**（脚本最后会打印结论）：

```
结论：通过，二维地图与三维先验点云配套。
```

同时用眼睛确认地图目录的 `map.pgm`：墙是清晰连续的黑线，没有大面积糊成灰，没有"同一面墙两条线"。

❌ **红灯**：

- `错误：二维地图上只有 xx% 的墙在三维点云里找得到` → 两张图对不上。先确认 FAST-LIO
  是这趟建图前才启动的：`/map_save` 写出的是**FAST-LIO 本进程从启动到现在累积的全部点**，
  如果这个进程在你摸索、试走、甚至上一趟建图时就已启动，点云里会混进别的区段。
  处置办法是重启 `mapping.sh`（新进程 = 干净累积），重新走一遍再存。
  另一个可能是 `map_saver_cli` 存到了别的地图文件，检查地图目录里 `map.pgm` 的修改时间。
- `警告：只有 xx% 的点云落在二维地图范围内` → 正常，只是雷达隔着门窗看到了地图外的结构。
  `save_map.sh` 每次都会把先验点云裁到地图已知区域外扩 1 m：这些点重定位用不上，
  还会让配准变慢、增加误匹配的机会。
  想手工重做一次：
  `python3 scripts/check_map.py --map <yaml> --pcd <pcd> --crop-out <pcd> --crop-margin 1.0`。
- `错误：二维地图全是未知区域` → slam_toolbox 没收到 `/scan`，回阶段 1 检查切片。
- `错误：点云为空` → FAST-LIO 的 `pcd_save.pcd_save_en` 是 false，或建图期间没动过。
- 点云高度跨度 > 30 m → 定位发散过，通常是有过快速旋转或长走廊段，重走一遍。

**为什么要检查而不用眼睛看**：栅格图是俯视图，点云是三维的，人眼很难判断"这张图的范围
和那段点云是否对齐"。`check_map.py` 看的是**二维地图上每个墙格 0.35 m 内是否有三维点**，
要求 ≥ 95%（0.35 m ≈ FAST-LIO 地图体素 0.3 m）。同时报告 0.15 m 内的覆盖，低于 95% 只给警告——
大场地里二维 SLAM 与三维 LIO 各自有累积误差，配套的地图这一项也可能明显偏低。它不看点云范围，雷达看到的远场不扣分；
墙线比对的高度带按水平地面和拟合出的地面平面各算一次：拟合平面的覆盖不比水平地面差就用它，地图整体倾斜也不影响判断（但会单独警告）；
地面点太少导致拟合明显偏斜、覆盖反而更低时，改按水平地面比对，也不报倾斜。

### 阶段 3：重定位，确认"机器人知道自己在哪"

```bash
NAV_ARGS="robot_config:=<yaml>" scripts/nav.sh   # 分标签页按顺序自动启动
```

RViz 打开、点云出来后，**在 RViz 里点 `2D Pose Estimate`，在图上大致点出机器人的真实位置和朝向**
`/localization/valid` 变 true 后 Nav2 才会起来。

✅ **绿灯**（依次检查，前一条没过别检查后一条）：

```bash
ros2 run tf2_ros tf2_echo map base_footprint   # 位姿合理，且随移动连续变化
ros2 topic echo /localization/valid            # data: true
```

然后手推机器人走 5 m 再回原处，`map → base_footprint` 应回到出发值附近（误差 < 0.3 m）。

❌ **红灯**：
- 日志一直 `Waiting for an RViz /initialpose` → 你没点 2D Pose Estimate，或者点的位置
  离真实位置超过 2 m；
- 日志刷 `overlap` 不足 / `inlier ratio` 低 → 先验点云和当前场景没重叠。站在建图时
  走过的地方重新定位；或者先验 PCD 根本不是这个场地的；
- `map → odom` 每秒剧烈抖动 → 匹配不稳定，先确认阶段 1 的点云质量，再考虑把
  `initial_confirmation_count` 从 3 提到 5。

### 阶段 4：Nav2 单点导航

RViz 里用 `2D Goal Pose` **先点一个 2 m 内的目标**，成功了再点 5 m、10 m 的。

✅ **绿灯**：机器人沿全局路径走，遇障碍重规划，到达目标误差 < 0.2 m。
默认的 `nav2_diff.yaml` 允许倒车（`min_vel_x: -0.26`），目标在身后时可能直接倒着走过去；卡住后的恢复行为
`BackUp` 也会短距离倒车 0.3 m。到点判定为位置 3.5 cm、朝向 10°
（`general_goal_checker` 的 `xy_goal_tolerance` / `yaw_goal_tolerance`）。

❌ **红灯**：
- 规划出路径但原地不动 → `ros2 topic echo /cmd_vel` 有数据但底盘话题没数据 →
  `robot_config` 的 `cmd_vel_topic` 没填或填错；
- 一动就报 `costmap` 障碍 → 切片高度把地面切进去了，回阶段 1 调 `min_height`；
- 路径贴墙走然后卡住 → 调 Nav2 参数文件（`robot_config` 的 `nav2_params_file`）里 costmap 的 `inflation_radius`
  （默认偏保守）。

---

## 4. 现象 → 病因速查

| 现象 | 最可能的原因 | 先查什么 |
| --- | --- | --- |
| 点云重影/拖尾 | 外参错或雷达与 IMU 时间不同步 | 外参文件；`fastlio_mid360.yaml` 的 `preprocess.timestamp_unit` 与 `common.time_offset_lidar_to_imu` |
| 静止时点云缓慢漂移 | IMU 零偏未收敛 | 静止 30 s 后再看，仍漂则检查 IMU 是否真的在发 |
| 走直线却报转向 | 外参 yaw 错 | `base_link → livox_frame` 的 yaw |
| `/scan` 空隙大 | `min_height/max_height` 不合理 | `config/scan_projector.yaml` |
| 重定位一直失败 | 初始位姿没给 / 先验云不匹配 | RViz 2D Pose Estimate；先验 PCD 来源 |
| `map→odom` 突跳且频繁 | 匹配不稳定 | 提高 `initial_confirmation_count` |
| 导航不动 | cmd_vel 没送到底盘 | `/cmd_vel` 与 `cmd_vel_topic` 是否都有数据 |
| 机器人"看见"不存在的墙 | 玻璃/镜面/地面反光 | 物理处理，软件无解 |

---

## 5. 只调这五个参数，按这个顺序

1. **`config/scan_projector.yaml` 的 `min_height / max_height`** —— 影响最大，每次换车或
   换雷达安装高度必调。
2. **`robot_config` 的外参** —— 只有换车才动，务必从 URDF 抄，不要手量。
3. **`global_kiss_matcher_relocalization.yaml` 的 `initial_confirmation_count`** —— 重定位
   抖动时加，反之降（1 = 最快但最容易被走廊骗）。
4. **Nav2 参数文件的 `inflation_radius`** —— 路径太贴墙就加大。
5. **`velocity_smoother` 的 `max_velocity`** —— 底盘换成更快的时候才动。

**不要动** `fastlio_mid360.yaml` 里的滤波/迭代参数。默认值已按 MID360 调好，改了大概率
是"看起来更平滑，实际漂得更快"，而且很难回溯。真要调，一次只改一个参数、走同一条路线
对比两次结果。

---

## 6. 想深入的话按这个顺序看

1. `docs/INTEGRATION.md` —— 话题/TF/时序的完整对照表，出问题时的第一现场；
2. `src/registration/global_relocalization_kiss_matcher/src/global_kiss_matcher_relocalization.cpp`
   —— 重定位状态机（等待初始位姿 → 全局搜索 → 确认 → 跟踪 → 丢失恢复），读这个能明白
   所有日志的含义；
3. `src/localization/FAST_LIO/src/laserMapping.cpp` —— LIO 主循环，重点是 `h_share_model`
   与 `publish_frame_world`；
4. `docs/performance/` 的性能评估文档 —— 有建图与导航的精度/耗时数据，可以作为基线。
