# 导航期间 RViz 卡顿排查与修复

2026-11-18，按用户反馈仅排查导航期间的 RViz 画面卡顿。入口为 `lidar_nav.sh`。已验收的建图参数、点云密度、Nav2 控制频率、速度、避障和重定位判定阈值保持原值。

## 实机证据

- 原导航通过世界点云、LIO 中继、扫描生成、点云转激光等跨进程链路生成 `/scan` 和 `odom -> base_footprint`。20 秒只读采集中，扫描延迟 P95 为 2953 ms，最长接收间隔为 3119 ms；里程计 TF 最长间隔为 2337 ms。RViz 日志有 Message Filter 队列满及 TF 等待丢帧，控制器日志未见控制循环超时。
- 原始 IMU 仍约为 200 Hz，延迟 P95 约 1 ms；FAST-LIO 的诊断却显示已接收的最新 IMU 落后约 1.3 秒。仅接入进程内扫描后，仍能复现扫描延迟 P95 约 1612 ms。调整导航 IMU 接收 QoS 后，这种积压在本次复测中消失。结果指向完整点云传输负载下的 IMU 接收排队；尚未通过 DDS 报文跟踪区分补发与历史队列的具体影响，不能靠提高 RViz 帧率解决。
- 导航进程未加载已经用于建图的 64 MiB Fast DDS 共享内存配置。默认小共享内存段不适合当前完整点云；但单独改传输配置也未消除上述 IMU 积压。
- 导航 RViz 同时启用了两个 `/map` 显示，重复绘制同一地图。DDS 图中还能发现 `map_server` 和另一设备的 `ptsf_back_end` 同时发布 `/map`，存在订阅到其他地图的可能。

## 修改

1. `open_lidar.launch.py mode:=nav` 开启 FAST-LIO 进程内扫描，直接输出完整点云生成的 `/scan`、`/odom` 和对应 TF，取消导航中的独立扫描生成及点云转激光进程。保留原 LIO 接口，为全局重定位继续提供相同坐标定义、相同密度的 `/registered_scan`。
2. 新增 `common.imu_sensor_qos` 参数，默认 `false`。仅导航启动时覆盖为 `true`，采用 Best Effort、Volatile、Keep Last 2000 的 IMU 接收队列，避免等待可靠传输补发。没有增加 IMU 抽样或修改时间戳；建图继续使用原有 QoS。Best Effort 在传输丢失时不补发，因此仍需以运动实测检查定位效果。
3. 导航不再累计用于保存的三维 PCD 地图；FAST-LIO 的局部匹配地图仍正常更新。已有建图入口保留保存地图功能和原配置。
4. `lidar_nav.sh` 的四个标签页统一加载 `mapping_fastdds.xml`，64 MiB 共享内存段、2048 接收队列并保留 UDP；用户明确设置的 `FASTRTPS_DEFAULT_PROFILES_FILE` 优先。
5. 本机导航 map_server、全局代价地图静态层和 RViz 统一使用 `/robot1/map`，避开共享 `/map` 的其他发布者。地图文件、分辨率和坐标系不变。自定义地图订阅工具需相应选择 `/robot1/map`。
6. RViz 只保留一个底图显示，完整地图消息队列深度改为 1；全局、局部代价地图及增量更新显示继续保留，渲染帧率仍为 30。

## 验证结果

使用实时雷达和 IMU，在 `/navigation_validation/*` 隔离话题运行修改后的前端、原 LIO 点云中继和原点云投影器。原导航继续运行；测试未发布底盘指令或导航目标。30 秒采集结果如下，包含完整点云订阅及跨进程传输负载：

| 指标 | 修改后 |
| --- | --- |
| 扫描接收频率 | 9.97 Hz |
| 扫描时间戳延迟 P95 / 最大值 | 22.3 / 26.9 ms |
| 扫描接收间隔 P99 / 最大值 | 109.8 / 197.7 ms |
| 扫描 / 里程计 / TF 数量 | 各 289 帧 |
| TF 等待超过 1 秒 | 0 帧 |
| 重定位点云延迟 P95 / 最大值 | 26.5 / 438.6 ms |
| 原点云投影器对照 | 280 帧全部一致，最大距离误差 0 |
| LIO 点云坐标及点数对照 | 279 帧全部一致，最大坐标误差 0 |

重定位点云仍有一次较长传输延迟，扫描和 TF 未随之停顿。以上是前端、传输及投影的一致性验证，不代替重新启动后 RViz 的实际显示检查和长时间运动定位验收。

启动描述验证同时检查：导航不重复生成扫描或 TF、重定位中继保留、建图默认启动参数一致，以及地图话题重映射一致。原有 19 个 C++ 回归用例覆盖点时间、地图累积、异步发布和扫描投影。

另行执行传感器包的全量检查时，`cpplint` 检出已有的 11 项行长及头文件顺序问题；`xmllint` 因无法下载 ROS package schema 未能完成校验。这两项不计入上述 C++ 用例通过数，本轮未修改该包源码。

## 启用

先退出旧的导航、雷达和 RViz 标签页，避免残留节点重复发布。重新打开一个终端运行：

```bash
bash /home/agilex/robot1_lite_nav_ws/src/lidar_nav.sh
```

仅重开 RViz 不会切换 FAST-LIO 的 IMU QoS、进程内扫描和 DDS 配置。可在新终端加载工作空间环境后检查：

```bash
ros2 param get /laser_mapping common.imu_sensor_qos
ros2 topic hz /scan
ros2 topic info /robot1/map --verbose
ros2 run tf2_ros tf2_echo odom livox_frame
```

预期 IMU 参数为 `true`，扫描接近雷达的 10 Hz，`/robot1/map` 由本机 map_server 发布，TF 持续更新。RViz 加载本工作空间的 `nav2.rviz`；此前手工保存的 RViz 配置仍可能订阅旧 `/map` 或保留重复显示。
