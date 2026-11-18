# 建图卡顿排查与优化

本次检查沿 `lidar_mapping.sh` 的实机建图链路进行。`lidar_nav.sh` 是已有地图的定位导航入口。

## 发现的问题

1. **MID360 逐点时间被错误估算。** 驱动 `Lddc::InitPointcloud2Msg()` 已发布 FLOAT64 类型的 `timestamp`，单位为绝对纳秒。原来的 `Preprocess::mid360_handler()` 没有读取这个字段，而是用方位角和假定转速推算采样时间。MID360 的非重复扫描不满足这个假设；错误的一帧结束时间会影响 IMU 等待、去畸变及下游 TF。该分支也没有执行 `point_filter_num: 2`，实际处理的点数高于配置预期。
2. **定期过滤整张三维地图会阻塞里程计。** 原代码每 20 帧重新对全部累计点云运行 `pcl::VoxelGrid`，与 FAST-LIO 的点云、IMU、里程计处理共用单线程执行器。10 Hz 下约每两秒出现一次额外整图计算，开销随地图增大。
3. **建图入口启动了两个 RViz 和旧地图服务器。** 雷达驱动启动一个 RViz，最后的导航 launch 再启动一个 RViz、静态 map_server 和等待重定位状态的 Nav2。map_server 与 SLAM Toolbox 同时发布 `/map`，可能出现旧地图与新地图混用。
4. **下游处理量偏大。** `dense_publish_en: true` 会把稠密点云经 LIO 接口、坐标变换、点云转激光链路继续传递；`/Laser_map` 的全图序列化也可能随地图增大。关闭位置调试日志后，原代码仍每帧写入并刷新 `mat_pre.txt`。
5. **大点云超过了默认共享内存容量。** 实机 Fast DDS 2.6.12 的共享内存文件约 549408 字节（含管理开销），对应约 512 KiB 的数据段。约 11500 点、48 字节/点的稠密点云数据本身就约 552000 字节。官方说明指出，共享内存段接近或小于单条消息时有较高的数据丢失风险：[Fast DDS 2.6 共享内存说明](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html)。实测中间链路出现约 1.7 秒排队，里程计 TF 最长约 2.3 秒不更新。

2026-11-18 10:09 启动的日志提供了实际异常证据：

- `~/.ros/log/async_slam_toolbox_node_9092_1794967755496.log` 有 39 条 TF Message Filter 丢帧记录。
- `~/.ros/log/rviz2_9152_1794967757700.log` 有 33 条队列满丢帧记录。
- 对应 launch 日志记录了两个 RViz 进程，以及 map_server 加载旧的 `map.pgm`。

这些日志证明存在 TF 等待和丢帧，但不足以单独确定每次停顿的原因。当前 Humble 的 `tf2_ros::MessageFilter` 会把等待 TF 的异常也归为 `OutTheBack`，因此日志中的 “earlier than all the data in the transform cache” 不能直接证明缓存时长不足。需要结合实机 TF、话题延迟复核。

## 已修改的行为

- MID360 从驱动逐点时间戳计算相对毫秒时间，检查非法坐标、线号和时间。默认 `point_filter_num: 1`，保留全部有效点；其他抽点步长仍可配置，并保留末点。没有驱动时间戳时明确报错并跳过该帧。
- 三维保存地图采用体素哈希增量更新，独立工作线程依次处理每一帧保存数据。保存、全图序列化和磁盘写入不占用扫描匹配线程，也不复制整张地图来生成快照。`/map_save` 使用独立回调组，保存完成后仍返回真实结果。旧的 `pcd_save.filter_interval` 参数仍可加载，但不再触发整图过滤。
- `lidar_mapping.sh` 开启 FAST-LIO 的 `mapping_scan:=true`，在同一进程中用完整去畸变点云生成 `/scan`、`/odom` 和对应 TF。取消建图路径中的 LIO 接口、扫描中继和独立点云转激光进程，避免整帧点云反复跨进程传输。高度切片、角度分辨率、量程仍从原 `Pointcloud2d_3d.yaml` 加载。
- 可视化 `/cloud_registered` 仅在有订阅者时生成并异步发送；发送缓慢时只替换等待发送的可视化帧，不跳过建图扫描或地图保存帧。`/lidar_frame_pcd` 保留完整点云的按需输出，二维扫描始终在发布大点云前完成计算。MID360 默认关闭 `/Laser_map` 全图广播，保留三维地图累积保存。
- 建图脚本为所有标签页加载 `mapping_fastdds.xml`：共享内存段增至 64 MiB、接收队列容量为 2048，并保留 UDP 通信。明确设置的 `FASTRTPS_DEFAULT_PROFILES_FILE` 优先于内置配置。该调整不修改系统级网络参数。
- 关闭位置日志时不再创建或逐帧写入日志文件，并对固定长度性能记录数组增加上限检查。
- 一帧主处理超过扫描周期时，每五秒最多输出一次耗时告警，包含输入点数、降采样点数、保存地图体素数。
- `lidar_mapping.sh` 只启动一个建图 RViz，由 SLAM Toolbox 唯一发布地图；已有地图导航仍使用 `lidar_nav.sh`。导航的组合雷达 launch 同样关闭内嵌 RViz。
- 二维栅格地图重绘周期由 0.5 秒改为 1 秒；这是显示栅格的更新周期，扫描匹配和里程计仍独立运行。

体素哈希需要额外索引内存，地图仍会随探索空间增大。保存期间新到达的地图帧会按顺序排队，磁盘写入结束后继续累积，扫描和 TF 不等待地图线程。

根据实机建图反馈，已撤回“隔点抽取 + 发布 0.3 m 体素点云”的密度削减组合，避免二维扫描缺失小障碍和墙面细节。当前完整点云的处理量和传输量会增加，保留增量地图、关闭重复 RViz 和减少日志写盘等优化。三维保存地图的体素大小不决定 `/scan` 的密度。

## 验证与使用

新增 C++ 回归测试覆盖逐点时间、抽点、非法点、跨帧体素质心、负坐标、异步地图不丢帧、慢可视化不阻塞扫描、没有点云时 TF 仍更新，以及进程内扫描保留全部点和兼容原链路。

最终版本通过 19 个 C++ 回归用例。实机旁路验证使用独立 `/mapping_validation/*` 话题，不替换正在运行的地图和 TF。最终 30 秒测试的结果：

| 指标 | 结果 |
| --- | --- |
| 扫描接收频率 | 9.90 Hz |
| 扫描时间戳延迟 P95 / 最大值 | 19.1 / 31.5 ms |
| 扫描接收间隔 P99 / 最大值 | 116.5 / 204.9 ms |
| TF 等待超过 1 秒 | 0 帧 |
| 与原投影器使用同一批完整点云比较 | 284 帧全部一致，最大距离误差 0 |
| 扫描期间调用后台 PCD 保存 | 成功，扫描与 TF 持续更新 |

传感器回调保持单线程执行器，文件服务使用独立执行器。在验证中，直接换用共享多线程执行器出现了输入排队，因此最终版本没有采用该方案。以上结果验证了实时链路和投影计算，不能替代长时间运动建图和回环精度验收。

合成地图维护对比：每帧 6000 点、连续 20 帧，旧实现包含第 20 帧的整图过滤；新实现执行增量体素更新。一次本机测试中，200 万地图点的最慢单帧地图维护耗时约从 149 ms 降至 25 ms。它只衡量地图维护，不代表整机帧率或实机建图精度。

从工作空间根目录编译与运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select sensor_scan_generation fast_lio lookie_neo_bringup robot_bringup livox_ros_driver2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
bash src/lidar_mapping.sh
```

完成建图后，在已加载工作空间环境的终端运行 `bash src/save_map.sh` 保存二维和三维地图。

实机复核时，分别在终端观察：

```bash
ros2 topic hz /Odometry
ros2 topic hz /odom
ros2 topic hz /scan
ros2 topic info /map --verbose
ros2 run tf2_ros tf2_echo odom livox_frame
```

检查前三个话题是否接近雷达配置的 10 Hz、是否出现持续增长的延迟、`/map` 是否仅有 SLAM Toolbox 一个发布者，以及 TF 是否持续更新。TF 的完整历史可进一步用 `tf2_monitor` 或录包检查。启动优化版本前，应退出上一轮建图及导航进程，避免残留的发布者影响结果。

只重新打开 RViz 不会启用新链路。必须重新启动 `lidar_mapping.sh`，让雷达、FAST-LIO、SLAM Toolbox 和 RViz 都加载新配置。运行中的旧进程不会因重新编译而自动切换版本。
