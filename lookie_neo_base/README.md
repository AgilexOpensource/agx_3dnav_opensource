# LookieNeo Base

ROS 2 Humble 底盘功能包，参考现有 `tracer_base` 的目录结构和当前实现创建。
包名、文件名、参数和话题使用 `lookie_neo`；C++ 类和消息使用 `LookieNeo`。

## 编译与启动

在工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to lookie_neo_base
source install/setup.bash
ros2 launch lookie_neo_base lookie_neo_base.launch.py port_name:=can_chassis
```

保留 `lookie_neo_mini_base.launch.py` 和 `is_lookie_neo_mini` 参数以对应原包结构；
该参数与原实现一样只影响日志，不切换底层驱动。

## 接口与兼容范围

- 节点：`lookie_neo`；可执行文件：`lookie_neo_base_node`。
- 订阅：`/cmd_vel`（`geometry_msgs/msg/Twist`）、`/light_control`
  （`lookie_neo_base/msg/LookieNeoLightCmd`）。
- 发布：`/lookie_neo_status`（`lookie_neo_base/msg/LookieNeoStatus`）。
- 五个消息定义位于本包 `msg/`，不依赖 `tracer_msgs`；现有使用旧消息类型的客户端需要适配。
- `include/lookie_neo_base/lookie_neo_robot.hpp` 是 SDK 兼容边界，
  将现有 `westonrobot::TracerRobot` 别名为 `LookieNeoRobot`。
  其中保留的 SDK 头文件路径和类型名不能直接重命名；未修改或新增任何 `ugv_sdk` 内容。
  此包沿用现有 AGX V2 驱动，并未实现新的底盘协议；实车兼容性仍需确认。
- 保留参考源码当前的运动控制行为，包括下发角速度取负号。
  里程计和 TF 的发布调用与参考源码一样保持注释状态。
- `simulated_robot` 沿用原实现，并不是脱离 CAN 的完整仿真器。

新节点使用 ROS 退出状态结束循环，避免原节点退出后无限重启。
原有底盘包和 `robot_bringup` 启动配置未作修改。
