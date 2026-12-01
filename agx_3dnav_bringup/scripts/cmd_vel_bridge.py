#!/usr/bin/env python3
"""把 Nav2 的 /cmd_vel 转发到底盘话题。

Nav2 的 velocity_smoother 发布 /cmd_vel；底盘订阅的话题不是 /cmd_vel 时（例如带命名空间），
由这一层中继（目标话题为 robot_config 的 cmd_vel_topic）。中继同时做两件底盘侧的保护：

* 限幅：平面合速度 (linear.x, linear.y) 超过 max_linear 时按比例缩小、方向不变，
  angular.z 超过 max_angular 时截断；底盘不会收到未限幅指令。
* 看门狗：超过 timeout_sec 没有新的 cmd_vel 时补发一次零速，避免 Nav2 进程
  异常退出后底盘保持上一次速度。
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        self.declare_parameter('input_topic', 'cmd_vel')
        self.declare_parameter('output_topic', 'cmd_vel_out')
        self.declare_parameter('max_linear', 0.3)
        self.declare_parameter('max_angular', 0.6)
        self.declare_parameter('timeout_sec', 0.5)
        self.declare_parameter('watchdog_rate', 20.0)
        self.declare_parameter('publish_zero_on_timeout', True)

        self._input_topic = self.get_parameter('input_topic').value
        self._output_topic = self.get_parameter('output_topic').value
        self._max_linear = abs(float(self.get_parameter('max_linear').value))
        self._max_angular = abs(float(self.get_parameter('max_angular').value))
        self._timeout = float(self.get_parameter('timeout_sec').value)
        self._zero_on_timeout = bool(self.get_parameter('publish_zero_on_timeout').value)
        rate = max(float(self.get_parameter('watchdog_rate').value), 1.0)

        self._publisher = self.create_publisher(Twist, self._output_topic, 10)
        self._subscription = self.create_subscription(
            Twist, self._input_topic, self._on_cmd_vel, 10)

        self._last_command = None
        self._timeout_reported = False
        self.create_timer(1.0 / rate, self._watchdog)

        self.get_logger().info(
            f'cmd_vel bridge: /{self._input_topic.lstrip("/")} -> {self._output_topic} '
            f'(max_linear={self._max_linear}, max_angular={self._max_angular}, '
            f'timeout={self._timeout}s)')

    def _on_cmd_vel(self, message):
        command = Twist()
        command.linear.x, command.linear.y = self._limit_planar(
            float(message.linear.x), float(message.linear.y), self._max_linear)
        command.angular.z = self._clamp(message.angular.z, self._max_angular)
        self._last_command = time.monotonic()
        self._timeout_reported = False
        self._publisher.publish(command)

    def _watchdog(self):
        if not self._zero_on_timeout or self._last_command is None:
            return
        if time.monotonic() - self._last_command < self._timeout:
            return
        self._publisher.publish(Twist())
        self._last_command = None
        if not self._timeout_reported:
            self._timeout_reported = True
            self.get_logger().warning(
                f'{self._timeout:.2f}s 内没有收到 {self._input_topic}，已补发零速')

    def publish_stop(self):
        try:
            self._publisher.publish(Twist())
        except Exception:
            pass

    @staticmethod
    def _limit_planar(x, y, limit):
        speed = math.hypot(x, y)
        if limit <= 0.0:
            return 0.0, 0.0
        if speed <= limit:
            return x, y
        scale = limit / speed
        return x * scale, y * scale

    @staticmethod
    def _clamp(value, limit):
        if limit <= 0.0:
            return 0.0
        return max(-limit, min(limit, float(value)))


def main():
    rclpy.init()
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
