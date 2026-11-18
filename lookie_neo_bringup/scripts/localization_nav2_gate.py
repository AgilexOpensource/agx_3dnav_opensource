#!/usr/bin/env python3

import time

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class LocalizationNav2Gate(Node):
    def __init__(self):
        super().__init__('localization_nav2_gate')
        self.declare_parameter(
            'manager_service',
            '/lifecycle_manager_navigation/manage_nodes')
        self.declare_parameter('valid_debounce_sec', 1.5)
        self.declare_parameter('invalid_debounce_sec', 2.0)
        self.declare_parameter('minimum_transition_interval_sec', 5.0)

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        service_name = self.get_parameter('manager_service').value
        self.client = self.create_client(ManageLifecycleNodes, service_name)
        self.subscription = self.create_subscription(
            Bool, '/localization/valid', self.valid_callback, qos)
        self.retry_timer = self.create_timer(0.2, self.retry_transition)

        self.valid_debounce_sec = max(
            0.0, self.get_parameter('valid_debounce_sec').value)
        self.invalid_debounce_sec = max(
            0.0, self.get_parameter('invalid_debounce_sec').value)
        self.minimum_transition_interval_sec = max(
            0.0,
            self.get_parameter('minimum_transition_interval_sec').value)

        self.raw_valid = False
        self.raw_valid_since = time.monotonic()
        self.debounced_valid = False
        self.started = False
        self.paused = False
        self.pending = False
        self.last_transition_time = float('-inf')

    def valid_callback(self, msg):
        if msg.data != self.raw_valid:
            self.raw_valid = msg.data
            self.raw_valid_since = time.monotonic()
            self.get_logger().info(
                f'Localization raw state changed to {self.raw_valid}; '
                'waiting for debounce')
        self.retry_transition()

    def retry_transition(self):
        if self.pending or not self.client.service_is_ready():
            return

        now = time.monotonic()
        debounce_sec = (
            self.valid_debounce_sec if self.raw_valid
            else self.invalid_debounce_sec)
        if (self.raw_valid != self.debounced_valid and
                now - self.raw_valid_since >= debounce_sec):
            self.debounced_valid = self.raw_valid
            self.get_logger().info(
                f'Localization stable state is now {self.debounced_valid}')

        command = None
        action = ''
        if self.debounced_valid and not self.started:
            command = ManageLifecycleNodes.Request.STARTUP
            action = 'start'
        elif self.debounced_valid and self.paused:
            command = ManageLifecycleNodes.Request.RESUME
            action = 'resume'
        elif not self.debounced_valid and self.started and not self.paused:
            command = ManageLifecycleNodes.Request.PAUSE
            action = 'pause'

        if command is None:
            return
        if now - self.last_transition_time < self.minimum_transition_interval_sec:
            return

        request = ManageLifecycleNodes.Request()
        request.command = command
        self.pending = True
        future = self.client.call_async(request)
        future.add_done_callback(
            lambda result, requested_action=action:
            self.transition_done(result, requested_action))

    def transition_done(self, future, action):
        self.pending = False
        try:
            success = future.result().success
        except Exception as exc:  # Service errors are retried by the timer.
            self.get_logger().error(
                f'Nav2 lifecycle {action} request failed: {exc}')
            return

        if not success:
            self.get_logger().error(
                f'Nav2 lifecycle manager rejected {action} request')
            return

        if action == 'start':
            self.started = True
            self.paused = False
        elif action == 'resume':
            self.paused = False
        elif action == 'pause':
            self.paused = True

        self.last_transition_time = time.monotonic()
        self.get_logger().info(f'Nav2 lifecycle {action} completed')


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationNav2Gate()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
