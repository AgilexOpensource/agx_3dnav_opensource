#!/usr/bin/env python3
"""Measure a ROS 2 topic's publish frequency using message timestamps."""

import argparse
import math
import time
from collections import deque
from typing import Any, Deque, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message


class TopicStampHz(Node):
    """Subscribe to a topic and calculate frequency from its timestamp field."""

    def __init__(
        self,
        topic: str,
        stamp_field: str,
        window_seconds: float,
        report_interval: float,
    ) -> None:
        super().__init__("topic_stamp_hz")
        self.topic = self.resolve_topic_name(topic)
        self.stamp_field = stamp_field
        self.window_seconds = window_seconds
        self.stamps: Deque[float] = deque()
        self.subscription = None
        self.received_count = 0
        self.invalid_count = 0
        self.last_receive_monotonic: Optional[float] = None
        self.last_discovery_log = 0.0

        self.discovery_timer = self.create_timer(0.2, self._discover_topic)
        self.report_timer = self.create_timer(report_interval, self._report)
        self.get_logger().info(
            f"Waiting for topic '{self.topic}' (timestamp field: "
            f"'{self.stamp_field}')"
        )

    def _discover_topic(self) -> None:
        if self.subscription is not None:
            return

        topic_types = dict(self.get_topic_names_and_types())
        types = topic_types.get(self.topic)
        if not types:
            now = time.monotonic()
            if now - self.last_discovery_log >= 5.0:
                self.get_logger().info(f"Still waiting for topic '{self.topic}'...")
                self.last_discovery_log = now
            return

        if len(types) != 1:
            self.get_logger().error(
                f"Topic '{self.topic}' has multiple message types: {types}"
            )
            return

        try:
            message_type = get_message(types[0])
        except (AttributeError, ImportError, ModuleNotFoundError, ValueError) as exc:
            self.get_logger().error(
                f"Cannot load message type '{types[0]}': {exc}"
            )
            return

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.subscription = self.create_subscription(
            message_type, self.topic, self._message_callback, qos
        )
        self.discovery_timer.cancel()
        self.get_logger().info(
            f"Subscribed to '{self.topic}' [{types[0]}], "
            f"window={self.window_seconds:.3f}s"
        )

    def _read_field(self, message: Any) -> Any:
        value = message
        for name in self.stamp_field.split("."):
            if not hasattr(value, name):
                raise AttributeError(name)
            value = getattr(value, name)
        return value

    @staticmethod
    def _stamp_to_seconds(stamp: Any) -> float:
        if hasattr(stamp, "sec") and hasattr(stamp, "nanosec"):
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if hasattr(stamp, "secs") and hasattr(stamp, "nsecs"):
            return float(stamp.secs) + float(stamp.nsecs) * 1e-9
        if isinstance(stamp, (int, float)):
            return float(stamp)
        raise TypeError(f"unsupported timestamp value: {type(stamp).__name__}")

    def _message_callback(self, message: Any) -> None:
        try:
            stamp = self._stamp_to_seconds(self._read_field(message))
        except (AttributeError, TypeError) as exc:
            self.invalid_count += 1
            if self.invalid_count == 1:
                self.get_logger().error(
                    f"Cannot read timestamp field '{self.stamp_field}': {exc}"
                )
            return

        if not math.isfinite(stamp):
            self.invalid_count += 1
            return

        self.received_count += 1
        self.last_receive_monotonic = time.monotonic()

        if self.stamps and stamp < self.stamps[-1]:
            self.get_logger().warning(
                "Timestamp moved backwards; clearing the measurement window"
            )
            self.stamps.clear()

        self.stamps.append(stamp)
        newest = self.stamps[-1]
        while len(self.stamps) > 1 and newest - self.stamps[0] > self.window_seconds:
            self.stamps.popleft()

    def _report(self) -> None:
        if self.subscription is None:
            return

        if self.last_receive_monotonic is None:
            self.get_logger().info("No messages received yet")
            return

        silent_for = time.monotonic() - self.last_receive_monotonic
        if silent_for > max(2.0, self.window_seconds):
            self.get_logger().warning(
                f"No message received for {silent_for:.1f}s"
            )

        stamp_values = list(self.stamps)
        intervals = [
            current - previous
            for previous, current in zip(stamp_values, stamp_values[1:])
            if current > previous
        ]
        if not intervals:
            self.get_logger().info(
                f"Insufficient distinct timestamps (received={self.received_count}, "
                f"invalid={self.invalid_count})"
            )
            return

        mean_period = sum(intervals) / len(intervals)
        frequency = 1.0 / mean_period
        print(f"{frequency:.3f} Hz", flush=True)


def parse_arguments() -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(
        description="Measure ROS 2 topic frequency from a message timestamp."
    )
    parser.add_argument("topic", help="Topic name, for example /scan")
    parser.add_argument(
        "--stamp-field",
        default="header.stamp",
        help="Dot-separated timestamp field (default: header.stamp)",
    )
    parser.add_argument(
        "--window",
        type=float,
        default=5.0,
        help="Timestamp measurement window in seconds (default: 5.0)",
    )
    parser.add_argument(
        "--report-interval",
        type=float,
        default=1.0,
        help="Wall-clock output interval in seconds (default: 1.0)",
    )
    args, ros_args = parser.parse_known_args()
    if args.window <= 0.0:
        parser.error("--window must be greater than zero")
    if args.report_interval <= 0.0:
        parser.error("--report-interval must be greater than zero")
    return args, ros_args


def main() -> None:
    args, ros_args = parse_arguments()
    rclpy.init(args=ros_args)
    node = TopicStampHz(
        topic=args.topic,
        stamp_field=args.stamp_field,
        window_seconds=args.window,
        report_interval=args.report_interval,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
