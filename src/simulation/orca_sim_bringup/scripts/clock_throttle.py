#!/usr/bin/env python3
"""Republish Gazebo's sim clock on /clock at a lower rate.

ros_gz_bridge forwards every physics step to ROS (1000 Hz at Gazebo's default 1 ms step, 400 Hz
at our 2.5 ms). Every node with use_sim_time subscribes to /clock, and each rclpy node pays
roughly 1 ms of CPU per message. With the ~25 nodes of the full stack that starved Gazebo and
ArduSub on a 14-thread laptop (real-time factor 0.2-0.4 instead of 1, 2026-10-27).

This node is the only /clock_raw subscriber; it publishes /clock whenever sim time has advanced
by at least 1/rate_hz. Timers on sim time then resolve to 1/rate_hz (sim_launch.py default
100 Hz = 10 ms), below the fastest sim-time timer (local EKF 30 Hz; Nav2 controller 20 Hz). The
synthetic IMU is driven by the bridged Gazebo IMU messages, not by a timer.
ArduSub and Gazebo are lock-stepped through the ArduPilot plugin, not through ROS, so physics is
unaffected.

It must not use sim time itself (it would wait for the /clock it produces).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockThrottle(Node):
    def __init__(self) -> None:
        super().__init__('clock_throttle')
        self.declare_parameter('input_topic', '/clock_raw')
        self.declare_parameter('rate_hz', 100.0)
        self._period_ns = int(1e9 / float(self.get_parameter('rate_hz').value))
        self._last_ns = None
        self._pub = self.create_publisher(Clock, '/clock', 10)
        self.create_subscription(
            Clock, self.get_parameter('input_topic').value, self._on_clock,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(
            f'Republishing sim clock on /clock at <= {1e9 / self._period_ns:.0f} Hz')

    def _on_clock(self, msg: Clock) -> None:
        t = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if self._last_ns is not None and t - self._last_ns < self._period_ns and t >= self._last_ns:
            return
        self._last_ns = t
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = ClockThrottle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
