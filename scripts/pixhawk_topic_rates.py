#!/usr/bin/env python3
"""Live rates of the Pixhawk topics that share the 115200 baud MAVLink link.

Start the normal system first, then in a second terminal:

  source /ros2_ws/install/setup.bash
  python3 scripts/pixhawk_topic_rates.py              # report every 5 s until Ctrl+C
  python3 scripts/pixhawk_topic_rates.py --window 10

Every window it prints, per topic: target rate (what mavlink_publisher requests), measured rate in
this window, lowest window so far, and OK / LOW. LOW = below the minimum in the table:

  servo_output_raw     the stream under test (requested at 50 Hz)
  scaled_pressure      EKF depth, ice detection; health_check needs >= 40 Hz
  attitude_quaternion  no ROS subscriber; only needs >= ~3 Hz (FC yaw for GUIDED). This is
                       the one to lower (mavlink_publisher.py, _stream_requests) if the others drop
  heartbeat            1 Hz; gaps mean the link or the FC is in trouble

On Ctrl+C a summary over the whole run is printed (mean and lowest window per topic).
"""

import argparse
import time

import rclpy
from geometry_msgs.msg import Quaternion
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import Int16MultiArray

# topic, type, target Hz, minimum Hz for OK
TOPICS = [
    ("/pixhawk/servo_output_raw", Int16MultiArray, 50.0, 45.0),
    ("/pixhawk/scaled_pressure", FluidPressure, 50.0, 40.0),
    ("/pixhawk/attitude_quaternion", Quaternion, 50.0, 3.0),
    ("/pixhawk/heartbeat", State, 1.0, 0.8),
]


class RateMonitor(Node):
    def __init__(self, window_s: float):
        super().__init__("pixhawk_topic_rates")
        self.window_s = window_s
        self.counts = {t[0]: 0 for t in TOPICS}
        self.total = {t[0]: 0 for t in TOPICS}
        self.lowest = {t[0]: None for t in TOPICS}
        self.t_window = time.monotonic()
        self.windows = 0
        self.t_measured = 0.0  # seconds of completed windows after the warm-up
        qos = QoSProfile(depth=100)
        for topic, msg_type, _, _ in TOPICS:
            self.create_subscription(msg_type, topic, self._make_cb(topic), qos)
        self.create_timer(window_s, self.report)
        print(f"measuring {len(TOPICS)} topics, report every {window_s:.0f} s (Ctrl+C for summary)")

    def _make_cb(self, topic):
        def cb(_msg):
            self.counts[topic] += 1
        return cb

    def report(self):
        now = time.monotonic()
        dt = now - self.t_window
        self.t_window = now
        self.windows += 1
        # Window 1 includes ROS discovery (subscriptions connect after ~1 s): shown, not counted.
        warmup = self.windows == 1
        if not warmup:
            self.t_measured += dt
        lines = [f"\n--- window {self.windows} ({dt:.1f} s){' warm-up, not counted' if warmup else ''} ---",
                 f"{'topic':<32}{'target':>8}{'now':>8}{'lowest':>8}  status"]
        for topic, _, target, minimum in TOPICS:
            hz = self.counts[topic] / dt
            self.counts[topic] = 0
            if not warmup:
                self.total[topic] += round(hz * dt)
                low = self.lowest[topic]
                self.lowest[topic] = hz if low is None else min(low, hz)
            status = "OK" if hz >= minimum else f"LOW (< {minimum:.0f} Hz)"
            if hz == 0:
                status = "NO DATA"
            low_s = f"{self.lowest[topic]:.1f}" if self.lowest[topic] is not None else "-"
            lines.append(f"{topic:<32}{target:>8.0f}{hz:>8.1f}{low_s:>8}  {status}")
        print("\n".join(lines), flush=True)

    def summary(self):
        dt = self.t_measured
        if dt <= 0:
            print("\nno complete window after the warm-up: run longer for a summary")
            return
        print(f"\n=== summary over {dt:.0f} s ({self.windows - 1} windows after the warm-up) ===")
        print(f"{'topic':<32}{'target':>8}{'mean':>8}{'lowest':>8}  status")
        for topic, _, target, minimum in TOPICS:
            mean = self.total[topic] / dt
            low = self.lowest[topic]
            ok = low is not None and low >= minimum
            low_s = f"{low:.1f}" if low is not None else "-"
            print(f"{topic:<32}{target:>8.0f}{mean:>8.1f}{low_s:>8}  {'OK' if ok else 'LOW at some point'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--window", type=float, default=5.0, help="seconds per report")
    args = ap.parse_args()

    rclpy.init()
    node = RateMonitor(args.window)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
