#!/usr/bin/env python3
"""
Check the actuation chain in the Gazebo sim: does the force the actuation node intends per thruster
arrive in Gazebo, with the right sign, and does the vehicle move the right way?

The full chain under test:
  wrench (this script) -> actuation_node (allocation, thrust table, mixer inversion)
  -> /pixhawk/manual_control -> ros2_receiver -> MANUAL_CONTROL -> ArduSub SITL (ALT_HOLD, its mixer)
  -> motor PWM -> ardupilot_gazebo plugin -> thrust per thruster in Gazebo.

It publishes a sequence of constant wrenches on mpc/planar/wrench (surge, sway, yaw, each positive
and negative, with zero in between) and compares per step and per planar thruster (MOT_1, 2, 6):
  intended: the force the actuation node computed (mpc/actuation/debug, first 6 entries)
  applied:  the thrust Gazebo got (/sim/thruster<n>/cmd_thrust, bridged by sim_launch.py)
and reports how the body velocities (/odom, FLU) changed during the step.

With thrusters_sim.yaml the applied thrust should equal the intended force, ratio +1. A ratio
around 0.5 points at JS_GAIN_DEFAULT 0.5, -1 at a direction mismatch (mixer sign, MOT_n_DIRECTION
or thruster orientation in the model), 0 at an axis ArduSub does not pass through (e.g. yaw without
AHLD_MANYW).

Prerequisites (sim running, nothing else publishing on mpc/planar/wrench, i.e. no mpc_node):
  ros2 launch orca_sim_bringup sim_launch.py nav:=False
  ros2 launch mpc_controller actuation.launch.py thrusters:=thrusters_sim.yaml
  python3 scripts/mpc/check_actuation.py --setup        # --setup: ALT_HOLD, arm, mpc_enabled; undone at the end
"""

import argparse
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, Float64MultiArray, String

PLANAR = (1, 2, 6)


class Checker(Node):
    def __init__(self):
        super().__init__("check_actuation")
        self.intended = None                         # latest debug forces, MOT_1..6
        self.applied = {n: None for n in range(1, 7)}
        self.vel = None                               # [u, v, r] body
        self.samples = []
        self.create_subscription(Float64MultiArray, "mpc/actuation/debug", self._debug_cb, 10)
        for n in range(1, 7):
            self.create_subscription(Float64, f"/sim/thruster{n}/cmd_thrust",
                                     lambda m, n=n: self.applied.__setitem__(n, m.data), 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.wrench_pub = self.create_publisher(WrenchStamped, "mpc/planar/wrench", 10)
        self.mode_pub = self.create_publisher(String, "/pixhawk/mode_cmd", 10)
        self.arm_pub = self.create_publisher(Bool, "/pixhawk/arm_cmd", 10)

    def _debug_cb(self, m):
        self.intended = list(m.data[0:6])

    def _odom_cb(self, m):
        t = m.twist.twist
        self.vel = np.array([t.linear.x, t.linear.y, t.angular.z])

    def spin_for(self, seconds, wrench=None, rate=10.0, record=False):
        end = time.monotonic() + seconds
        next_pub = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if wrench is not None and now >= next_pub:
                w = WrenchStamped()
                w.header.stamp = self.get_clock().now().to_msg()
                w.header.frame_id = "base_link"
                w.wrench.force.x, w.wrench.force.y, w.wrench.torque.z = (float(x) for x in wrench)
                self.wrench_pub.publish(w)
                next_pub = now + 1.0 / rate
            rclpy.spin_once(self, timeout_sec=0.01)
            if record and self.intended is not None and all(self.applied[n] is not None for n in PLANAR):
                self.samples.append([self.intended[n - 1] for n in PLANAR] + [self.applied[n] for n in PLANAR])


def param_set(value):
    subprocess.run(["ros2", "param", "set", "/mode_control_node", "mpc_enabled", value],
                   check=False, capture_output=True, timeout=15)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--force", type=float, default=15.0, help="surge / sway force per step [N]")
    ap.add_argument("--torque", type=float, default=4.0, help="yaw torque per step [N m]")
    ap.add_argument("--hold", type=float, default=4.0, help="seconds per step")
    ap.add_argument("--setup", action="store_true", help="ALT_HOLD + arm + mpc_enabled before, undo after")
    args = ap.parse_args()

    rclpy.init()
    node = Checker()
    F, T = args.force, args.torque
    steps = [("surge +", [F, 0, 0]), ("surge -", [-F, 0, 0]), ("sway +", [0, F, 0]),
             ("sway -", [0, -F, 0]), ("yaw +", [0, 0, T]), ("yaw -", [0, 0, -T])]
    try:
        if args.setup:
            print("setup: ALT_HOLD, arm, mpc_enabled")
            for _ in range(3):
                node.mode_pub.publish(String(data="ALT_HOLD"))
                node.arm_pub.publish(Bool(data=True))
                node.spin_for(1.0)
            param_set("true")
        node.spin_for(2.0, [0, 0, 0])
        if node.intended is None:
            print("No mpc/actuation/debug: is the actuation node running?")
            return
        if any(node.applied[n] is None for n in PLANAR):
            print("No /sim/thruster<n>/cmd_thrust: is the sim running (bridge in sim_launch.py)?")
            return

        print(f"\n{'step':8} | {'intended [N] MOT_1 / 2 / 6':>28} | {'applied [N] MOT_1 / 2 / 6':>28} | "
              f"{'ratio':>20} | du [m/s], dv [m/s], dr [rad/s]")
        for name, wrench in steps:
            node.samples = []
            v0 = node.vel.copy() if node.vel is not None else np.zeros(3)
            node.spin_for(args.hold / 2, wrench)                         # settle
            node.spin_for(args.hold / 2, wrench, record=True)            # measure
            v1 = node.vel.copy() if node.vel is not None else np.zeros(3)
            s = np.array(node.samples)
            want, got = s[:, 0:3].mean(axis=0), s[:, 3:6].mean(axis=0)
            ratio = [f"{g / w:+.2f}" if abs(w) > 0.5 else "  -  " for w, g in zip(want, got)]
            print(f"{name:8} | {' / '.join(f'{x:+7.2f}' for x in want):>28} | "
                  f"{' / '.join(f'{x:+7.2f}' for x in got):>28} | {' / '.join(ratio):>20} | "
                  f"{v1[0] - v0[0]:+.3f}, {v1[1] - v0[1]:+.3f}, {v1[2] - v0[2]:+.3f}")
            node.spin_for(2.0, [0, 0, 0])                                 # back to zero between steps
        print("\nExpected with thrusters_sim.yaml: ratio +1.00 on every thruster that should push; "
              "surge + -> du > 0, sway + -> dv > 0 (left), yaw + -> dr > 0 (counter-clockwise).")
    finally:
        node.spin_for(1.0, [0, 0, 0])
        if args.setup:
            param_set("false")
            for _ in range(3):
                node.arm_pub.publish(Bool(data=False))
                node.spin_for(0.5)
            print("undone: mpc_enabled off, disarmed")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
