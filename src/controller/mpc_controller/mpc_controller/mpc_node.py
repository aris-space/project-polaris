"""
Planar MPC node: path + odometry -> desired wrench (FLU) for the actuation node.

Inputs:
  - mpc/path (nav_msgs/Path, latched): the plan, points only, in the map frame. For now from
    dummy_path_node; later Noel's planner (message to be agreed). Builds the path (path.py) and the
    optimisation problem (mpc.py) once per plan. No speed in nav_msgs/Path yet, so v_ref is the
    constant parameter v_ref.
  - /odometry/filtered/local (nav_msgs/Odometry): pose in odom, twist in base_link (FLU), i.e.
    the state [x, y, psi, u, v, r] the model uses.
  - TF map -> odom: passed to the solver as a parameter (the path stays in map, no rebuild when
    the transform drifts). In the sim's ground-truth mode it is static.
  - /mode_control/mpc_enabled (latched): on a switch to enabled the warm start is reset.

Outputs:
  - mpc/planar/wrench (geometry_msgs/WrenchStamped, base_link FLU): force.x, force.y, torque.z.
    Published every tick, zero after a failed solve. The actuation node decides whether it reaches
    ArduSub (mpc_enabled and mode ALT_HOLD / STABILIZE).
  - mpc/planar/debug (custom_msgs/MpcDebug): solver stats, plan, tracking errors. Here the state
    has 7 entries per stage ([x, y, psi, u, v, r, theta]) and the input 4 ([X, Y, N, v_theta]).

Rate: one solve per dt of mpc.yaml (0.2 s -> 5 Hz), since the warm start shifts the plan by exactly
one stage per tick. Changing dt in mpc.yaml is the only change needed for another rate (see there).

Weights can be changed live (same names as in mpc.yaml; a tolerance <= 0 switches the term off):
  ros2 param set /mpc_node tol_contouring 0.2
"""

import math
import time
from pathlib import Path as FsPath

import numpy as np
import rclpy
import tf2_ros
from ament_index_python.packages import get_package_share_directory
from custom_msgs.msg import MpcDebug
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool

from mpc_controller.model import build_dynamics, load_vehicle_params, make_rk4
from mpc_controller.mpc import MPCC, load_mpc_config
from mpc_controller.path import ArcLengthPath

WEIGHT_KEYS = ("tol_contouring", "tol_lag", "tol_heading", "tol_speed", "tol_normal_speed",
               "tol_progress_speed", "progress_reward", "terminal_factor")


def yaw_of(q):
    """Yaw [rad] of a geometry_msgs quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MpcNode(Node):
    def __init__(self):
        super().__init__("mpc_node")
        share = FsPath(get_package_share_directory("mpc_controller")) / "config"
        self.declare_parameter("mpc_config", str(share / "mpc.yaml"))
        self.declare_parameter("vehicle_config", str(share / "vehicle.yaml"))
        self.declare_parameter("odom_topic", "/odometry/filtered/local")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("v_ref", 0.3)              # m/s, until the plan carries speeds
        self.declare_parameter("segments", "curve")       # path.py: "curve" or "straight"
        self.declare_parameter("sample_step", 0.05)       # m, path.py dense sampling
        self.declare_parameter("odom_timeout", 0.5)       # s, older odometry -> no solve

        self.cfg = load_mpc_config(self._param("mpc_config"))
        for key in WEIGHT_KEYS:                           # live-tunable, null in the yaml -> 0.0 (off)
            value = self.cfg["weights"][key]
            self.declare_parameter(key, 0.0 if value is None else float(value))
        self.cfg["weights"] = {k: self._param(k) for k in WEIGHT_KEYS}
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.dt = self.cfg["horizon"]["dt"]
        F = make_rk4(build_dynamics(load_vehicle_params(self._param("vehicle_config"))), self.dt)
        self.mpc = MPCC(F, self.cfg)

        self.odom = None
        self.odom_frame = self._param("odom_frame")
        self.map_frame = self._param("map_frame")
        self.path_frame = None
        self.mpc_enabled = False
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, "mpc/path", self.path_cb, latched)
        self.create_subscription(Odometry, self._param("odom_topic"), self.odom_cb, 10)
        self.create_subscription(Bool, "/mode_control/mpc_enabled", self.mpc_enabled_cb, latched)
        self.wrench_pub = self.create_publisher(WrenchStamped, "mpc/planar/wrench", 10)
        self.debug_pub = self.create_publisher(MpcDebug, "mpc/planar/debug", 10)
        self.create_timer(self.dt, self.control_cb)
        self.get_logger().info(f"MPC node started, {1.0 / self.dt:.0f} Hz, waiting for a path on mpc/path")

    def _param(self, name):
        return self.get_parameter(name).value

    def _on_set_parameters(self, params):
        changed = {p.name: p.value for p in params if p.name in WEIGHT_KEYS}
        if changed:
            weights = {k: self._param(k) for k in WEIGHT_KEYS}
            weights.update(changed)
            self.mpc.set_weights(weights)
            self.get_logger().info(f"Weights updated: {changed}")
        return SetParametersResult(successful=True)

    # --- Inputs ----------------------------------------------------------------------------------

    def path_cb(self, msg):
        points = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        frame = msg.header.frame_id or self.map_frame
        if frame not in (self.map_frame, self.odom_frame):
            self.get_logger().error(f"Path in frame '{frame}', expected {self.map_frame} or {self.odom_frame}")
            return
        try:
            path = ArcLengthPath.from_points(points, v_ref=self._param("v_ref"),
                                             segments=self._param("segments"),
                                             sample_step=self._param("sample_step"))
            start = time.perf_counter()
            self.mpc.set_path(path)
        except (ValueError, RuntimeError) as e:
            self.get_logger().error(f"Path rejected: {e}")
            return
        self.path_frame = frame
        self.get_logger().info(
            f"New path: {len(points)} points, {path.length:.1f} m, max |kappa| {path.max_abs_curvature:.2f} 1/m; "
            f"problem built in {time.perf_counter() - start:.2f} s")

    def odom_cb(self, msg):
        self.odom = msg

    def mpc_enabled_cb(self, msg):
        if msg.data and not self.mpc_enabled:
            self.mpc.reset()                              # the vehicle moved without us: start cold
        self.mpc_enabled = msg.data

    def _transform(self):
        """(alpha, offset) of map -> odom, or None if not available yet."""
        if self.path_frame == self.odom_frame:
            return 0.0, np.zeros(2)
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.path_frame, Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f"No TF {self.path_frame} -> {self.odom_frame}: {e}",
                                   throttle_duration_sec=5.0)
            return None
        t = tf.transform.translation
        return yaw_of(tf.transform.rotation), np.array([t.x, t.y])

    # --- Control loop ----------------------------------------------------------------------------

    def control_cb(self):
        if self.mpc.path is None or self.odom is None:
            return
        stamp = Time.from_msg(self.odom.header.stamp)
        state_age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        if state_age > self._param("odom_timeout"):
            self.get_logger().warn(f"Odometry {state_age:.2f} s old, not solving", throttle_duration_sec=5.0)
            return
        transform = self._transform()
        if transform is None:
            return
        self.mpc.set_transform(*transform)

        o = self.odom
        x0 = [o.pose.pose.position.x, o.pose.pose.position.y, yaw_of(o.pose.pose.orientation),
              o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z]
        out = self.mpc.solve(x0)
        tau = out["tau"] if out["tau"] is not None else np.zeros(3)
        if out["tau"] is None:
            self.get_logger().warn(f"Solve failed ({out['stats']['return_status']}), zero wrench",
                                   throttle_duration_sec=2.0)

        w = WrenchStamped()
        w.header.stamp = self.get_clock().now().to_msg()
        w.header.frame_id = "base_link"
        w.wrench.force.x, w.wrench.force.y, w.wrench.torque.z = (float(v) for v in tau)
        self.wrench_pub.publish(w)
        self._publish_debug(out, tau, state_age, stamp)

    def _publish_debug(self, out, tau, state_age, stamp):
        st = out["stats"]
        d = MpcDebug()
        d.header.stamp = stamp.to_msg()
        d.header.frame_id = self.odom_frame
        d.solver = st["solver"]
        d.success = st["success"]
        d.return_status = st["return_status"]
        d.iterations = st["iterations"]
        d.qp_iterations = st["qp_iterations"]
        d.cost = float(st["cost"])
        d.residuals = [float(r) for r in st["residuals"]]
        d.slack_max = 0.0
        d.warm_start_reset = bool(out["cold"])
        d.solve_time = float(st["solve_time"])
        d.loop_time = (self.get_clock().now() - stamp).nanoseconds / 1e9
        d.state_age = float(state_age)
        d.x_plan = np.asarray(st["x_plan"], dtype=float).ravel().tolist()
        d.u_plan = np.asarray(st["u_plan"], dtype=float).ravel().tolist()
        v_theta = out["v_theta"] if out["v_theta"] is not None else 0.0
        d.u_applied = [float(v) for v in tau] + [float(v_theta)]
        d.u_max = [float(v) for v in self.mpc.tau_max] + [float(self.cfg["limits"]["v_theta_max"])]
        d.cross_track_error = out["e_c"]
        d.heading_error = out["e_psi"]
        d.speed_error = out["v_par"] - out["v_ref"]
        d.v_ref = out["v_ref"]
        self.debug_pub.publish(d)


def main(args=None):
    rclpy.init(args=args)
    node = MpcNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
