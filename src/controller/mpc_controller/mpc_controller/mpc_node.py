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
  - battery/state (sensor_msgs/BatteryState): when the voltage has changed by at least
    voltage_deadband, the per-thruster force limits at that voltage (thrust tables of
    thrusters_config, the same file as the actuation node's) are set as solver parameters.
    Until the first message: the limits at fallback_voltage.

Outputs:
  - mpc/planar/wrench (geometry_msgs/WrenchStamped, base_link FLU): force.x, force.y, torque.z.
    Published every tick, zero after a failed solve. The actuation node decides whether it reaches
    ArduSub (mpc_enabled and mode ALT_HOLD / STABILIZE).
  - mpc/planar/debug (custom_msgs/MpcDebug): solver stats, plan, tracking errors. Here the state
    has 7 entries per stage ([x, y, psi, u, v, r, theta]) and the input 4 ([X, Y, N, v_theta]).
    u_max: largest pure surge, sway and yaw the constraints allow at the current voltage (both
    directions, MPCC.wrench_limits), and v_theta_max.
  - Visualisation (odom frame, every tick, for RViz: config/mpc.rviz):
      mpc/planar/plan              nav_msgs/Path    predicted vehicle poses over the horizon
      mpc/planar/reference_points  nav_msgs/Path    p_ref(theta_k): the path points the solver chose
      mpc/planar/markers           MarkerArray      error vector per stage (predicted position ->
                                                    its reference point), projection point theta_0,
                                                    and a text with e_c, heading error, speed, v_ref
    The plan is drawn at the vehicle's depth, so it overlays the vehicle in 3D.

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
from geometry_msgs.msg import Point, PoseStamped, WrenchStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from mpc_controller.actuation import Actuation, load_thrusters_config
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
        self.declare_parameter("thrusters_config", str(share / "thrusters.yaml"))
        self.declare_parameter("fallback_voltage", 22.2)  # V, 6S nominal, until battery/state arrives
        self.declare_parameter("voltage_deadband", 0.05)  # V, smaller changes keep the limits (BMS: 0.1 V steps)

        self.cfg = load_mpc_config(self._param("mpc_config"))
        for key in WEIGHT_KEYS:                           # live-tunable, null in the yaml -> 0.0 (off)
            value = self.cfg["weights"][key]
            self.declare_parameter(key, 0.0 if value is None else float(value))
        self.cfg["weights"] = {k: self._param(k) for k in WEIGHT_KEYS}
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.dt = self.cfg["horizon"]["dt"]
        F = make_rk4(build_dynamics(load_vehicle_params(self._param("vehicle_config"))), self.dt)

        # Thrust tables for the voltage-dependent force limits (None: no per-thruster limits).
        self.actuation = Actuation(load_thrusters_config(self._param("thrusters_config")), share / "thrusters")
        if not self.actuation.ready:
            self.get_logger().error("No per-thruster force limits, thruster config incomplete: "
                                    + ", ".join(self.actuation.missing))
            self.actuation = None
        self.mpc = MPCC(F, self.cfg, allocation=self.actuation.B if self.actuation else None)
        self.voltage = None
        self._set_voltage(self._param("fallback_voltage"), "fallback")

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
        self.create_subscription(BatteryState, "battery/state", self.battery_cb, 10)
        self.wrench_pub = self.create_publisher(WrenchStamped, "mpc/planar/wrench", 10)
        self.debug_pub = self.create_publisher(MpcDebug, "mpc/planar/debug", 10)
        self.plan_pub = self.create_publisher(Path, "mpc/planar/plan", 10)
        self.refpts_pub = self.create_publisher(Path, "mpc/planar/reference_points", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "mpc/planar/markers", 10)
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

    def battery_cb(self, msg):
        v = float(msg.voltage)
        if math.isfinite(v) and v > 0.0 and abs(v - self.voltage) >= self._param("voltage_deadband"):
            self._set_voltage(v, "battery/state")

    def _set_voltage(self, voltage, source):
        """Per-thruster force limits at this voltage -> solver parameters (no rebuild)."""
        self.voltage = voltage
        if self.actuation is None:
            return
        self.mpc.set_thruster_limits(*self.actuation.force_limits(voltage))
        lim = self.mpc.wrench_limits()
        self.get_logger().info(f"Thruster limits at {voltage:.2f} V ({source}): pure X/Y/N up to "
                               f"{lim[0]:.1f} N, {lim[1]:.1f} N, {lim[2]:.1f} N m")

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
        self._publish_viz(out)

    def _publish_viz(self, out):
        """Plan, reference points and error vectors in odom (see module docstring)."""
        X = out["X"] if out["X"] is not None else np.asarray(out["stats"]["x_plan"], dtype=float)
        if X is None or len(X) == 0:
            return
        X = np.asarray(X, dtype=float).reshape(-1, 7)
        z = self.odom.pose.pose.position.z                    # draw at the vehicle's depth
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.odom_frame

        refs = self.mpc.reference_points(X[:, 6])             # p_ref(theta_k), odom
        t = self.mpc.path.tangent(X[:, 6])                    # map frame
        ref_yaw = np.arctan2(t[:, 1], t[:, 0]) + self.mpc.alpha

        plan = Path(header=header, poses=[_pose(x[0], x[1], z, x[2], header) for x in X])
        refpts = Path(header=header, poses=[_pose(p[0], p[1], z, yaw, header) for p, yaw in zip(refs, ref_yaw)])
        self.plan_pub.publish(plan)
        self.refpts_pub.publish(refpts)

        markers = MarkerArray()
        err = Marker(header=header, ns="mpc", id=0, type=Marker.LINE_LIST, action=Marker.ADD)
        err.scale.x = 0.02
        err.color = _color(1.0, 0.5, 0.0)
        for x, p in zip(X, refs):                             # predicted position -> its reference point
            err.points += [Point(x=float(x[0]), y=float(x[1]), z=float(z)),
                           Point(x=float(p[0]), y=float(p[1]), z=float(z))]
        err.pose.orientation.w = 1.0
        markers.markers.append(err)

        proj = Marker(header=header, ns="mpc", id=1, type=Marker.SPHERE, action=Marker.ADD)
        proj.pose.position.x, proj.pose.position.y, proj.pose.position.z = float(refs[0][0]), float(refs[0][1]), float(z)
        proj.pose.orientation.w = 1.0
        proj.scale.x = proj.scale.y = proj.scale.z = 0.12
        proj.color = _color(0.1, 0.9, 0.1)
        markers.markers.append(proj)

        text = Marker(header=header, ns="mpc", id=2, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        text.pose.position.x, text.pose.position.y = float(X[0][0]), float(X[0][1])
        text.pose.position.z = float(z) + 0.6
        text.pose.orientation.w = 1.0
        text.scale.z = 0.18
        text.color = _color(1.0, 1.0, 1.0)
        ok = "" if out["tau"] is not None else "  SOLVE FAILED"
        text.text = (f"e_c {out['e_c']:+.2f} m  psi err {math.degrees(out['e_psi']):+.1f} deg\n"
                     f"v {out['v_par']:.2f} / v_ref {out['v_ref']:.2f} m/s  theta {out['theta0']:.1f} m{ok}")
        markers.markers.append(text)
        self.marker_pub.publish(markers)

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
        d.u_max = [float(v) for v in self.mpc.wrench_limits()] + [float(self.cfg["limits"]["v_theta_max"])]
        d.cross_track_error = out["e_c"]
        d.heading_error = out["e_psi"]
        d.speed_error = out["v_par"] - out["v_ref"]
        d.v_ref = out["v_ref"]
        self.debug_pub.publish(d)


def _pose(x, y, z, yaw, header):
    ps = PoseStamped()
    ps.header = header
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(x), float(y), float(z)
    ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    return ps


def _color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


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
