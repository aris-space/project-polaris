"""
imu_yaw_correction — pre-EKF yaw bias correction for the local EKF's IMU input.

Subscribes to /imu/data, rotates the orientation quaternion by yaw_offset_deg
about +Z (ENU CCW), and republishes on /imu/data_corrected. The local EKF
should be configured to use that as its imu0 source so the EKF *and*
everything downstream (controllers, /odometry/filtered/local, the local TF
tree) all operate on a calibrated heading.

Angular velocity and linear acceleration pass through unchanged: they are
in the sensor body frame, which is unaffected by a rotation of the world
frame's yaw reference.

Service ~/calibrate_yaw_offset (std_srvs/Trigger) triggers a GNSS-based
calibration (manual only; nothing calls it automatically). Reference heading
(parameter heading_source):

  dual_antenna  Vehicle heading from the two GNSS antennas (/gnss/heading,
                custom_msgs/GnssHeading, node dual_gnss_heading: both receivers
                RTK FIXED, antenna distance checked against the frames). Keep the
                vehicle still (or straight) at the surface for the window. It is a
                heading, not a course, so no crab correction.
  course        The previous method: drive forward in a straight line for the
                window; course over ground (below) minus the crab angle.
  auto          (default) dual_antenna if /gnss/heading is valid and fresh at the
                button press, otherwise course; the result says which and why.

Everything after the reference (offset formula, status, records) is the same
for both sources: yaw_offset_deg = reference - circular_avg(raw IMU yaw).

Course sources, in priority order:
  1. UBX-NAV-PVT head_mot (Doppler course over ground), gated by head_acc.
     This is the receiver's own COG estimate, computed from carrier-phase
     Doppler — much lower noise than differentiating two position fixes.
  2. Two-fix haversine bearing (start fix vs latest fix). Used as fallback
     if head_mot was not valid often enough during the window.

The calibration sets yaw_offset_deg = circular_avg(GNSS bearing) - crab -
circular_avg(raw IMU yaw), via the live parameter callback.

Crab correction: the GNSS bearing is the course over ground = heading + crab, with
crab = atan2(vy, vx) of the body-frame velocity (DVL via the local EKF). Sideways drift
during the calibration drive otherwise enters the offset 1:1 (2026-10-20: crab +3.2 deg
-> heading error +3...7 deg after the calibration). Same correction as heading_check.
If no local odometry / too little speed was seen in the window, the offset is computed
without it (as before) and the result says so.

Parameters
----------
yaw_offset_deg              Rotation about +Z applied to orientation.
                            Live-tunable. Default 0.
input_topic                 Default /imu/data
output_topic                Default /imu/data_corrected
gps_topic                   Default /fix (used for fallback bearing)
ubx_pvt_topic               Default /ubx_nav_pvt. Empty disables head_mot path.
yaw_calibration_duration_s  Calibration window length (default 10.0)
yaw_calibration_min_distance_m  Min distance for the two-fix fallback to be
                                accepted (default 3.0)
head_acc_max_deg            Max head_mot uncertainty per sample (default 5.0)
head_mot_min_samples        Min valid head_mot samples in the window before
                            preferring head_mot over two-fix (default 5)
crab_correction             Subtract the DVL crab angle from the bearing (default true)
odom_topic                  Body-frame velocity source (default /odometry/filtered/local)
crab_min_speed_mps          Min mean body speed to trust the crab angle (default 0.05)
crab_max_deg                Larger crab angles are not applied, status warn_crab (default 20)
reject_suspect              If true (default), warn_turned / warn_crab results are NOT applied:
                            status rejected_turned / rejected_crab + reason, old offset kept
heading_source              auto | dual_antenna | course (default auto)
dual_heading_topic          Default /gnss/heading
dual_heading_sigma_max_deg  Max 1-sigma of one dual-antenna epoch (default 3.0; per epoch
                            sigma ~ 1.1 deg / antenna spacing in m)
dual_heading_min_samples    Min accepted epochs in the window (default 10 of ~20 at 2 Hz)
dual_heading_max_age_s      "Fresh" for auto / the pre-check (default 2.0)
calibration_event_topic     Stamped, latched record of the offset in use (custom_msgs/CalibrationEvent,
                            default /calibration/imu_yaw_offset). Published at node start (status
                            "startup": a restart resets the offset!), after every applied calibration
                            (ok / warn_turned / warn_crab, window = IMU stamps of the first and last
                            sample) and when yaw_offset_deg is set by hand (set_by_parameter). Aborted
                            calibrations do not change the offset, so they do not replace this record;
                            they only appear on ~/calibration_result (whose JSON now has time_s).
"""
from __future__ import annotations

import json
import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from ekf_localization_pkg.calibration_event import (
    create_calibration_publisher,
    make_calibration_event,
)

try:
    from custom_msgs.msg import GnssHeading as _GnssHeading
except ImportError:
    _GnssHeading = None

try:
    from ublox_ubx_msgs.msg import UBXNavPVT as _UBXNavPVT
    _UBX_PVT_AVAILABLE = True
except ImportError:
    _UBXNavPVT = None
    _UBX_PVT_AVAILABLE = False


_EARTH_R_M = 6_371_000.0


# ── geometry helpers ──────────────────────────────────────────────────────────

def _gnss_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlon / 2.0) ** 2
    return 2.0 * _EARTH_R_M * math.asin(math.sqrt(a))


def _gnss_bearing_enu_rad(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Two-fix bearing → ENU yaw (rad). 0 = +x = East, +π/2 = +y = North."""
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dlon = math.radians(lon2 - lon1)
    y = math.sin(dlon) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlon)
    bearing_ned = math.atan2(y, x)              # 0 = N, +π/2 = E (CW from N)
    yaw_enu = math.pi / 2.0 - bearing_ned
    return math.atan2(math.sin(yaw_enu), math.cos(yaw_enu))


def _yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _ubx_scaled_to_deg(raw) -> float:
    """u-blox UBX-NAV-PVT head_mot/head_acc fields. Spec says int32/uint32 scaled
    by 1e-5 deg, but some ROS wrappers pre-scale to plain degrees.
    Heuristic: |raw| > 720 → still in raw scaled int form; else assume degrees."""
    v = float(raw)
    if abs(v) > 720.0:
        return v * 1e-5
    return v


def _head_mot_to_enu_rad(head_mot_raw) -> float:
    """u-blox head_mot (CW from N, deg) → ENU yaw (rad, CCW from E)."""
    bearing_ned = math.radians(_ubx_scaled_to_deg(head_mot_raw))
    yaw_enu = math.pi / 2.0 - bearing_ned
    return math.atan2(math.sin(yaw_enu), math.cos(yaw_enu))


# ── node ─────────────────────────────────────────────────────────────────────

class ImuYawCorrection(Node):

    def __init__(self) -> None:
        super().__init__("imu_yaw_correction")

        self.declare_parameter("yaw_offset_deg", 0.0)
        # Suspect calibrations (warn_turned / warn_crab) are not applied (status rejected_*).
        self.declare_parameter("reject_suspect", True)
        self.declare_parameter("input_topic", "/imu/data")
        self.declare_parameter("output_topic", "/imu/data_corrected")
        self.declare_parameter("gps_topic", "/fix")
        self.declare_parameter("ubx_pvt_topic", "/ubx_nav_pvt")
        self.declare_parameter("yaw_calibration_duration_s", 10.0)
        # 1.5 m / 15 deg: at pool speeds (~0.25 m/s) u-blox head_acc is ~11-12 deg, so the
        # old 5 deg gate rejected every head_mot sample and the 3 m two-fix fallback was
        # rarely reached -> calibration aborted silently (2026-10-14 pool tests). With an
        # RTK fix (~1-2 cm), a 1.5 m baseline still gives a ~1 deg bearing.
        self.declare_parameter("yaw_calibration_min_distance_m", 1.5)
        self.declare_parameter("head_acc_max_deg", 15.0)
        # Flag (not reject) a calibration whose IMU yaw spread over the window exceeds this:
        # the vehicle turned while calibrating, so bearing and heading are not comparable.
        self.declare_parameter("max_yaw_spread_deg", 10.0)
        self.declare_parameter("head_mot_min_samples", 5)
        self.declare_parameter("crab_correction", True)
        self.declare_parameter("odom_topic", "/odometry/filtered/local")
        self.declare_parameter("crab_min_speed_mps", 0.05)
        self.declare_parameter("crab_max_deg", 20.0)
        self.declare_parameter("calibration_event_topic", "/calibration/imu_yaw_offset")
        self.declare_parameter("heading_source", "auto")
        self.declare_parameter("dual_heading_topic", "/gnss/heading")
        self.declare_parameter("dual_heading_sigma_max_deg", 3.0)
        self.declare_parameter("dual_heading_min_samples", 10)
        self.declare_parameter("dual_heading_max_age_s", 2.0)

        input_topic: str = self.get_parameter("input_topic").value
        output_topic: str = self.get_parameter("output_topic").value
        gps_topic: str = self.get_parameter("gps_topic").value
        ubx_pvt_topic: str = self.get_parameter("ubx_pvt_topic").value

        # Latched (TRANSIENT_LOCAL) status topics: the calibration outcome and the offset in
        # use are visible live (ros2 topic echo) and recorded in every bag, instead of only in
        # a log line 10 s after the service already answered "started".
        _latched = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._result_pub = self.create_publisher(String, "~/calibration_result", _latched)
        self._offset_pub = self.create_publisher(Float64, "~/yaw_offset_deg", _latched)
        # Stamped record of the offset in use (time + value), see calibration_event_topic.
        self._event_pub = create_calibration_publisher(
            self, str(self.get_parameter("calibration_event_topic").value)
        )
        self._applying_calibration = False  # True while a calibration sets yaw_offset_deg

        # Yaw rotation cache (half-angle quaternion for orientation rotation about +Z).
        self._yaw_offset_rad: float = 0.0
        self._q_yaw_w: float = 1.0
        self._q_yaw_z: float = 0.0
        self._update_yaw_cache(float(self.get_parameter("yaw_offset_deg").value))
        self._publish_event(
            "startup", math.degrees(self._yaw_offset_rad),
            detail={"note": "node started; offset from the yaw_offset_deg parameter "
                            "(0 = not calibrated since this start)"},
        )

        # Latest sensor state (for calibration).
        self._latest_imu: Imu | None = None
        self._latest_fix: NavSatFix | None = None

        # Calibration state.
        self._cal_active: bool = False
        self._cal_start_time = None
        self._cal_start_fix: NavSatFix | None = None
        self._cal_yaw_samples: list[float] = []
        self._cal_head_mot_samples: list[tuple[float, float]] = []  # (yaw_enu_rad, head_acc_deg)
        self._cal_head_mot_rejected: list[float] = []  # head_acc_deg of gated-out samples
        self._cal_vel_samples: list[tuple[float, float]] = []  # body (vx, vy) m/s
        self._cal_first_stamp = None  # IMU header stamp of the first / last yaw sample in the window
        self._cal_last_stamp = None
        self._cal_timer = None
        # Dual-antenna reference: latest /gnss/heading (+ node-clock receive time) and the window's samples.
        self._latest_dual = None
        self._latest_dual_rx = None
        self._cal_mode = "course"  # "dual_antenna" | "course" for the running window
        self._cal_dual_unavailable = None  # auto -> course: why the dual heading was not used
        self._cal_dual_samples: list[tuple[float, float, float]] = []  # (yaw_enu_rad, sigma_deg, baseline_m)
        self._cal_dual_rejected: dict[str, int] = {}

        # I/O.
        # Publisher: RELIABLE so downstream consumers (local EKF, anything
        # else fusing /imu/data_corrected) never silently lose messages
        # under callback-queue load. The Xsens publishes /imu/data RELIABLE
        # at 100 Hz; we preserve that delivery semantic. Earlier the
        # publisher used qos_profile_sensor_data (BEST_EFFORT, depth=5).
        # The bags recorded with that earlier code carry BEST_EFFORT in
        # their stored offered_qos_profiles — see metadata.yaml — and
        # cannot be retroactively upgraded. Future bags recorded with this
        # fix in place will store RELIABLE.
        _imu_pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(Imu, output_topic, _imu_pub_qos)
        # Subscribers stay sensor-style (BEST_EFFORT) so they're compatible
        # with both RELIABLE and BEST_EFFORT upstreams. /imu/data is
        # published RELIABLE by the Xsens driver; /gps and /ubx_nav_pvt
        # are usually RELIABLE too. RELIABLE→BEST_EFFORT is a compatible
        # combo, so this works in both live and offline-replay paths.
        self.create_subscription(Imu, input_topic, self._on_imu, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, gps_topic, self._on_gps, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value), self._on_odom,
            qos_profile_sensor_data,
        )

        self._ubx_enabled = bool(ubx_pvt_topic) and _UBX_PVT_AVAILABLE
        if self._ubx_enabled:
            self.create_subscription(
                _UBXNavPVT, ubx_pvt_topic, self._on_ubx_pvt, qos_profile_sensor_data
            )
        elif ubx_pvt_topic and not _UBX_PVT_AVAILABLE:
            self.get_logger().warn(
                "ublox_ubx_msgs not available — head_mot path disabled, only "
                "two-fix bearing fallback will be used in calibration."
            )

        if _GnssHeading is not None:
            self.create_subscription(
                _GnssHeading, str(self.get_parameter("dual_heading_topic").value),
                self._on_dual_heading, 10,
            )
        else:
            self.get_logger().warn("custom_msgs/GnssHeading not available - dual-antenna reference disabled")

        self.add_on_set_parameters_callback(self._on_param_change)
        self.create_service(Trigger, "~/calibrate_yaw_offset", self._on_calibrate_request)

        self.get_logger().info(
            f"ImuYawCorrection: in='{input_topic}' out='{output_topic}'  "
            f"yaw_offset_deg={math.degrees(self._yaw_offset_rad):+.3f}°"
        )
        self.get_logger().info(
            f"Calibration sources: gps='{gps_topic}', "
            f"ubx_pvt='{ubx_pvt_topic if self._ubx_enabled else 'disabled'}'  "
            f"(window {float(self.get_parameter('yaw_calibration_duration_s').value):.1f}s)"
        )

    # ------------------------------------------------------------------

    def _update_yaw_cache(self, yaw_offset_deg: float) -> None:
        self._yaw_offset_rad = math.radians(yaw_offset_deg)
        self._q_yaw_w = math.cos(self._yaw_offset_rad / 2.0)
        self._q_yaw_z = math.sin(self._yaw_offset_rad / 2.0)
        self._offset_pub.publish(Float64(data=float(yaw_offset_deg)))

    def _publish_result(self, **fields) -> None:
        fields["offset_applied_deg"] = round(math.degrees(self._yaw_offset_rad), 3)
        # Node clock (Jetson clock, same as the sensor stamps): the String has no header.
        fields["time_s"] = round(self.get_clock().now().nanoseconds * 1e-9, 3)
        self._result_pub.publish(String(data=json.dumps(fields)))

    def _publish_event(self, status: str, offset_deg: float, window_start=None, window_end=None,
                       detail: dict | None = None) -> None:
        """Stamped, latched record of the offset in use (see calibration_event_topic)."""
        if self._event_pub is None:
            return
        self._event_pub.publish(make_calibration_event(
            self.get_clock().now().to_msg(), "imu_yaw_offset", status,
            value=offset_deg, unit="deg",
            window_start=window_start, window_end=window_end, detail=detail,
        ))

    def _on_param_change(self, params) -> SetParametersResult:
        for p in params:
            if p.name == "yaw_offset_deg":
                try:
                    val = float(p.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason="yaw_offset_deg must be a number"
                    )
                old_deg = math.degrees(self._yaw_offset_rad)
                self._update_yaw_cache(val)
                if not self._applying_calibration:
                    # Set by hand (ros2 param set / launch override): record it with its time.
                    self._publish_event(
                        "set_by_parameter", val, detail={"offset_old_deg": round(old_deg, 3)}
                    )
                self.get_logger().info(
                    f"yaw_offset_deg → {val:+.3f}° (applies to next /imu/data message)"
                )
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------

    def _on_imu(self, msg: Imu) -> None:
        self._latest_imu = msg

        out = Imu()
        out.header = msg.header
        out.orientation_covariance     = msg.orientation_covariance
        out.angular_velocity            = msg.angular_velocity
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration            = msg.linear_acceleration
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance

        if self._q_yaw_z == 0.0:
            out.orientation = msg.orientation
        else:
            qx = msg.orientation.x
            qy = msg.orientation.y
            qz = msg.orientation.z
            qw = msg.orientation.w
            cz, sz = self._q_yaw_w, self._q_yaw_z
            # q_out = q_yaw_offset ⊗ q_in,   q_yaw_offset = (0, 0, sz, cz)
            out.orientation.w = cz * qw - sz * qz
            out.orientation.x = cz * qx - sz * qy
            out.orientation.y = cz * qy + sz * qx
            out.orientation.z = cz * qz + sz * qw

        self._pub.publish(out)

    def _on_gps(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:
            return
        if abs(msg.latitude) < 0.1 and abs(msg.longitude) < 0.1:
            return
        self._latest_fix = msg

    def _on_odom(self, msg: Odometry) -> None:
        if self._cal_active:
            v = msg.twist.twist.linear
            self._cal_vel_samples.append((float(v.x), float(v.y)))

    def _on_ubx_pvt(self, msg) -> None:
        if not self._cal_active:
            return
        # Extract head_mot/head_acc; tolerate field-name variations across ublox driver versions.
        try:
            head_mot_raw = msg.head_mot
            head_acc_raw = msg.head_acc
        except AttributeError:
            return
        head_acc_deg = _ubx_scaled_to_deg(head_acc_raw)
        max_acc_deg = float(self.get_parameter("head_acc_max_deg").value)
        if head_acc_deg <= 0.0 or head_acc_deg > max_acc_deg:
            self._cal_head_mot_rejected.append(head_acc_deg)
            return
        yaw_enu = _head_mot_to_enu_rad(head_mot_raw)
        self._cal_head_mot_samples.append((yaw_enu, head_acc_deg))

    def _on_dual_heading(self, msg) -> None:
        self._latest_dual = msg
        self._latest_dual_rx = self.get_clock().now()
        if not self._cal_active or self._cal_mode != "dual_antenna":
            return
        max_sigma = float(self.get_parameter("dual_heading_sigma_max_deg").value)
        if not msg.valid:
            reason = msg.reason or "invalid"
        elif not math.isfinite(msg.sigma_deg) or msg.sigma_deg > max_sigma:
            reason = f"sigma > {max_sigma:.1f} deg"
        else:
            self._cal_dual_samples.append((float(msg.yaw_enu_rad), float(msg.sigma_deg), float(msg.baseline_m)))
            return
        self._cal_dual_rejected[reason] = self._cal_dual_rejected.get(reason, 0) + 1

    def _dual_unavailable_reason(self):
        """None if a fresh, valid dual-antenna heading is available, else why not."""
        if _GnssHeading is None:
            return "custom_msgs/GnssHeading not available"
        if self._latest_dual is None:
            return "no /gnss/heading received (dual_gnss_heading not running?)"
        age = (self.get_clock().now() - self._latest_dual_rx).nanoseconds * 1e-9
        if age > float(self.get_parameter("dual_heading_max_age_s").value):
            return f"/gnss/heading is {age:.1f} s old"
        if not self._latest_dual.valid:
            return self._latest_dual.reason or "/gnss/heading not valid"
        return None

    # ------------------------------------------------------------------
    # Calibration

    def _on_calibrate_request(self, request, response):
        duration = float(self.get_parameter("yaw_calibration_duration_s").value)
        if self._cal_active:
            response.success = False
            response.message = "Yaw calibration already in progress"
            return response
        if self._latest_imu is None:
            response.success = False
            response.message = "No /imu/data received yet"
            return response

        source = str(self.get_parameter("heading_source").value).strip().lower()
        if source not in ("auto", "dual_antenna", "course"):
            response.success = False
            response.message = f"heading_source must be auto, dual_antenna or course (is {source!r})"
            return response
        dual_reason = self._dual_unavailable_reason() if source != "course" else "heading_source = course"
        if source == "dual_antenna" and dual_reason is not None:
            self._abort(f"dual-antenna heading not available: {dual_reason}", heading_source="dual_antenna")
            response.success = False
            response.message = f"Dual-antenna heading not available: {dual_reason}"
            return response
        self._cal_mode = "dual_antenna" if dual_reason is None else "course"
        self._cal_dual_unavailable = None if self._cal_mode == "dual_antenna" else dual_reason
        if self._cal_mode == "course" and self._latest_fix is None:
            response.success = False
            response.message = "No /fix received yet (will need it for two-fix fallback)"
            if source == "auto":
                response.message += f"; dual-antenna heading not available: {dual_reason}"
            return response

        self._cal_active = True
        self._cal_start_time = self.get_clock().now()
        self._cal_start_fix = self._latest_fix
        self._cal_yaw_samples = []
        self._cal_head_mot_samples = []
        self._cal_head_mot_rejected = []
        self._cal_vel_samples = []
        self._cal_dual_samples = []
        self._cal_dual_rejected = {}
        self._cal_first_stamp = None
        self._cal_last_stamp = None
        self._cal_timer = self.create_timer(0.1, self._on_calibration_tick)
        self._publish_result(status="running", duration_s=duration, heading_source=self._cal_mode,
                             dual_unavailable_reason=self._cal_dual_unavailable)

        # success=True only means the window STARTED. The outcome (ok / warn / aborted)
        # arrives after the window on ~/calibration_result.
        response.success = True
        if self._cal_mode == "dual_antenna":
            response.message = (
                f"Yaw calibration STARTED (not finished) — dual-antenna heading: keep the vehicle still "
                f"(or straight) at the surface for {duration:.0f} s. "
                f"Result: ros2 topic echo /imu_yaw_correction/calibration_result"
            )
        else:
            response.message = (
                f"Yaw calibration STARTED (not finished) — drive forward in a straight line for "
                f"{duration:.0f} s. Heading source: "
                f"{'head_mot (preferred)' if self._ubx_enabled else 'two-fix only (head_mot disabled)'}"
                + (f" (dual-antenna heading not used: {dual_reason})" if source == "auto" else "")
                + ". Result: ros2 topic echo /imu_yaw_correction/calibration_result"
            )
        self.get_logger().info(response.message)
        return response

    def _on_calibration_tick(self) -> None:
        if not self._cal_active or self._cal_start_time is None:
            return

        if self._latest_imu is not None:
            o = self._latest_imu.orientation
            self._cal_yaw_samples.append(_yaw_from_quat(o.x, o.y, o.z, o.w))
            if self._cal_first_stamp is None:
                self._cal_first_stamp = self._latest_imu.header.stamp
            self._cal_last_stamp = self._latest_imu.header.stamp

        duration = float(self.get_parameter("yaw_calibration_duration_s").value)
        elapsed = (self.get_clock().now() - self._cal_start_time).nanoseconds / 1e9
        if elapsed >= duration:
            self._finish_calibration()

    def _finish_calibration(self) -> None:
        if self._cal_timer is not None:
            self._cal_timer.cancel()
            self._cal_timer = None
        self._cal_active = False

        if not self._cal_yaw_samples:
            self._abort("no IMU yaw samples")
            return

        if self._cal_mode == "dual_antenna":
            ref = self._reference_dual()
        else:
            ref = self._reference_course()
        if ref is None:
            return  # aborted inside, offset unchanged
        bearing_rad, source_str, distance, crab_deg, crab_info, crab_ok, src_info = ref

        # Circular average of IMU yaw across the window, plus its spread: a large spread
        # means the vehicle turned while calibrating (bearing and heading not comparable).
        sx = sum(math.sin(y) for y in self._cal_yaw_samples)
        cx = sum(math.cos(y) for y in self._cal_yaw_samples)
        avg_yaw_rad = math.atan2(sx, cx)
        spread_deg = max(
            abs(math.degrees(math.atan2(math.sin(y - avg_yaw_rad), math.cos(y - avg_yaw_rad))))
            for y in self._cal_yaw_samples
        )

        diff = bearing_rad - avg_yaw_rad
        diff_wrapped = math.atan2(math.sin(diff), math.cos(diff))
        new_offset_deg = math.degrees(diff_wrapped)
        old_offset_deg = math.degrees(self._yaw_offset_rad)

        max_spread = float(self.get_parameter("max_yaw_spread_deg").value)
        status = "ok" if spread_deg <= max_spread else "warn_turned"
        if status == "ok" and not crab_ok:
            status = "warn_crab"
        reason = None
        if status != "ok" and bool(self.get_parameter("reject_suspect").value):
            # Suspect result (vehicle turned / crab too large): keep the old offset (lake 12-11: two
            # warn_turned results with IMU spread ~26 deg were applied and corrupted the heading).
            status = "rejected_turned" if status == "warn_turned" else "rejected_crab"
            reason = (f"IMU yaw spread {spread_deg:.1f}° > {max_spread:g}° (vehicle turned)"
                      if status == "rejected_turned" else f"crab not usable ({crab_info})")
        if not status.startswith("rejected"):
            # Apply via parameter; the on-set callback updates the rotation cache.
            self._applying_calibration = True
            try:
                self.set_parameters([
                    Parameter("yaw_offset_deg", Parameter.Type.DOUBLE, new_offset_deg)
                ])
            finally:
                self._applying_calibration = False
        self._publish_result(
            status=status,
            reason=reason,
            applied=not status.startswith("rejected"),
            source=source_str,
            heading_source=self._cal_mode,
            dual_unavailable_reason=self._cal_dual_unavailable,
            gnss_bearing_enu_deg=round(math.degrees(bearing_rad), 2),
            avg_imu_yaw_deg=round(math.degrees(avg_yaw_rad), 2),
            imu_yaw_spread_deg=round(spread_deg, 1),
            offset_old_deg=round(old_offset_deg, 2),
            offset_new_deg=round(new_offset_deg, 2),
            distance_m=None if distance is None else round(distance, 2),
            crab_deg=None if crab_deg is None else round(crab_deg, 1),
            crab_info=crab_info,
            **src_info,
        )
        if status.startswith("rejected"):
            # Offset unchanged -> no new calibration record (same as an abort).
            self.get_logger().warn(
                f"Yaw calibration REJECTED ({reason}); offset stays {old_offset_deg:+.2f}° "
                f"(candidate {new_offset_deg:+.2f}°). Hold the vehicle still and calibrate again.")
            return
        # Stamped record (time + value): window = IMU stamps of the first and last yaw sample.
        self._publish_event(
            status, new_offset_deg,
            window_start=self._cal_first_stamp, window_end=self._cal_last_stamp,
            detail=dict(
                offset_old_deg=round(old_offset_deg, 3),
                n_imu_samples=len(self._cal_yaw_samples),
                imu_yaw_spread_deg=round(spread_deg, 1),
                source=source_str,
                heading_source=self._cal_mode,
                crab_deg=None if crab_deg is None else round(crab_deg, 1),
                **{k: v for k, v in src_info.items() if k in ("n_heading", "heading_sigma_deg", "baseline_m")},
            ),
        )
        text = (
            f"Yaw calibration {'complete' if status == 'ok' else 'APPLIED BUT SUSPECT (' + status + ')'}. "
            f"Source: {source_str}; {crab_info}. Heading(ENU)={math.degrees(bearing_rad):+.3f}°, "
            f"avg IMU yaw={math.degrees(avg_yaw_rad):+.3f}° (spread {spread_deg:.1f}°)  →  "
            f"yaw_offset_deg {old_offset_deg:+.2f}° → {new_offset_deg:+.3f}° (applied to /imu/data_corrected)."
        )
        # Two separate call sites: rclpy raises "Logger severity cannot be changed between calls" if one
        # call site logs with different severities (an ok calibration after a suspect one crashed the node).
        if status == "ok":
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)

    def _reference_dual(self):
        """Reference = circular mean of the dual-antenna vehicle headings in the window (no crab: it is a heading).

        Returns (bearing_rad, source_str, distance, crab_deg, crab_info, crab_ok, info) or None after an abort.
        """
        n = len(self._cal_dual_samples)
        n_min = int(self.get_parameter("dual_heading_min_samples").value)
        info = dict(
            n_heading=n,
            heading_rejected=dict(self._cal_dual_rejected),
            dual_heading_sigma_max_deg=float(self.get_parameter("dual_heading_sigma_max_deg").value),
        )
        if n < n_min:
            self._abort(f"dual-antenna heading: only {n} valid epochs in the window (need {n_min})",
                        heading_source="dual_antenna", **info)
            return None
        sx = sum(math.sin(y) for y, _, _ in self._cal_dual_samples)
        cx = sum(math.cos(y) for y, _, _ in self._cal_dual_samples)
        bearing_rad = math.atan2(sx, cx)
        sigma = sum(s for _, s, _ in self._cal_dual_samples) / n
        baseline = sum(b for _, _, b in self._cal_dual_samples) / n
        info.update(heading_sigma_deg=round(sigma, 2), baseline_m=round(baseline, 3))
        source_str = f"dual_antenna (N={n}, mean sigma={sigma:.2f}°, baseline={baseline:.3f} m)"
        crab_info = "crab not applied (dual-antenna heading is a heading, not a course)"
        return bearing_rad, source_str, None, None, crab_info, True, info

    def _reference_course(self):
        """Reference = course over ground (head_mot or two-fix bearing) minus the crab angle (previous method).

        Returns (bearing_rad, source_str, distance, crab_deg, crab_info, crab_ok, info) or None after an abort.
        """
        # head_mot bookkeeping for the result (why samples were or were not used).
        n_acc = len(self._cal_head_mot_samples)
        n_rej = len(self._cal_head_mot_rejected)
        rej_sorted = sorted(self._cal_head_mot_rejected)
        rej_median = rej_sorted[n_rej // 2] if n_rej else None
        hm_info = dict(
            head_mot_accepted=n_acc,
            head_mot_rejected=n_rej,
            head_mot_rejected_median_acc_deg=None if rej_median is None else round(rej_median, 1),
            head_acc_max_deg=float(self.get_parameter("head_acc_max_deg").value),
        )

        # Pick heading source.
        min_head_mot = int(self.get_parameter("head_mot_min_samples").value)
        bearing_rad = None
        source_str = ""
        distance = None
        if n_acc >= min_head_mot:
            sx = sum(math.sin(b) for b, _ in self._cal_head_mot_samples)
            cx = sum(math.cos(b) for b, _ in self._cal_head_mot_samples)
            bearing_rad = math.atan2(sx, cx)
            avg_acc = sum(a for _, a in self._cal_head_mot_samples) / n_acc
            source_str = f"head_mot (N={n_acc}, avg head_acc={avg_acc:.2f}°)"
        else:
            # Two-fix fallback.
            if self._cal_start_fix is None or self._latest_fix is None:
                self._abort(
                    f"head_mot insufficient ({n_acc} accepted, need {min_head_mot}) "
                    "and no fixes for fallback", **hm_info)
                return None
            distance = _gnss_distance_m(
                self._cal_start_fix.latitude, self._cal_start_fix.longitude,
                self._latest_fix.latitude,    self._latest_fix.longitude,
            )
            min_dist = float(self.get_parameter("yaw_calibration_min_distance_m").value)
            if distance < min_dist:
                self._abort(
                    f"head_mot insufficient ({n_acc} accepted, need {min_head_mot}) and "
                    f"two-fix fallback only moved {distance:.2f} m (need >= {min_dist:.2f} m)",
                    distance_m=round(distance, 2), **hm_info)
                return None
            bearing_rad = _gnss_bearing_enu_rad(
                self._cal_start_fix.latitude, self._cal_start_fix.longitude,
                self._latest_fix.latitude,    self._latest_fix.longitude,
            )
            source_str = f"two-fix bearing (distance={distance:.2f} m)"

        # Crab correction: bearing is the course over ground; heading = course - crab.
        crab_deg = None
        crab_info = "crab correction off"
        crab_ok = True
        if bool(self.get_parameter("crab_correction").value):
            n_v = len(self._cal_vel_samples)
            if n_v >= 5:
                vx = sum(v[0] for v in self._cal_vel_samples) / n_v
                vy = sum(v[1] for v in self._cal_vel_samples) / n_v
                if math.hypot(vx, vy) >= float(self.get_parameter("crab_min_speed_mps").value):
                    crab_deg = math.degrees(math.atan2(vy, vx))
                    if abs(crab_deg) <= float(self.get_parameter("crab_max_deg").value):
                        bearing_rad -= math.radians(crab_deg)
                        crab_info = f"crab {crab_deg:+.1f}° subtracted (body v {vx:+.2f},{vy:+.2f} m/s)"
                    else:
                        crab_ok = False
                        crab_info = (f"crab {crab_deg:+.1f}° NOT applied (> crab_max_deg; "
                                     "drive straight forward)")
                else:
                    crab_info = f"crab not applied (body speed {math.hypot(vx, vy):.2f} m/s too low)"
            else:
                crab_info = "crab not applied (no local EKF odometry during the window)"

        return bearing_rad, source_str, distance, crab_deg, crab_info, crab_ok, hm_info

    def _abort(self, reason: str, **fields) -> None:
        self.get_logger().warn(
            f"Yaw calibration ABORTED — {reason}. yaw_offset_deg UNCHANGED at "
            f"{math.degrees(self._yaw_offset_rad):+.2f}°."
        )
        self._publish_result(status="aborted", reason=reason, **fields)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuYawCorrection()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
