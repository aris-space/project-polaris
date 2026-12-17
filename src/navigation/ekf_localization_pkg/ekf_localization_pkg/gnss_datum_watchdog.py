import json
import math
import signal
from collections import deque
import subprocess
import tempfile
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from pyproj import Transformer

from ekf_localization_pkg.global_ekf_to_navsatfix import _utm_epsg
from ekf_localization_pkg.speed_gate import (
    DEFAULT_MAX_SPEED_MPS,
    DEFAULT_RECOVER_AFTER_S,
    DEFAULT_TRIP_AFTER_S,
    SpeedGate,
)

_DEG2RAD = math.pi / 180.0
_EARTH_R_M = 6_371_000.0


def navsat_datum_yaml(lat: float, lon: float) -> str:
    """Parameter file with navsat_transform's datum.

    robot_localization reads `datum` as [latitude, longitude, YAW in rad] (the yaw of the
    world frame relative to ENU), NOT [lat, lon, altitude]. Writing the altitude there
    (until 2026-12-13) rotated navsat_transform's map<->UTM transform by (alt mod 2*pi):
    at Goldbach 453.015 m -> 35.9 deg, so /gps/filtered was rotated about the datum.
    The map frame is ENU-aligned (gps_to_map_position, global_ekf_to_navsatfix), so the yaw
    is 0. The datum altitude is passed separately (datum_alt launch argument).
    """
    return (
        "navsat_transform_node:\n"
        "  ros__parameters:\n"
        f"    datum: [{float(lat)!r}, {float(lon)!r}, 0.0]\n"
    )


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    dlat = (lat2 - lat1) * _DEG2RAD
    dlon = (lon2 - lon1) * _DEG2RAD
    a = (
        math.sin(dlat / 2) ** 2
        + math.cos(lat1 * _DEG2RAD) * math.cos(lat2 * _DEG2RAD) * math.sin(dlon / 2) ** 2
    )
    return 2.0 * _EARTH_R_M * math.asin(math.sqrt(a))

try:
    from ublox_ubx_msgs.msg import UBXNavHPPosLLH as _UBXNavHPPosLLH
    _HPPOSLLH_AVAILABLE = True
except ImportError:
    _UBXNavHPPosLLH = None
    _HPPOSLLH_AVAILABLE = False

try:
    from ublox_ubx_msgs.msg import UBXNavPVT as _UBXNavPVT
    _PVT_AVAILABLE = True
except ImportError:
    _UBXNavPVT = None
    _PVT_AVAILABLE = False

# UBX-NAV-HPPOSLLH h_acc field is in 0.1 mm units
_HPPOSLLH_H_ACC_TO_M = 1e-4


class GnssDatumWatchdog(Node):
    """
    Waits for a quality-gated GNSS fix, then spawns navsat_transform_node and
    ekf_global_node via navsat_global_ekf.launch.py with that fix as the datum.

    This guarantees navsat_transform never starts at null-island (0°, 0°): the
    GPS-dependent nodes are only launched once a valid position is confirmed.
    The local EKF (IMU + DVL + pressure) runs from system start, independently.

    Quality gate (both must pass when h_acc topic is available):
      - NavSatFix.status >= 0   (valid fix, not STATUS_NO_FIX)
      - |lat| > 0.1° and |lon| > 0.1°   (null-island guard)
      - UBX-NAV-HPPOSLLH h_acc > 0 and <= h_acc_max_m

    Fallback: if no fix passes the h_acc gate within h_acc_fallback_after_s of
    the first fix that passes the status and null-island checks, the gate
    widens to h_acc_fallback_max_m and a WARNING is logged. A datum locked this
    way shifts the whole mission by up to that accuracy.

    At lock it publishes, latched (TRANSIENT_LOCAL):
      /gnss_datum    the locked fix = map-frame origin (mission_manager)
      /odom_origin   lat/lon/alt of odom-frame (0, 0, 0) = datum minus the local
                     EKF position at lock (ros2_receiver -> Pixhawk
                     GPS_GLOBAL_ORIGIN, since ArduSub is fed odom-frame poses).
                     Assumes the odom frame is ENU-aligned, like the global EKF
                     path (map_yaw_offset_rad = 0).

    Parameters
    ----------
    fix_topic            NavSatFix topic                      (default /fix)
    h_acc_topic          UBXNavHPPosLLH accuracy topic        (default /ubx_nav_hp_pos_llh)
    h_acc_max_m          Max acceptable horizontal accuracy   (default 0.50 m)
    h_acc_fallback_max_m Widened h_acc gate after the timeout (default 5.0 m)
    h_acc_fallback_after_s  Time without an h_acc_max_m fix before widening
                         (default 300 s — fits an NTRIP cold start)
    max_fix_distance_m   Max haversine distance from datum    (default 100000 m = 100 km)
    imu_topic            IMU topic forwarded to navsat        (default /imu/data_corrected)
    odom_topic           Local odom forwarded to navsat       (default /odometry/filtered/local)
    navsat_params_file   Base navsat_transform YAML path      (default: package navsat_transform.yaml)
    global_ekf_params_file  Global EKF YAML path             (default: package ekf_global.yaml)
    use_global_ekf       Also launch ekf_global_node         (default true)
    sbl_mode             SBL in the global EKF: off (default) | shadow (filter runs, not fused) | fuse
    sbl_params_file      sbl_position_filter YAML path       (default: package sbl_position_filter.yaml)

    After the datum is set, every incoming fix is validated by:
      - status >= 0 and |lat| > 0.1° (null-island guard)
      - haversine distance from datum <= max_fix_distance_m
      - post-lock accuracy gate (post_lock_gate, default on): the SAME-EPOCH
        UBX-NAV-HPPOSLLH h_acc (matched by header stamp) must be
        <= post_lock_h_acc_max_m and, if UBX-NAV-PVT of that epoch is
        available, gnss_fix_ok must be true. After any rejection the gate stays
        closed until post_lock_reentry_good_fixes consecutive good fixes.
        The fix's position_covariance is replaced by the same-epoch h_acc^2
        (post_lock_replace_covariance): the ublox NavSatFix carries the
        PREVIOUS epoch's covariance, so the first degraded fixes on a dive
        still claimed RTK accuracy (2026-10-14 pool: fixes up to 36 m wrong
        reached the global EKF, the first ones with sigma ~0.01 m).
    Valid fixes are republished on /gps/validated; navsat_transform subscribes
    to that topic instead of the raw fix topic so garbage fixes never reach it.
    Gate state + counters: latched JSON on ~/gnss_gate.
    """

    def __init__(self) -> None:
        super().__init__("gnss_datum_watchdog")

        self.declare_parameter("fix_topic", "/fix")
        self.declare_parameter("h_acc_topic", "/ubx_nav_hp_pos_llh")
        self.declare_parameter("h_acc_max_m", 0.50)
        self.declare_parameter("h_acc_fallback_max_m", 5.0)
        self.declare_parameter("h_acc_fallback_after_s", 300.0)
        self.declare_parameter("max_fix_distance_m", 100_000.0)
        self.declare_parameter("post_lock_gate", True)
        # 0.30 -> 1.5 m (Gleb 2026-11-25): GNSS that is clearly better than the SBL (float at the surface, maybe
        # under clear ice) is FUSED with its honest same-epoch covariance h_acc^2 instead of dropped; the same
        # threshold mutes the SBL in sbl_position_filter (gnss_mute_h_acc_m), so there is no band where neither is
        # used. Protection against wrong accuracy reports stays: same-epoch h_acc, gnss_fix_ok, 3-fix re-entry.
        # PRELIMINARY: to be checked by a GNSS replay (lake 10-22 / June grid) before it goes to the vehicle.
        # Offline check 2026-11-25 (gnss_hacc_honesty_nodr.py; reference = RTK fixes before/after, no dead
        # reckoning): the claimed h_acc of non-RTK fixes (0.3-1.5 m) is honest in all checked bags, open water and
        # near ice (Zermatt 04-30): error ~0.4-0.5 x h_acc, > 3 x h_acc in <= 0.1 %, worst 1.9 m. (An earlier
        # version with the old recorded local EKF as reference showed a 95 m fix and "dishonest near ice" - both
        # were reference artefacts.) GNSS under clear ice from depth is still untested (calibration item, March).
        self.declare_parameter("post_lock_h_acc_max_m", 1.5)
        # Jump check (a precaution, not driven by the data above; cf. the 2026-10-14 pool fixes up to 36 m wrong):
        # a fix must agree with the previous gate-passing fix moved by the local-EKF displacement
        # (DVL + IMU), within max(post_lock_jump_floor_m, post_lock_jump_sigma * combined h_acc). Not applied across
        # gaps longer than post_lock_jump_max_gap_s (after a dive the first fixes re-open the gate as before).
        self.declare_parameter("post_lock_jump_check", True)
        self.declare_parameter("post_lock_jump_floor_m", 2.0)
        self.declare_parameter("post_lock_jump_sigma", 4.0)
        self.declare_parameter("post_lock_jump_max_gap_s", 5.0)
        self.declare_parameter("post_lock_reentry_good_fixes", 3)
        self.declare_parameter("post_lock_replace_covariance", True)
        self.declare_parameter("pvt_topic", "/ubx_nav_pvt")
        self.declare_parameter("ubx_stamp_match_max_s", 0.05)
        self.declare_parameter("ubx_pending_timeout_s", 0.3)
        self.declare_parameter("imu_topic", "/imu/data_corrected")
        self.declare_parameter("odom_topic", "/odometry/filtered/local")
        # Local-EKF speed plausibility (speed_gate.py): no datum lock and no dead reckoning on an
        # implausible local EKF. <= 0 disables it.
        self.declare_parameter("local_max_speed_mps", DEFAULT_MAX_SPEED_MPS)
        self.declare_parameter("local_speed_trip_after_s", DEFAULT_TRIP_AFTER_S)
        self.declare_parameter("local_speed_recover_after_s", DEFAULT_RECOVER_AFTER_S)
        self.declare_parameter("navsat_params_file", "")
        self.declare_parameter("global_ekf_params_file", "")
        self.declare_parameter("use_global_ekf", True)
        self.declare_parameter("sbl_mode", "off")
        self.declare_parameter("sbl_params_file", "")
        # ── Bootstrap: publish a one-shot PoseWithCovarianceStamped to
        # /ekf_global_node/set_pose at watchdog spawn time, so the global EKF
        # starts from a known-correct state (datum origin, local-EKF orientation)
        # instead of cold-starting at (0,0,0,...) and converging through bad
        # TF lookups during the first second.
        self.declare_parameter("bootstrap_set_pose", True)
        self.declare_parameter("bootstrap_set_pose_topic", "/ekf_global_node/set_pose")
        self.declare_parameter("bootstrap_delay_s", 12.0)
        self.declare_parameter("bootstrap_pose_cov_xy_m2", 0.01)
        self.declare_parameter("bootstrap_pose_cov_z_m2", 0.01)
        self.declare_parameter("bootstrap_pose_cov_rpy_rad2", 0.001)

        fix_topic: str = self.get_parameter("fix_topic").value
        h_acc_topic: str = self.get_parameter("h_acc_topic").value
        self._h_acc_max_m: float = self.get_parameter("h_acc_max_m").value
        self._h_acc_fallback_max_m: float = float(
            self.get_parameter("h_acc_fallback_max_m").value
        )
        self._h_acc_fallback_after_s: float = float(
            self.get_parameter("h_acc_fallback_after_s").value
        )
        # Set by the first fix that passes status + null-island; starts the
        # fallback timer. _fallback_active flips once, when the gate widens.
        self._t_first_valid_fix_s: float | None = None
        self._fallback_active = False
        self._max_fix_distance_m: float = self.get_parameter("max_fix_distance_m").value
        self._gate_enabled: bool = bool(self.get_parameter("post_lock_gate").value)
        self._gate_h_acc_max_m: float = float(self.get_parameter("post_lock_h_acc_max_m").value)
        self._jump_check: bool = bool(self.get_parameter("post_lock_jump_check").value)
        self._jump_floor_m: float = float(self.get_parameter("post_lock_jump_floor_m").value)
        self._jump_sigma: float = float(self.get_parameter("post_lock_jump_sigma").value)
        self._jump_max_gap_s: float = float(self.get_parameter("post_lock_jump_max_gap_s").value)
        # previous fix that passed the accuracy checks: (stamp_s, east_m, north_m, odom_x, odom_y, h_acc)
        self._jump_prev = None
        self._n_gps_rejected_jump = 0
        self._gate_reentry_n: int = int(self.get_parameter("post_lock_reentry_good_fixes").value)
        self._gate_replace_cov: bool = bool(self.get_parameter("post_lock_replace_covariance").value)
        self._ubx_match_max_s: float = float(self.get_parameter("ubx_stamp_match_max_s").value)
        self._ubx_pending_timeout_s: float = float(
            self.get_parameter("ubx_pending_timeout_s").value
        )
        # Same-epoch UBX data keyed by header stamp (they arrive before the /fix of the
        # same epoch): (stamp_s, h_acc_m) and (stamp_s, gnss_fix_ok, carr_soln).
        self._hp_ring: deque = deque(maxlen=50)
        self._pvt_ring: deque = deque(maxlen=50)
        self._gate_open = True
        self._gate_good_streak = 0
        self._n_gps_rejected_gate = 0
        self._gate_last_reason = ""
        # Fixes waiting for their same-epoch HPPOSLLH. The /fix subscription is created
        # before the HPPOSLLH one, and both messages of an epoch arrive within ~1 ms, so
        # the single-threaded executor often runs the /fix callback first. Rejecting
        # those as "no same-epoch h_acc" made the gate flap at the surface with RTK
        # fixed (2026-10-15: only 25 of ~250 good fixes forwarded). Instead the fix
        # waits here until its HPPOSLLH arrives (or expires after
        # ubx_pending_timeout_s). (stamp_s, msg, dist_m)
        self._pending: deque = deque(maxlen=20)
        self._imu_topic: str = self.get_parameter("imu_topic").value
        self._odom_topic: str = self.get_parameter("odom_topic").value
        self._navsat_params: str = self.get_parameter("navsat_params_file").value
        self._global_ekf_params: str = self.get_parameter("global_ekf_params_file").value
        self._use_global_ekf: bool = bool(self.get_parameter("use_global_ekf").value)
        self._sbl_mode: str = str(self.get_parameter("sbl_mode").value).strip().lower()
        if self._sbl_mode not in ("off", "shadow", "fuse"):
            self.get_logger().warn(f"sbl_mode '{self._sbl_mode}' unknown -> off")
            self._sbl_mode = "off"
        self._sbl_params: str = self.get_parameter("sbl_params_file").value
        self._fix_topic = fix_topic
        self._use_sim_time: bool = bool(self.get_parameter("use_sim_time").value)

        self._bootstrap_set_pose: bool = bool(
            self.get_parameter("bootstrap_set_pose").value
        )
        self._bootstrap_set_pose_topic: str = str(
            self.get_parameter("bootstrap_set_pose_topic").value
        )
        self._bootstrap_delay_s: float = float(
            self.get_parameter("bootstrap_delay_s").value
        )
        self._bootstrap_cov_xy: float = float(
            self.get_parameter("bootstrap_pose_cov_xy_m2").value
        )
        self._bootstrap_cov_z: float = float(
            self.get_parameter("bootstrap_pose_cov_z_m2").value
        )
        self._bootstrap_cov_rpy: float = float(
            self.get_parameter("bootstrap_pose_cov_rpy_rad2").value
        )
        self._bootstrap_timer = None
        self._bootstrap_pub = None
        # Local-EKF position at the instant of datum-lock. Captured in
        # _spawn_navsat_and_global so that the bootstrap publish can compute
        # (current_local − anchor_local) instead of bootstrapping at a fixed
        # (0, 0). This lets us bootstrap the EKF at the boat's actual current
        # position in map frame, even if the boat has moved during the 12 s
        # between datum-lock and bootstrap publish.
        self._local_anchor_x: float = 0.0
        self._local_anchor_y: float = 0.0
        self._local_anchor_z: float = 0.0
        self._local_anchor_yaw: float = 0.0
        self._local_anchor_valid: bool = False

        self._speed_gate = SpeedGate(
            float(self.get_parameter("local_max_speed_mps").value),
            float(self.get_parameter("local_speed_trip_after_s").value),
            float(self.get_parameter("local_speed_recover_after_s").value),
        )
        self._trips_at_lock = 0
        # Last fix forwarded after the lock: (stamp_s, lat, lon, horizontal variance m^2)
        self._last_valid_fix = None

        self._latest_fix: NavSatFix | None = None
        self._latest_h_acc_m: float | None = None
        self._launched = False
        self._datum_lat: float | None = None
        self._datum_lon: float | None = None
        # Onset-tracking: log the first time global EKF magnitude crosses each
        # threshold so we can pin down when divergence starts (and what local
        # EKF reported at that moment).
        self._diag_levels_hit: dict[float, bool] = {}
        # Onset-tracking: stamp at first crossing for the [DIAG-summary] report.
        self._diag_levels_t: dict[float, float] = {}

        # Counters for the [DIAG-summary] log line.
        self._n_gps_received = 0
        self._n_gps_validated = 0
        self._n_gps_rejected_status = 0
        self._n_gps_rejected_null = 0
        self._n_gps_rejected_haversine = 0
        self._t_node_start: float = self.get_clock().now().nanoseconds * 1e-9
        self._t_lock_s: float | None = None

        self._gate_pub = self.create_publisher(
            String, "~/gnss_gate",
            QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=QoSReliabilityPolicy.RELIABLE),
        )

        # Validated GPS fixes forwarded to navsat_transform (replaces raw topic).
        self._validated_pub = self.create_publisher(
            NavSatFix, "/gps/validated", qos_profile_sensor_data
        )

        # One-shot latched publication of the locked datum. Published exactly
        # once inside _spawn_navsat_and_global (same instant the watchdog
        # spawns navsat_transform and map->odom goes live). Downstream
        # consumers (mission_manager) subscribe with TRANSIENT_LOCAL
        # and receive the latched message even if they connect minutes later
        # — so the mission CSV's ENU origin is byte-for-byte the same fix
        # that anchored the EKF datum.
        latched_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self._datum_pub = self.create_publisher(
            NavSatFix, "/gnss_datum", latched_qos
        )
        # Same instant, same fix, shifted to the odom-frame origin. Consumed by
        # ros2_receiver for the Pixhawk GPS_GLOBAL_ORIGIN.
        self._odom_origin_pub = self.create_publisher(
            NavSatFix, "/odom_origin", latched_qos
        )

        # Diagnostic monitors — warn the moment a position exceeds 10 km (way beyond
        # any lake test) to identify whether GPS or global EKF causes the crash.
        self._diag_warn_m = 10_000.0
        self._diag_odom_gps_sub = self.create_subscription(
            Odometry, "/odometry/gps", self._on_diag_odom_gps, 10
        )
        self._diag_global_sub = self.create_subscription(
            Odometry, "/odometry/filtered/global", self._on_diag_global_odom, 10
        )

        # Cache latest local EKF odom so we can log its position at datum-set time.
        # sensor_data QoS: odometry_validator publishes /odometry/filtered/local_validated
        # BEST_EFFORT; a RELIABLE subscription is incompatible and never receives anything
        # ("No local odom at datum lock" -> set_pose bootstrap skipped, odom origin = datum).
        self._latest_local_odom: Odometry | None = None
        self._diag_local_sub = self.create_subscription(
            Odometry, self._odom_topic, self._on_local_odom, qos_profile_sensor_data
        )

        self._fix_sub = self.create_subscription(
            NavSatFix, fix_topic, self._on_fix, qos_profile_sensor_data
        )

        if h_acc_topic and _HPPOSLLH_AVAILABLE:
            self._h_acc_sub = self.create_subscription(
                _UBXNavHPPosLLH,
                h_acc_topic,
                self._on_hp_pos,
                qos_profile_sensor_data,
            )
        else:
            self._h_acc_sub = None
            if h_acc_topic and not _HPPOSLLH_AVAILABLE:
                self.get_logger().warn(
                    "ublox_ubx_msgs not available — h_acc quality gate disabled, "
                    "falling back to coordinate + status check only."
                )

        pvt_topic: str = self.get_parameter("pvt_topic").value
        if pvt_topic and _PVT_AVAILABLE:
            self._pvt_sub = self.create_subscription(
                _UBXNavPVT, pvt_topic, self._on_pvt, qos_profile_sensor_data
            )
        else:
            self._pvt_sub = None
        if self._gate_enabled and self._h_acc_sub is None:
            self.get_logger().warn(
                "post_lock_gate requested but no UBX HPPOSLLH h_acc source — "
                "post-lock accuracy gate DISABLED (only status/null/distance checks)."
            )

        self.get_logger().info(
            f"Waiting for RTK fix on '{fix_topic}' "
            f"(h_acc ≤ {self._h_acc_max_m * 100:.0f} cm via '{h_acc_topic}') "
            f"before launching navsat_transform + global EKF"
        )

        # Periodic [DIAG-summary] every 60 s so a long replay log has periodic
        # checkpoints, not just an end-of-run summary.
        self._summary_timer = self.create_timer(60.0, self._log_diag_summary)

    # ------------------------------------------------------------------

    def _on_fix(self, msg: NavSatFix) -> None:
        self._n_gps_received += 1
        if self._launched:
            self._validate_and_republish(msg)
            return
        if msg.status.status < 0:
            self._n_gps_rejected_status += 1
            return
        self._latest_fix = msg
        self._check_and_launch()

    @staticmethod
    def _stamp_s(header) -> float:
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def _on_pvt(self, msg) -> None:
        self._pvt_ring.append(
            (self._stamp_s(msg.header), bool(msg.gnss_fix_ok),
             int(getattr(msg.carr_soln, "status", msg.carr_soln)))
        )

    def _match(self, ring, stamp_s: float):
        best, best_dt = None, self._ubx_match_max_s
        for item in reversed(ring):
            dt = abs(item[0] - stamp_s)
            if dt <= best_dt:
                best, best_dt = item, dt
        return best

    def _publish_gate(self) -> None:
        self._gate_pub.publish(String(data=json.dumps(dict(
            gate_open=self._gate_open,
            last_reason=self._gate_last_reason,
            h_acc_max_m=self._gate_h_acc_max_m,
            validated=self._n_gps_validated,
            rejected_gate=self._n_gps_rejected_gate,
        ))))

    def _gate_reject(self, reason: str) -> None:
        self._n_gps_rejected_gate += 1
        self._gate_good_streak = 0
        self._gate_last_reason = reason
        if self._gate_open:
            self._gate_open = False
            self.get_logger().warn(
                f"[GNSS gate] CLOSED — {reason}; global EKF runs without GNSS"
            )
            self._publish_gate()

    def _post_lock_gate(self, msg: NavSatFix) -> bool:
        """Same-epoch accuracy gate. Returns True if the fix may be forwarded."""
        stamp = self._stamp_s(msg.header)
        hp = self._match(self._hp_ring, stamp)
        if hp is None:  # caller only calls this once the HPPOSLLH is there
            self._gate_reject("no same-epoch HPPOSLLH h_acc")
            return False
        h_acc = hp[1]
        pvt = self._match(self._pvt_ring, stamp)
        if pvt is not None and not pvt[1]:
            self._gate_reject(f"gnss_fix_ok=false (h_acc {h_acc:.2f} m)")
            return False
        if h_acc <= 0.0 or h_acc > self._gate_h_acc_max_m:
            self._gate_reject(f"h_acc {h_acc:.2f} m > {self._gate_h_acc_max_m:.2f} m")
            return False
        if self._jump_check and not self._jump_ok(msg, stamp, h_acc):
            return False
        self._gate_good_streak += 1
        if not self._gate_open:
            if self._gate_good_streak < self._gate_reentry_n:
                self._n_gps_rejected_gate += 1
                return False
            self._gate_open = True
            self._gate_last_reason = ""
            self.get_logger().info(
                f"[GNSS gate] OPEN — {self._gate_good_streak} consecutive fixes with "
                f"h_acc <= {self._gate_h_acc_max_m:.2f} m"
            )
            self._publish_gate()
        if self._gate_replace_cov:
            # Replace the lagged (previous-epoch) covariance with this epoch's h_acc.
            cov = list(msg.position_covariance)
            var_h = h_acc * h_acc
            cov[0] = var_h
            cov[4] = var_h
            cov[1] = cov[3] = 0.0
            msg.position_covariance = cov
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return True

    def _jump_ok(self, msg: NavSatFix, stamp: float, h_acc: float) -> bool:
        """Plausibility against the previous fix moved with the local-EKF displacement (catches single gross fixes
        that claim a good h_acc). The current fix becomes the new reference either way, so a real jump re-opens
        the gate after post_lock_reentry_good_fixes consistent fixes."""
        if self._datum_lat is None:
            return True
        lat0 = math.radians(self._datum_lat)
        e = math.radians(msg.longitude - self._datum_lon) * 6371000.0 * math.cos(lat0)
        n = math.radians(msg.latitude - self._datum_lat) * 6371000.0
        # A tripped speed gate = worthless dead reckoning: compare with the previous fix only.
        odom = None if self._speed_gate.tripped else self._latest_local_odom
        ox = odom.pose.pose.position.x if odom is not None else None
        oy = odom.pose.pose.position.y if odom is not None else None
        prev = self._jump_prev
        self._jump_prev = (stamp, e, n, ox, oy, h_acc)
        if prev is None or stamp - prev[0] > self._jump_max_gap_s or stamp <= prev[0]:
            return True
        dx = (ox - prev[3]) if (ox is not None and prev[3] is not None) else 0.0
        dy = (oy - prev[4]) if (oy is not None and prev[4] is not None) else 0.0
        miss = math.hypot(e - (prev[1] + dx), n - (prev[2] + dy))
        lim = max(self._jump_floor_m, self._jump_sigma * math.hypot(h_acc, prev[5]))
        if miss > lim:
            self._n_gps_rejected_jump += 1
            self._gate_reject(f"jump {miss:.1f} m > {lim:.1f} m vs dead reckoning (h_acc {h_acc:.2f} m)")
            return False
        return True

    def _on_hp_pos(self, msg: _UBXNavHPPosLLH) -> None:
        self._latest_h_acc_m = msg.h_acc * _HPPOSLLH_H_ACC_TO_M
        self._hp_ring.append((self._stamp_s(msg.header), self._latest_h_acc_m))
        if self._launched and self._pending:
            self._expire_pending(self._stamp_s(msg.header))
            self._process_pending()
        if not self._launched:
            self._check_and_launch()

    def _check_and_launch(self) -> None:
        if self._launched or self._latest_fix is None:
            return

        # Reject coordinates within ~11 km of null island.
        fix = self._latest_fix
        if abs(fix.latitude) < 0.1 and abs(fix.longitude) < 0.1:
            return

        # The datum is anchored to the local-EKF position, so the local EKF must be plausible.
        # (No local odometry at all: handled in _spawn_navsat_and_global, as before.)
        if self._latest_local_odom is not None and not self._speed_gate.healthy:
            self.get_logger().warn(
                f"Datum lock waits: {self._speed_gate.reason}",
                throttle_duration_sec=5.0,
            )
            return

        # h_acc gate, widened to h_acc_fallback_max_m after the timeout.
        if self._h_acc_sub is not None:
            now_s = self.get_clock().now().nanoseconds * 1e-9
            if self._t_first_valid_fix_s is None:
                self._t_first_valid_fix_s = now_s
            waited_s = now_s - self._t_first_valid_fix_s
            if not self._fallback_active and waited_s >= self._h_acc_fallback_after_s:
                self._fallback_active = True
                self.get_logger().warn(
                    f"No fix with h_acc <= {self._h_acc_max_m:.2f} m after {waited_s:.0f} s "
                    f"(latest h_acc={self._fmt_h_acc()}). Widening the datum gate to "
                    f"{self._h_acc_fallback_max_m:.2f} m: the mission and Pixhawk origin "
                    f"will be off by up to that much."
                )
            h_acc_max = (
                self._h_acc_fallback_max_m if self._fallback_active else self._h_acc_max_m
            )
            if self._latest_h_acc_m is None:
                return
            if self._latest_h_acc_m <= 0.0 or self._latest_h_acc_m > h_acc_max:
                return
            if self._fallback_active:
                self.get_logger().warn(
                    f"Locking datum on fallback gate: h_acc={self._fmt_h_acc()} "
                    f"(> {self._h_acc_max_m:.2f} m RTK threshold, "
                    f"<= {self._h_acc_fallback_max_m:.2f} m fallback)"
                )

        self._launched = True
        self._spawn_navsat_and_global(fix)

    def _fmt_h_acc(self) -> str:
        if self._latest_h_acc_m is None:
            return "none"
        return f"{self._latest_h_acc_m:.2f} m"

    def _odom_origin_fix(self, datum: NavSatFix) -> NavSatFix:
        """lat/lon/alt of odom (0, 0, 0): the datum minus the local anchor.

        Same UTM projection as global_ekf_to_navsatfix, ENU-aligned odom frame.
        """
        epsg = _utm_epsg(datum.latitude, datum.longitude)
        to_utm = Transformer.from_crs("EPSG:4326", epsg, always_xy=True)
        from_utm = Transformer.from_crs(epsg, "EPSG:4326", always_xy=True)
        datum_e, datum_n = to_utm.transform(datum.longitude, datum.latitude)
        lon, lat = from_utm.transform(
            datum_e - self._local_anchor_x, datum_n - self._local_anchor_y
        )
        origin = NavSatFix()
        origin.header = datum.header
        origin.status = datum.status
        origin.latitude = lat
        origin.longitude = lon
        origin.altitude = datum.altitude - self._local_anchor_z
        origin.position_covariance = datum.position_covariance
        origin.position_covariance_type = datum.position_covariance_type
        return origin

    def _validate_and_republish(self, msg: NavSatFix) -> None:
        # Log every incoming fix so we can see exactly what arrives near the crash.
        self.get_logger().info(
            f"[GPS raw] status={msg.status.status} "
            f"lat={msg.latitude:.6f}° lon={msg.longitude:.6f}°",
            throttle_duration_sec=5.0,
        )
        if msg.status.status < 0:
            self._n_gps_rejected_status += 1
            self.get_logger().warn(
                f"[GPS reject] status={msg.status.status} "
                f"lat={msg.latitude:.6f}° lon={msg.longitude:.6f}° — bad fix status"
            )
            return
        if abs(msg.latitude) < 0.1 and abs(msg.longitude) < 0.1:
            self._n_gps_rejected_null += 1
            self.get_logger().warn(
                f"[GPS reject] lat={msg.latitude:.6f}° lon={msg.longitude:.6f}° — null island"
            )
            return
        if self._datum_lat is not None:
            dist = _haversine_m(
                self._datum_lat, self._datum_lon, msg.latitude, msg.longitude
            )
            if dist > self._max_fix_distance_m:
                self._n_gps_rejected_haversine += 1
                self.get_logger().warn(
                    f"[GPS reject] lat={msg.latitude:.6f}° lon={msg.longitude:.6f}° "
                    f"dist={dist / 1000.0:.1f} km from datum "
                    f"(max {self._max_fix_distance_m / 1000.0:.0f} km) — "
                    "likely corrupt/mislabeled NavSatFix; not forwarded to navsat_transform",
                )
                return
            if self._gate_enabled and self._h_acc_sub is not None:
                stamp = self._stamp_s(msg.header)
                if self._match(self._hp_ring, stamp) is None:
                    # HPPOSLLH of this epoch not processed yet -> wait for it.
                    self._pending.append((stamp, msg, dist))
                    self._expire_pending(stamp)
                    return
                if not self._post_lock_gate(msg):
                    return
            self._publish_valid(msg, dist)
            return
        self._n_gps_validated += 1
        self._validated_pub.publish(msg)

    def _publish_valid(self, msg: NavSatFix, dist: float) -> None:
        self.get_logger().info(
            f"[GPS valid] lat={msg.latitude:.6f}° lon={msg.longitude:.6f}° "
            f"dist={dist:.0f} m from datum — forwarding to navsat_transform",
            throttle_duration_sec=10.0,
        )
        self._n_gps_validated += 1
        self._last_valid_fix = (
            self._stamp_s(msg.header), msg.latitude, msg.longitude,
            float(msg.position_covariance[0]),
        )
        self._validated_pub.publish(msg)

    def _process_pending(self) -> None:
        """Run the gate for pending fixes whose HPPOSLLH has now arrived."""
        still = deque(maxlen=self._pending.maxlen)
        for stamp, msg, dist in self._pending:
            if self._match(self._hp_ring, stamp) is not None:
                if self._post_lock_gate(msg):
                    self._publish_valid(msg, dist)
            else:
                still.append((stamp, msg, dist))
        self._pending = still

    def _expire_pending(self, now_stamp: float) -> None:
        """Pending fixes whose HPPOSLLH never came within the timeout count as rejected."""
        while self._pending and now_stamp - self._pending[0][0] > self._ubx_pending_timeout_s:
            self._pending.popleft()
            self._gate_reject("no same-epoch HPPOSLLH h_acc within timeout")

    def _on_local_odom(self, msg: Odometry) -> None:
        self._latest_local_odom = msg
        v = msg.twist.twist.linear
        was_tripped = self._speed_gate.tripped
        self._speed_gate.update((v.x, v.y, v.z), self._stamp_s(msg.header))
        if self._speed_gate.tripped and not was_tripped:
            self.get_logger().error(
                f"{self._speed_gate.reason}: not used for the datum or for dead reckoning"
            )
        elif was_tripped and not self._speed_gate.tripped:
            self.get_logger().warn("local EKF speed plausible again")

    def _on_diag_odom_gps(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.get_logger().info(
            f"[GPS odom] x={x:.2f} m  y={y:.2f} m — navsat_transform → /odometry/gps",
            throttle_duration_sec=5.0,
        )
        if abs(x) > self._diag_warn_m or abs(y) > self._diag_warn_m:
            self.get_logger().warn(
                f"[DIAG] /odometry/gps out of range: "
                f"x={x / 1000.0:.2f} km, y={y / 1000.0:.2f} km — "
                "navsat_transform computed a far GPS odometry; crash imminent. "
                "A bad GPS fix likely slipped through the gateway.",
            )

    def _on_diag_global_odom(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        r = (x * x + y * y) ** 0.5
        for level in (100.0, 1_000.0, 10_000.0):
            if r >= level and not self._diag_levels_hit.get(level, False):
                self._diag_levels_hit[level] = True
                t_now = self.get_clock().now().nanoseconds * 1e-9
                self._diag_levels_t[level] = t_now - self._t_node_start
                lx, ly = (None, None)
                if self._latest_local_odom is not None:
                    lx = self._latest_local_odom.pose.pose.position.x
                    ly = self._latest_local_odom.pose.pose.position.y
                self.get_logger().warn(
                    f"[DIAG-onset] /odometry/filtered/global crossed {level:.0f} m: "
                    f"global=({x:.1f}, {y:.1f}), local=({lx}, {ly}) — "
                    "first crossing of this level"
                )
        if abs(x) > self._diag_warn_m or abs(y) > self._diag_warn_m:
            self.get_logger().warn(
                f"[DIAG] /odometry/filtered/global out of range: "
                f"x={x / 1000.0:.2f} km, y={y / 1000.0:.2f} km — "
                "global EKF diverged; publish_filtered_gps crash imminent. "
                "Check Q values for unsensored states.",
            )

    # ------------------------------------------------------------------

    def _log_diag_summary(self) -> None:
        t_now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = t_now - self._t_node_start
        datum = (
            f"({self._datum_lat:.7f}, {self._datum_lon:.7f})"
            if self._datum_lat is not None
            else "unset"
        )
        time_to_lock = (
            f"{self._t_lock_s:.1f}s" if self._t_lock_s is not None else "not yet"
        )
        thresholds = (
            ", ".join(
                f"{int(level)}m@{self._diag_levels_t[level]:.1f}s"
                for level in sorted(self._diag_levels_hit)
                if self._diag_levels_hit.get(level)
            )
            or "none"
        )
        self.get_logger().info(
            f"[DIAG-summary] elapsed={elapsed:.1f}s "
            f"datum={datum} time_to_lock={time_to_lock} "
            f"gps received={self._n_gps_received} "
            f"validated={self._n_gps_validated} "
            f"rejected(status/null/haversine/accuracy_gate)="
            f"{self._n_gps_rejected_status}/"
            f"{self._n_gps_rejected_null}/"
            f"{self._n_gps_rejected_haversine}/"
            f"{self._n_gps_rejected_gate} "
            f"gate_open={self._gate_open} "
            f"diag_thresholds_hit=[{thresholds}]"
        )

    def _spawn_navsat_and_global(self, fix: NavSatFix) -> None:
        self._datum_lat = fix.latitude
        self._datum_lon = fix.longitude
        t_now = self.get_clock().now().nanoseconds * 1e-9
        self._t_lock_s = t_now - self._t_node_start
        self._trips_at_lock = self._speed_gate.n_trips

        h_acc_str = (
            f", h_acc={self._latest_h_acc_m * 100:.1f} cm"
            if self._latest_h_acc_m is not None
            else ""
        )
        local_pos = ""
        if self._latest_local_odom is not None:
            lx = self._latest_local_odom.pose.pose.position.x
            ly = self._latest_local_odom.pose.pose.position.y
            lz = self._latest_local_odom.pose.pose.position.z
            # Local EKF yaw at lock time. Needed by global_ekf_to_navsatfix
            # to rotate state.(x, y) from map frame back to UTM ENU before
            # back-projecting to lat/lon — otherwise /gps/filtered/global
            # ends up heading-rotated relative to /fix by exactly this angle.
            q = self._latest_local_odom.pose.pose.orientation
            lyaw = math.atan2(
                2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y)),
                1.0 - 2.0 * (float(q.y) * float(q.y) + float(q.z) * float(q.z)),
            )
            local_pos = (
                f" | local EKF odom at datum-set: x={lx:.2f} m  y={ly:.2f} m  "
                f"yaw={math.degrees(lyaw):+.3f}°"
            )
            # Snapshot for bootstrap delta computation. Storing primitives,
            # not the message reference, so the values are immune to
            # subsequent _on_local_odom updates of self._latest_local_odom.
            self._local_anchor_x = float(lx)
            self._local_anchor_y = float(ly)
            # z is NOT anchored: local z is the pressure depth, already referenced to the
            # water surface. Subtracting the depth at lock would make the global EKF's z
            # (via pressure_pose_frame_fix) depth-relative-to-lock: 10-16 cm off in the
            # 2026-10-20 replay. Keep map z == pressure depth (as before this anchor was live).
            self._local_anchor_z = 0.0
            self._local_anchor_yaw = float(lyaw)
            self._local_anchor_valid = True
        self.get_logger().info(
            f"Valid fix: lat={fix.latitude:.7f}° lon={fix.longitude:.7f}° "
            f"alt={fix.altitude:.1f} m{h_acc_str} — spawning navsat_transform + global EKF"
            f"{local_pos}"
        )

        # Publish the locked datum on /gnss_datum (latched). Downstream nodes
        # (e.g. mission_manager) use this as their single source of
        # truth for the map-frame origin, ensuring they share the exact same
        # fix as the EKF.
        self._datum_pub.publish(fix)
        self.get_logger().info(
            f"Published datum on /gnss_datum (latched): "
            f"lat={fix.latitude:.7f}° lon={fix.longitude:.7f}° alt={fix.altitude:.1f} m"
        )

        if not self._local_anchor_valid:
            self.get_logger().warn(
                f"No local odom on '{self._odom_topic}' at datum lock: publishing the "
                "datum itself as /odom_origin. The Pixhawk origin is only right if the "
                "vehicle has not moved since the local EKF started."
            )
        origin = self._odom_origin_fix(fix)
        self._odom_origin_pub.publish(origin)
        self.get_logger().info(
            f"Published odom origin on /odom_origin (latched): "
            f"lat={origin.latitude:.7f}° lon={origin.longitude:.7f}° "
            f"alt={origin.altitude:.1f} m (datum minus local anchor "
            f"x={self._local_anchor_x:.2f} m y={self._local_anchor_y:.2f} m)"
        )

        # Write a minimal YAML with just the datum; loaded second in the launch
        # so it overrides any placeholder datum in the base navsat params file.
        datum_yaml = navsat_datum_yaml(fix.latitude, fix.longitude)
        datum_file = Path(tempfile.mkdtemp()) / "gnss_datum.yaml"
        datum_file.write_text(datum_yaml)

        # navsat_transform subscribes to /gps/validated so that bad/corrupt
        # NavSatFix messages (e.g. swapped lat/lon, projected coords, garbage
        # floats from a patched bag) never reach it and cause a UTM-range crash.
        cmd = [
            "ros2", "launch", "ekf_localization_pkg", "navsat_global_ekf.launch.py",
            f"datum_yaml:={datum_file}",
            f"datum_lat:={fix.latitude}",
            f"datum_lon:={fix.longitude}",
            f"datum_alt:={fix.altitude}",
            f"gps_fix_topic:=/gps/validated",
            f"imu_topic:={self._imu_topic}",
            f"odom_topic:={self._odom_topic}",
            f"use_global_ekf:={'true' if self._use_global_ekf else 'false'}",
            f"use_sim_time:={'true' if self._use_sim_time else 'false'}",
            # local_anchor: the local EKF's position at this instant. Map
            # frame's origin is the GPS datum, which corresponds to this
            # local-EKF position in odom frame. gps_odom_cov_floor
            # subtracts these from /odometry/gps to convert from odom
            # frame (where navsat publishes) to map frame (where the
            # global EKF lives). Falls back to (0,0,0) if the local odom
            # subscription hasn't delivered a message yet — that case
            # produces a misaligned but stable global track, easier to
            # debug than the alternative TF-feedback divergence.
            f"local_anchor_x:={self._local_anchor_x}",
            f"local_anchor_y:={self._local_anchor_y}",
            f"local_anchor_z:={self._local_anchor_z}",
            f"local_anchor_yaw:={self._local_anchor_yaw}",
        ]
        if self._navsat_params:
            cmd.append(f"navsat_params_file:={self._navsat_params}")
        if self._global_ekf_params:
            cmd.append(f"global_ekf_params_file:={self._global_ekf_params}")
        cmd.append(f"sbl_mode:={self._sbl_mode}")
        if self._sbl_params:
            cmd.append(f"sbl_params_file:={self._sbl_params}")

        subprocess.Popen(cmd)
        self.get_logger().info(
            "navsat_transform_node + ekf_global_node launched with precise datum."
        )

        if self._bootstrap_set_pose and self._use_global_ekf:
            # Schedule the one-shot bootstrap. The TimerAction inside
            # navsat_global_ekf.launch.py waits 10 s before starting the EKF,
            # so we need at least that plus a couple of seconds for the
            # /set_pose subscriber to register.
            #
            # QoS: use RELIABLE (the rclpy default for `create_publisher(...,
            # depth=10)`). robot_localization's `~/set_pose` subscriber is
            # also RELIABLE; a BEST_EFFORT publisher would be QoS-incompatible
            # and the message would be silently dropped.
            if self._bootstrap_pub is None:
                self._bootstrap_pub = self.create_publisher(
                    PoseWithCovarianceStamped,
                    self._bootstrap_set_pose_topic,
                    10,
                )
            self._bootstrap_timer = self.create_timer(
                self._bootstrap_delay_s,
                self._publish_bootstrap_set_pose,
            )
            self.get_logger().info(
                f"[bootstrap] set_pose scheduled for {self._bootstrap_delay_s:.1f}s "
                f"on {self._bootstrap_set_pose_topic}"
            )

    def _bootstrap_xy_from_fix(self):
        """(east, north, variance) of the last accepted fix relative to the datum, or None if older than 2 s."""
        fix = self._last_valid_fix
        if fix is None or self.get_clock().now().nanoseconds * 1e-9 - fix[0] > 2.0:
            return None
        to_utm = Transformer.from_crs(
            "EPSG:4326", _utm_epsg(self._datum_lat, self._datum_lon), always_xy=True
        )
        e0, n0 = to_utm.transform(self._datum_lon, self._datum_lat)
        e, n = to_utm.transform(fix[2], fix[1])
        return e - e0, n - n0, fix[3]

    def _publish_bootstrap_set_pose(self) -> None:
        # Cancel the firing timer before we either publish or reschedule.
        if self._bootstrap_timer is not None:
            self._bootstrap_timer.cancel()
            self._bootstrap_timer = None

        if self._latest_local_odom is None:
            self.get_logger().warn(
                "[bootstrap] no /odometry/filtered/local seen yet — skipping set_pose. "
                "Global EKF will cold-start from (0,0,0,...)."
            )
            return
        if self._bootstrap_pub is None:
            return  # publisher not created (paranoia)

        # Wait for the EKF's set_pose subscriber to be discovered before
        # publishing. robot_localization's set_pose subscriber is RELIABLE
        # + VOLATILE; if we publish before it's registered, the message is
        # silently dropped (no late-joiner buffering). The launch's
        # TimerAction(period=10.0) doesn't tell us when the EKF process is
        # actually ready to receive — observed lag was ~25–40 s on the
        # Jetson, far longer than our default 12 s bootstrap delay. So
        # check subscriber count and retry.
        n_subs = self._bootstrap_pub.get_subscription_count()
        # Speed gate tripped since the lock: the local displacement is worthless, use GNSS.
        local_bad = (
            self._speed_gate.tripped or self._speed_gate.n_trips != self._trips_at_lock
        )
        gnss_xy = self._bootstrap_xy_from_fix() if local_bad else None
        if n_subs == 0 or (local_bad and gnss_xy is None):
            missing = (
                f"no subscriber on {self._bootstrap_set_pose_topic}" if n_subs == 0
                else "no fresh GNSS fix (the local EKF position is not usable)"
            )
            self._bootstrap_retries = getattr(self, "_bootstrap_retries", 0) + 1
            max_retries = 60  # × 2 s polling = 120 s total wait, plenty
            if self._bootstrap_retries > max_retries:
                self.get_logger().error(
                    f"[bootstrap] gave up after {self._bootstrap_retries} retries — "
                    f"{missing}. "
                    "Global EKF cold-started; expect divergence on long bags."
                )
                return
            retry_delay = 2.0
            self.get_logger().info(
                f"[bootstrap] {missing} yet "
                f"(retry {self._bootstrap_retries}/{max_retries}); polling again in "
                f"{retry_delay:.1f} s"
            )
            self._bootstrap_timer = self.create_timer(
                retry_delay, self._publish_bootstrap_set_pose
            )
            return

        local = self._latest_local_odom
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        # Position in map frame:
        #   - x, y: the boat's CURRENT displacement from the datum, computed
        #     as (local_now - local_at_anchor). This matches what
        #     gnss_anchored_pose would publish for the same instant. A
        #     fixed (0, 0) bootstrap would be wrong by however far the boat
        #     has moved during the ~12 s between datum-lock and this
        #     publish — small for a near-stationary boat, but a real bug
        #     for a moving one.
        #   - z: absolute local z (pressure-fused depth from water surface).
        #     The global EKF doesn't fuse z from any source other than
        #     predict, so the bootstrap z stays the live reference.
        cov_xy = self._bootstrap_cov_xy
        cov_z = self._bootstrap_cov_z
        z = float(local.pose.pose.position.z)
        if gnss_xy is not None:
            dx, dy = gnss_xy[0], gnss_xy[1]
            cov_xy = max(cov_xy, gnss_xy[2])
            if not self._speed_gate.healthy:
                z, cov_z = 0.0, 1.0  # the pressure depth corrects it
            self.get_logger().warn(
                "[bootstrap] local EKF speed was implausible since the datum lock: "
                "starting the global EKF at the GNSS position"
            )
        elif self._local_anchor_valid:
            dx = float(local.pose.pose.position.x) - self._local_anchor_x
            dy = float(local.pose.pose.position.y) - self._local_anchor_y
        else:
            # Fallback to (0, 0) if for some reason the anchor wasn't captured
            # (shouldn't happen — _spawn_navsat_and_global captures it).
            dx = 0.0
            dy = 0.0
        msg.pose.pose.position.x = dx
        msg.pose.pose.position.y = dy
        msg.pose.pose.position.z = z
        # Orientation: take the local EKF's converged orientation. By
        # construction the map and odom frames share their yaw axis (the
        # static identity bootstrap inside navsat_global_ekf.launch.py keeps
        # them parallel) so the local-EKF orientation expressed in odom
        # frame is also valid in map frame.
        msg.pose.pose.orientation.x = float(local.pose.pose.orientation.x)
        msg.pose.pose.orientation.y = float(local.pose.pose.orientation.y)
        msg.pose.pose.orientation.z = float(local.pose.pose.orientation.z)
        msg.pose.pose.orientation.w = float(local.pose.pose.orientation.w)
        # Covariance: 6x6 row-major diagonal. Tight on every component to tell
        # the EKF "trust this pose, reset to it." Off-diagonals zero.
        cov = [0.0] * 36
        cov[0]  = cov_xy                   # x
        cov[7]  = cov_xy                   # y
        cov[14] = cov_z                    # z
        cov[21] = self._bootstrap_cov_rpy  # roll
        cov[28] = self._bootstrap_cov_rpy  # pitch
        cov[35] = self._bootstrap_cov_rpy  # yaw
        msg.pose.covariance = cov

        # Compute yaw for the log line.
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        yaw_rad = math.atan2(2.0 * (qw * qz + qx * qy),
                             1.0 - 2.0 * (qy * qy + qz * qz))
        yaw_deg = math.degrees(yaw_rad)

        retries = getattr(self, "_bootstrap_retries", 0)
        self._bootstrap_pub.publish(msg)
        self.get_logger().info(
            f"[bootstrap] Published set_pose to ekf_global_node "
            f"(after {retries} retries, {n_subs} subscriber(s) confirmed): "
            f"pos=({msg.pose.pose.position.x:+.2f}, "
            f"{msg.pose.pose.position.y:+.2f}, "
            f"{msg.pose.pose.position.z:+.2f}) "
            f"(delta from anchor: dx={msg.pose.pose.position.x:+.2f} m  "
            f"dy={msg.pose.pose.position.y:+.2f} m) "
            f"yaw={yaw_deg:+.2f} deg "
            f"cov_xy={cov_xy:.4f} cov_rpy={self._bootstrap_cov_rpy:.4f}"
        )

    def destroy_node(self) -> bool:
        try:
            self._log_diag_summary()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GnssDatumWatchdog()

    def _on_sigterm(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _on_sigterm)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
