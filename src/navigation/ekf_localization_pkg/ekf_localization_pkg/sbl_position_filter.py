"""
sbl_position_filter — SBL pre-filter in front of the global EKF.

Turns Water Linked UGPS G2 fixes into a clean map-frame position measurement for robot_localization
(``/odometry/sbl_map``, x / y only, fused as ``odom2`` in ``ekf_global.yaml``).

OFF by default (Gleb 2026-11-25: tests run without SBL fusion). Launch argument ``sbl_mode`` (start_system ->
navigation -> ekf_localization -> gnss_datum_watchdog -> navsat_global_ekf):
  off    - this node is not started; the global EKF is exactly as before (default)
  shadow - the node runs (diagnostics, surface calibration fit) but publishes its measurement on
           ``shadow_topic`` (/sbl_filter/measurement), which the EKF does NOT read
  fuse   - the measurement goes to ``output_topic`` (/odometry/sbl_map) and is fused (field missions)

Pipeline per fix (maths in ``sbl_fusion_math``):

1. Source (``fix_source``):
   ``ranges`` (default) - OUR OWN robust, depth-constrained solve from the four raw ranges of ``sbl_raw``
       (``solve_from_ranges``: ranges scaled by c/1475 before solving, pressure depth, thesis mixture weights,
       mirror / ambiguity rejection, covariance from the geometry). Needs the latched receiver config.
   ``sbl_raw`` - the box per-ping solve (topside frame), fix scaled afterwards (leaves a small bearing bias).
   ``navsatfix`` - the vendor-filtered fix, for old bags only.
   The topside frame origin is the topside reference point (antenna); the receiver array can sit metres away
   (lake 10-22: about 6 m), so the polar error model is centred on the ARRAY CENTRE, not on the antenna.
2. Hygiene: invalid / frozen / < 4 receivers / std sentinel / near field.
3. Corrections: sound speed (box assumes 1475 m/s), own depth, topside rotation + range scale (surface
   calibration), lever arm locator -> base_link, delay (shift to "now" with the local-EKF displacement).
4. Consistency window: accept only fixes that agree with the other recent SBL fixes, propagated with the LOCAL EKF
   (which never sees the SBL). No decision uses the global EKF -> no feedback loop. Huber inflation for moderate
   residuals, relock when the recent fixes agree with each other but not with the lock (no permanent lock-out).
5. Source logic: GNSS has strict priority. The SBL is published only when no GOOD GNSS has been seen for
   ``gnss_absent_s``. Good GNSS = a fix on /gps/validated (watchdog gate) OR a raw /fix that passes
   GnssQualityGate (same-epoch h_acc <= ``gnss_mute_h_acc_m``, gnss_fix_ok, streak, jump check against dead
   reckoning) — so float-quality GNSS at the surface / under clear ice also mutes the SBL. Depth is only an optional
   guard (``sbl_min_depth_m``, default off). While GNSS is active the node fits SBL vs GNSS (rotation + scale + shift
   about the topside) and reports it — the surface calibration.
6. Measurement model: ``fix`` (rotated polar covariance at the fix), ``polar`` (range/bearing pseudo-measurement
   linearised at the global prior — the prior is used ONLY as linearisation point), or ``auto`` (polar beyond
   ``polar_min_range_m``).

Status (JSON) on ``/sbl_filter/status`` for every fix: mode, decision, reasons, residuals, calibration fit.
"""
from __future__ import annotations

import json
import math
from collections import deque
from typing import Deque, Optional, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, Temperature
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Float64, String

from pyproj import Transformer

from ekf_localization_pkg.sbl_fusion_math import (
    BOX_SOUND_SPEED_M_S, DEAD_RECKONING, SUBMERGED_SBL, SURFACE_GNSS, Candidate, ConsistencyConfig,
    ConsistencyWindow, FixedPolarModel, GnssQualityConfig, GnssQualityGate, HygieneConfig, ModeConfig,
    RangeSolveConfig, polar_sigmas_from_cov, solve_from_ranges, topside_cov_to_map, OdomBuffer, PolarErrorModel, SourceSelector, apply_similarity,
    correct_horizontal_range, fit_similarity, fix_measurement, hygiene_reason, lever_arm_map_xy, lever_from_mount_msg,
    polar_about,
    polar_pseudo_measurement, sound_speed_freshwater, topside_to_map, yaw_pitch_roll_from_quat,
)

try:  # only needed for fix_source "ranges" / "sbl_raw"
    from custom_msgs.msg import SblRaw, SblReceiverConfig
except ImportError:  # pragma: no cover
    SblRaw = SblReceiverConfig = None
try:  # same-epoch GNSS quality (as in gnss_datum_watchdog)
    from ublox_ubx_msgs.msg import UBXNavHPPosLLH, UBXNavPVT
except ImportError:  # pragma: no cover
    UBXNavHPPosLLH = UBXNavPVT = None


def _utm_epsg(lat: float, lon: float) -> str:
    zone = int((lon + 180.0) / 6.0) + 1
    return f"EPSG:32{'6' if lat >= 0.0 else '7'}{zone:02d}"


def _t(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class SblPositionFilter(Node):
    def __init__(self) -> None:
        super().__init__("sbl_position_filter")
        P = self.declare_parameter
        # topics
        P("fix_source", "ranges")                       # ranges (own solve) | sbl_raw (box solve) | navsatfix
        P("receiver_config_topic", "/waterlinked/ugps/sbl_receiver_config")
        # own range solve (research session 2026-11-25: eps 0.03, rho_span = max operating range; sigma_delta is
        # what matters -> cautious until the lake day)
        P("range_sigma_a", 0.3)
        P("range_sigma_b", 0.005)
        P("range_eps", 0.03)
        P("range_rho_span", 200.0)
        P("range_min_inliers", 4)                     # 3 only after tests (thesis F13; design note R7)
        P("sbl_raw_topic", "/waterlinked/ugps/sbl_raw")
        P("navsatfix_topic", "/waterlinked_ugps/navsatfix")
        P("local_odom_topic", "/odometry/filtered/local")
        P("global_odom_topic", "/odometry/filtered/global")
        P("gnss_topic", "/gps/validated")
        P("depth_topic", "/sensors/pressure/pose_enu")
        P("temperature_topic", "/sensors/keller26x/water_temperature_degc")
        P("sound_speed_topic", "/sensors/water/speed_of_sound_m_s")
        P("output_topic", "/odometry/sbl_map")          # read by the global EKF (odom2)
        P("shadow_topic", "/sbl_filter/measurement")    # NOT read by the EKF
        P("fuse", False)                                # False = shadow mode (sbl_mode:=shadow), True = fuse
        P("status_topic", "/sbl_filter/status")
        # frames / geometry
        P("datum_lat", 0.0)
        P("datum_lon", 0.0)
        P("topside_lat", 0.0)
        P("topside_lon", 0.0)
        P("topside_heading_deg", 0.0)
        P("receiver_depth_m", 0.35)                     # depth of the receiver array below the surface
        P("locator_lever_arm", [-0.661783, 0.00025, 0.198384])   # TOP mount; replaced by /sbl/mount (base_link -> sbl_link)
        P("mount_topic", "/sbl/mount")   # latched JSON from uwgpsg2 sbl_mount (top / bottom)
        P("gnss_lever_arm", [0.0, 0.0, 0.0])           # base_link -> GNSS antenna (for the surface calibration)
        # corrections
        P("sound_speed_correction", True)
        P("default_temperature_c", 4.0)
        P("temperature_offset_c", 0.0)
        P("use_own_depth", True)
        P("calib_rotation_deg", 0.0)                    # applied rotation about the topside (SBL -> truth)
        P("calib_scale", 1.0)                           # applied range scale (on top of the sound speed)
        P("calib_shift_en", [0.0, 0.0])                 # applied map shift (E, N) after rotation (topside position error)
        P("fix_delay_s", 0.0)
        # error model and measurement
        P("sigma_rho_a", 0.5)
        P("sigma_rho_b", 0.01)
        P("sigma_t_a", 1.0)
        P("sigma_theta_rad", 0.10)
        P("measurement_model", "auto")                  # fix | polar | auto
        P("polar_min_range_m", 15.0)
        P("fuse_min_interval_s", 1.0)                   # SBL errors are time-correlated; do not fuse faster
        P("output_cov_inflation", 1.0)
        # hygiene
        P("min_valid_receivers", 4)
        P("near_field_m", 2.5)
        P("std_sentinel", 5.0)
        P("max_std", 50.0)
        # consistency
        P("window_s", 30.0)
        P("max_candidates", 15)
        P("min_lock", 5)
        P("gate_sigma", 3.0)
        P("huber_k", 2.0)
        P("relock_n", 6)
        P("dr_drift_m_per_s", 0.03)
        # source logic
        P("gnss_fresh_s", 2.0)
        P("gnss_absent_s", 3.0)
        P("sbl_min_depth_m", 0.0)          # optional depth guard, 0 = off (calibration item for the March site)
        P("depth_hysteresis_m", 0.2)
        # GNSS quality for muting the SBL (raw /fix; Gleb 2026-11-25: no SBL while GNSS h_acc <= ~1-2 m)
        P("raw_fix_topic", "/fix")
        P("h_acc_topic", "/ubx_nav_hp_pos_llh")
        P("pvt_topic", "/ubx_nav_pvt")
        P("gnss_mute_h_acc_m", 1.5)
        P("gnss_mute_streak", 3)
        P("gnss_jump_floor_m", 2.0)
        # sound speed: a reported value equal to the DVL default means "not set" -> use the Keller temperature
        P("sound_speed_default_value", 1500.0)
        # surface calibration
        P("calib_min_pairs", 30)
        P("calib_gnss_max_sigma_m", 0.10)   # only RTK-grade GNSS as truth for the surface calibration
        P("calib_min_range_m", 3.0)
        P("calib_max_pairs", 600)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.fix_source = str(g("fix_source"))
        datum_lat, datum_lon = float(g("datum_lat")), float(g("datum_lon"))
        if abs(datum_lat) < 0.1 and abs(datum_lon) < 0.1:
            raise RuntimeError("datum_lat/datum_lon must be forwarded from gnss_datum_watchdog (null-island)")
        self._to_utm = Transformer.from_crs("EPSG:4326", _utm_epsg(datum_lat, datum_lon), always_xy=True)
        self._datum_en = np.array(self._to_utm.transform(datum_lon, datum_lat))
        tl_lat, tl_lon = float(g("topside_lat")), float(g("topside_lon"))
        if self.fix_source in ("sbl_raw", "ranges") and abs(tl_lat) < 0.1 and abs(tl_lon) < 0.1:
            raise RuntimeError(f"fix_source {self.fix_source} needs topside_lat / topside_lon / topside_heading_deg")
        self.topside = self._ll_to_map(tl_lat, tl_lon) if abs(tl_lat) > 0.1 else None
        self.topside_heading_deg = float(g("topside_heading_deg"))
        self.receiver_depth = float(g("receiver_depth_m"))
        self.lever = np.array(g("locator_lever_arm"), dtype=float)
        self.gnss_lever = np.array(g("gnss_lever_arm"), dtype=float)
        self.ss_corr = bool(g("sound_speed_correction"))
        self.default_temp = float(g("default_temperature_c"))
        self.temp_offset = float(g("temperature_offset_c"))
        self.use_own_depth = bool(g("use_own_depth"))
        self.calib_rot = math.radians(float(g("calib_rotation_deg")))
        self.calib_scale = float(g("calib_scale"))
        self.calib_shift = np.array(g("calib_shift_en"), dtype=float)
        self.delay = float(g("fix_delay_s"))
        self.model = PolarErrorModel(float(g("sigma_rho_a")), float(g("sigma_rho_b")), float(g("sigma_t_a")),
                                     float(g("sigma_theta_rad")))
        self.meas_model = str(g("measurement_model"))
        self.polar_min_range = float(g("polar_min_range_m"))
        self.min_interval = float(g("fuse_min_interval_s"))
        self.cov_infl = float(g("output_cov_inflation"))
        self.hyg = HygieneConfig(int(g("min_valid_receivers")), float(g("near_field_m")), float(g("std_sentinel")),
                                 float(g("max_std")))
        self.window = ConsistencyWindow(ConsistencyConfig(
            float(g("window_s")), int(g("max_candidates")), int(g("min_lock")), float(g("gate_sigma")),
            float(g("huber_k")), int(g("relock_n")), float(g("dr_drift_m_per_s"))))
        self.selector = SourceSelector(ModeConfig(float(g("gnss_fresh_s")), float(g("gnss_absent_s")),
                                                  float(g("sbl_min_depth_m")), float(g("depth_hysteresis_m"))))
        self.gnss_gate = GnssQualityGate(GnssQualityConfig(h_acc_max_m=float(g("gnss_mute_h_acc_m")),
                                                           good_streak=int(g("gnss_mute_streak")),
                                                           jump_floor_m=float(g("gnss_jump_floor_m"))))
        self.ss_default = float(g("sound_speed_default_value"))
        self.range_cfg = RangeSolveConfig(sigma_a=float(g("range_sigma_a")), sigma_b=float(g("range_sigma_b")),
                                          eps=float(g("range_eps")), rho_span=float(g("range_rho_span")),
                                          min_inliers=int(g("range_min_inliers")))
        self.rec: Optional[np.ndarray] = None          # receivers, topside frame (x fwd, y right, z down)
        self.polar_centre: Optional[np.ndarray] = None  # array centre in the map (centre of the polar model)
        self.raw_fix_pending: Deque[Tuple[float, np.ndarray, int]] = deque(maxlen=20)
        self.calib_min_pairs = int(g("calib_min_pairs"))
        self.calib_gnss_max_sigma = float(g("calib_gnss_max_sigma_m"))
        self.calib_min_range = float(g("calib_min_range_m"))
        self.calib_pairs: Deque[Tuple[np.ndarray, np.ndarray]] = deque(maxlen=int(g("calib_max_pairs")))

        # state
        self.odom = OdomBuffer(max_age_s=max(120.0, float(g("window_s")) * 2))
        self.att = (0.0, 0.0, 0.0)  # yaw, pitch, roll of base_link (local EKF)
        self.depth: Optional[float] = None
        self.temp_c: Optional[float] = None
        self.sound_speed: Optional[float] = None
        self.global_prior: Optional[Tuple[float, np.ndarray]] = None
        self.gnss_last: Optional[Tuple[float, np.ndarray]] = None
        self.last_sig = None
        self.last_pub_t = -1e9
        self.counts = {}

        # I/O
        self.create_subscription(Odometry, str(g("local_odom_topic")), self._on_local, 50)
        self.create_subscription(Odometry, str(g("global_odom_topic")), self._on_global, 10)
        self.create_subscription(NavSatFix, str(g("gnss_topic")), self._on_gnss, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, str(g("raw_fix_topic")), self._on_raw_fix, qos_profile_sensor_data)
        if UBXNavHPPosLLH is not None:
            self.create_subscription(UBXNavHPPosLLH, str(g("h_acc_topic")), self._on_hp, qos_profile_sensor_data)
            self.create_subscription(UBXNavPVT, str(g("pvt_topic")), self._on_pvt, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, str(g("depth_topic")), self._on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(Temperature, str(g("temperature_topic")), self._on_temp, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Float64, str(g("sound_speed_topic")), self._on_ss, latched)
        self.create_subscription(String, str(g("mount_topic")), self._on_mount, latched)
        if self.fix_source in ("sbl_raw", "ranges"):
            if SblRaw is None:
                raise RuntimeError("custom_msgs/SblRaw not available")
            self.create_subscription(SblRaw, str(g("sbl_raw_topic")), self._on_sbl_raw, 20)
            self.create_subscription(SblReceiverConfig, str(g("receiver_config_topic")), self._on_rec_cfg, latched)
        elif self.fix_source == "navsatfix":
            self.create_subscription(NavSatFix, str(g("navsatfix_topic")), self._on_navsatfix, 20)
        else:
            raise RuntimeError(f"unknown fix_source {self.fix_source}")
        self.fuse = bool(g("fuse"))
        out_topic = str(g("output_topic")) if self.fuse else str(g("shadow_topic"))
        self.pub = self.create_publisher(Odometry, out_topic, 10)
        self.pub_status = self.create_publisher(String, str(g("status_topic")), 10)
        self.get_logger().info(
            f"sbl_position_filter: {'FUSING into the global EKF' if self.fuse else 'SHADOW mode (not fused)'} "
            f"-> {out_topic}, source={self.fix_source}, model={self.meas_model}, "
            f"topside={None if self.topside is None else self.topside.round(2).tolist()} "
            f"heading={self.topside_heading_deg:.1f}°, delay={self.delay:.2f}s, "
            f"sound_speed_correction={self.ss_corr}")

    # ------------------------------------------------------------------ helpers
    def _ll_to_map(self, lat: float, lon: float) -> np.ndarray:
        return np.array(self._to_utm.transform(lon, lat)) - self._datum_en

    def _count(self, key: str) -> None:
        self.counts[key] = self.counts.get(key, 0) + 1

    def _scale(self) -> float:
        if not self.ss_corr:
            return 1.0
        c = self.sound_speed
        if c is None:
            t = (self.temp_c if self.temp_c is not None else self.default_temp) + self.temp_offset
            c = sound_speed_freshwater(t)
        return c / BOX_SOUND_SPEED_M_S

    def _status(self, d: dict) -> None:
        self.pub_status.publish(String(data=json.dumps(d, default=float)))

    # ------------------------------------------------------------------ inputs

    def _on_mount(self, msg) -> None:
        """SBL mount changed (top / bottom): new lever arm, incl. the locator depth below / above base_link."""
        try:
            mount, arm = lever_from_mount_msg(msg.data)
        except ValueError as exc:
            self.get_logger().error(f"ignoring /sbl/mount: {exc}")
            return
        if not np.allclose(arm, self.lever):
            self.get_logger().info(f"SBL mount '{mount}': lever arm {self.lever.tolist()} -> {arm.tolist()}")
        self.lever = arm
    def _on_local(self, m: Odometry) -> None:
        t = _t(m.header.stamp)
        self.odom.add(t, m.pose.pose.position.x, m.pose.pose.position.y)
        q = m.pose.pose.orientation
        self.att = yaw_pitch_roll_from_quat(q.x, q.y, q.z, q.w)

    def _on_global(self, m: Odometry) -> None:
        self.global_prior = (_t(m.header.stamp), np.array([m.pose.pose.position.x, m.pose.pose.position.y]))

    def _on_gnss(self, m: NavSatFix) -> None:
        if m.status.status < 0 or (abs(m.latitude) < 0.1 and abs(m.longitude) < 0.1):
            return
        t = _t(m.header.stamp)
        self.selector.gnss_seen(t)   # any fix on /gps/validated is good enough to mute the SBL
        # the watchdog replaces the covariance by the same-epoch h_acc^2; since its gate is 1.5 m, only RTK-grade
        # fixes are used as truth for the surface calibration
        sigma = math.sqrt(max(float(m.position_covariance[0]), 0.0))
        if not (0.0 < sigma <= self.calib_gnss_max_sigma):
            return
        p = self._ll_to_map(m.latitude, m.longitude)
        yaw, pitch, roll = self.att
        base = p - lever_arm_map_xy(self.gnss_lever, yaw, pitch, roll)
        self.gnss_last = (t, base)

    # raw GNSS -> GnssQualityGate (mutes the SBL also for float-quality GNSS that the watchdog does not fuse)
    def _on_raw_fix(self, m: NavSatFix) -> None:
        if abs(m.latitude) < 0.1 and abs(m.longitude) < 0.1:
            return
        self.raw_fix_pending.append((_t(m.header.stamp), self._ll_to_map(m.latitude, m.longitude),
                                     int(m.status.status)))
        self._eval_raw_fixes()

    def _on_hp(self, m) -> None:
        self.gnss_gate.add_hp(_t(m.header.stamp), float(m.h_acc) * 1e-4)   # 0.1 mm units
        self._eval_raw_fixes()

    def _on_pvt(self, m) -> None:
        self.gnss_gate.add_pvt(_t(m.header.stamp), bool(m.gnss_fix_ok))
        self._eval_raw_fixes()

    def _eval_raw_fixes(self) -> None:
        # a fix can arrive before its same-epoch UBX messages: evaluate when they are there (or after 0.3 s)
        newest = self.odom._t[-1] if len(self.odom) else None
        while self.raw_fix_pending:
            t, pos, status = self.raw_fix_pending[0]
            if not self.gnss_gate.ready(t) and (newest is None or newest - t < 0.3):
                break
            self.raw_fix_pending.popleft()
            if self.gnss_gate.evaluate(t, pos, status, self.odom.at(t)):
                self.selector.gnss_seen(t)

    def _on_depth(self, m: PoseWithCovarianceStamped) -> None:
        self.depth = -float(m.pose.pose.position.z)

    def _on_temp(self, m: Temperature) -> None:
        self.temp_c = float(m.temperature)

    def _on_ss(self, m: Float64) -> None:
        # Gleb 2026-11-25: the DVL default (1500 m/s) means "nobody set it" -> ignore it, use the Keller temperature
        if abs(m.data - self.ss_default) < 0.5:
            if self.sound_speed is not None or not getattr(self, "_ss_default_logged", False):
                self.get_logger().info(f"speed of sound {m.data:.1f} m/s = default -> ignored, using temperature")
                self._ss_default_logged = True
            self.sound_speed = None
            return
        if 1300.0 < m.data < 1700.0:
            self.sound_speed = float(m.data)

    def _on_rec_cfg(self, m) -> None:
        n = int(m.num_receivers) or len(m.receiver_x)
        if n < 3 or len(m.receiver_x) < n:
            self.get_logger().warn(f"receiver config with {n} receivers ignored")
            return
        self.rec = np.column_stack([m.receiver_x[:n], m.receiver_y[:n], m.receiver_z[:n]]).astype(float)
        c = self.rec[:, :2].mean(axis=0)
        self.polar_centre = topside_to_map(float(c[0]), float(c[1]), self.topside_heading_deg, self.topside)
        self.get_logger().info(f"receiver config: {n} receivers, array centre {c.round(2).tolist()} m from the "
                               f"topside reference, depth {self.rec[:, 2].round(2).tolist()} m")

    def _on_sbl_raw(self, m) -> None:
        if self.fix_source == "ranges":
            self._on_ranges(m)
            return
        t = _t(m.header.stamp)
        sig = (round(m.x, 4), round(m.y, 4), round(m.z, 4), tuple(round(d, 3) for d in m.receiver_distance))
        frozen = sig == self.last_sig
        self.last_sig = sig
        rho_box = math.hypot(m.x, m.y)
        reason = hygiene_reason(bool(m.position_valid), list(m.receiver_valid), list(m.receiver_distance),
                                float(m.std), rho_box, frozen, self.hyg)
        if reason is not None:
            self._count(reason)
            self._status({"t": t, "mode": self.selector.mode, "decision": "drop", "reason": reason})
            return
        # sound speed + own depth: correct the horizontal range, keep the bearing
        scale = self._scale() * self.calib_scale
        dz = None
        if self.use_own_depth and self.depth is not None:
            loc_depth = self.depth - float(self.lever[2])  # locator is above base_link by lever z
            dz = loc_depth - self.receiver_depth
        # box z = locator depth (U1's own depth sensor); vertical offset to the receivers for the slant range
        rho_c = correct_horizontal_range(rho_box, float(m.z) - self.receiver_depth, dz, scale)
        k = rho_c / rho_box if rho_box > 1e-6 else 1.0
        p_loc = topside_to_map(m.x * k, m.y * k, self.topside_heading_deg, self.topside)
        self._process(t, p_loc, rho_box)

    def _on_ranges(self, m) -> None:
        """Own robust solve from the raw ranges (default fix source)."""
        t = _t(m.header.stamp)
        sig = tuple(round(d, 3) for d in m.receiver_distance)
        frozen = sig == self.last_sig
        self.last_sig = sig
        reason = None
        sol = None
        if frozen:
            reason = "frozen"
        elif self.rec is None:
            reason = "no_receiver_config"
        elif self.depth is None:
            reason = "no_depth"
        elif len(m.receiver_distance) != len(self.rec):
            reason = "receiver_count_mismatch"
        if reason is None:
            z_loc = self.depth - float(self.lever[2])     # locator depth (it sits above base_link by lever z)
            sol = solve_from_ranges(list(m.receiver_distance), list(m.receiver_valid), self.rec, z_loc,
                                    self._scale() * self.calib_scale, self.range_cfg)
            if not sol.ok:
                reason = "solve: " + sol.reason
            elif float(np.hypot(*(sol.xy - self.rec[:, :2].mean(axis=0)))) < self.hyg.near_field_m:
                reason = "near_field"
        if reason is not None:
            self._count(reason)
            self._status({"t": t, "mode": self.selector.mode, "decision": "drop", "reason": reason})
            return
        p_loc = topside_to_map(float(sol.xy[0]), float(sol.xy[1]), self.topside_heading_deg, self.topside)
        cov_map = topside_cov_to_map(sol.cov, self.topside_heading_deg)
        self._process(t, p_loc, float(np.hypot(*sol.xy)), ls_cov=cov_map)

    def _on_navsatfix(self, m: NavSatFix) -> None:
        if m.status.status < 0 or (abs(m.latitude) < 0.1 and abs(m.longitude) < 0.1):
            self._count("invalid")
            return
        t = _t(m.header.stamp)
        sig = (round(m.latitude, 9), round(m.longitude, 9))
        frozen = sig == self.last_sig
        self.last_sig = sig
        if frozen:
            self._count("frozen")
            return
        p_loc = self._ll_to_map(m.latitude, m.longitude)
        if self.topside is None:
            self._count("no_topside")
            return
        rel = p_loc - self.topside
        rho = float(np.hypot(*rel))
        if rho < self.hyg.near_field_m:
            self._count("near_field")
            return
        scale = self._scale() * self.calib_scale
        p_loc = self.topside + rel * scale
        self._process(t, p_loc, rho)

    # ------------------------------------------------------------------ core
    def _process(self, t_stamp: float, p_loc: np.ndarray, rho_box: float,
                 ls_cov: Optional[np.ndarray] = None) -> None:
        t_meas = t_stamp - self.delay
        odom_meas = self.odom.at(t_meas)
        if odom_meas is None or len(self.odom) < 2:
            self._count("no_odom")
            return
        t_now = self.odom._t[-1]
        odom_now = self.odom.at(t_now)
        # topside rotation (surface calibration) and lever arm
        p_loc_uncal = p_loc.copy()
        p_loc = apply_similarity(p_loc, self.topside, self.calib_rot, 1.0, self.calib_shift)
        yaw, pitch, roll = self.att
        p_base = p_loc - lever_arm_map_xy(self.lever, yaw, pitch, roll)

        mode = self.selector.update(t_now, self.depth)

        # surface calibration pairs (SBL vs GNSS, both at the locator, relative to the topside)
        if mode == SURFACE_GNSS and self.gnss_last is not None and abs(self.gnss_last[0] - t_meas) < 0.3:
            g_loc = self.gnss_last[1] + lever_arm_map_xy(self.lever, yaw, pitch, roll)
            if np.hypot(*(g_loc - self.topside)) > self.calib_min_range:
                # uncalibrated SBL (after sound speed / scale) so the fit is the full correction to apply
                self.calib_pairs.append((p_loc_uncal - self.topside, g_loc - self.topside))

        centre = self.polar_centre if self.polar_centre is not None else self.topside
        rho_fix, th_fix = polar_about(p_base, centre)
        model = self.model
        if ls_cov is not None:
            # own range solve: geometry covariance, never below the empirical model (conservative)
            s_r, s_t = polar_sigmas_from_cov(p_base, ls_cov, centre)
            m_r, m_t = self.model.sigmas(rho_fix)
            model = FixedPolarModel(max(s_r, m_r), max(s_t, m_t))
        cov_fix = model.cov(rho_fix, th_fix)
        cand = Candidate(t=t_meas, p=p_base, cov=cov_fix, odom=odom_meas)
        dec = self.window.evaluate(cand, odom_now)
        status = {"t": t_now, "mode": mode, "decision": dec.reason, "accepted": dec.accepted,
                  "d": dec.distance, "infl": dec.inflation, "rho": rho_fix, "n_win": dec.n_window,
                  "scale": self._scale()}
        if len(self.calib_pairs) >= self.calib_min_pairs and len(self.calib_pairs) % 10 == 0:
            a = np.array([p[0] for p in self.calib_pairs])
            b = np.array([p[1] for p in self.calib_pairs])
            # real data (design note R2): the topside error needs rotation + scale + shift
            f = fit_similarity(a, b, with_scale=True, with_translation=True)
            status["calib_fit"] = {"rotation_deg": math.degrees(f.rotation_rad), "scale": f.scale,
                                   "shift_en": f.translation.tolist(), "rms_before": f.rms_before,
                                   "rms_after": f.rms_after, "n": f.n,
                                   "range_spread_m": float(np.ptp(np.hypot(b[:, 0], b[:, 1])))}

        if not dec.accepted:
            self._count(dec.reason)
            self._status(status)
            return
        if mode != SUBMERGED_SBL:
            self._count("not_submerged")
            status["published"] = False
            self._status(status)
            return
        if t_now - self.last_pub_t < self.min_interval:
            self._count("rate_limited")
            status["published"] = False
            self._status(status)
            return

        # shift to now with the local-EKF displacement (no feedback: local EKF never sees SBL)
        p_now = p_base + (odom_now - odom_meas)
        use_polar = self.meas_model == "polar" or (self.meas_model == "auto" and rho_fix >= self.polar_min_range)
        if use_polar and self.global_prior is not None:
            tg, pg = self.global_prior
            dg = self.odom.displacement(tg, t_now)
            prior = pg + (dg if dg is not None else 0.0)
            z, R = polar_pseudo_measurement(p_now, prior, centre, model)
            status["model"] = "polar"
        else:
            z, R = fix_measurement(p_now, centre, model)
            status["model"] = "fix"
        R = R * dec.inflation * self.cov_infl
        self._publish(t_now, z, R)
        self.last_pub_t = t_now
        status["published"] = True
        status["z"] = z.tolist()
        self._count("published")
        self._status(status)

    def _publish(self, t: float, z: np.ndarray, R: np.ndarray) -> None:
        out = Odometry()
        out.header.stamp.sec = int(math.floor(t))
        out.header.stamp.nanosec = int((t - math.floor(t)) * 1e9)
        out.header.frame_id = "map"
        out.child_frame_id = "base_link"
        out.pose.pose.position.x = float(z[0])
        out.pose.pose.position.y = float(z[1])
        out.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0], cov[1], cov[6], cov[7] = float(R[0, 0]), float(R[0, 1]), float(R[1, 0]), float(R[1, 1])
        for i in (14, 21, 28, 35):
            cov[i] = 1e6
        out.pose.covariance = cov
        tw = [0.0] * 36
        for i in (0, 7, 14, 21, 28, 35):
            tw[i] = 1e6
        out.twist.covariance = tw
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SblPositionFilter()
    try:
        rclpy.spin(node)
    finally:
        node.get_logger().info(f"counts: {node.counts}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
