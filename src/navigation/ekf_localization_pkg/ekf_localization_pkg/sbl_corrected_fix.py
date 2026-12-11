"""
sbl_corrected_fix — sound-speed corrected SBL fixes, ALWAYS ON (Gleb 2026-12-04), independent of sbl_mode / the EKF.

NOT fused: the global EKF keeps using sbl_position_filter (own range solve) only when sbl_mode = fuse. These topics
are for display, tools and bags, so a corrected track exists even with the fusion off.

Sound speed c from /sensors/water/speed_of_sound_m_s (water_sound_speed: typed or Keller temperature). Without a
value nothing is published (status says why). The box always solves with 1475 m/s.

Outputs (locator position, frame sbl_link, like /waterlinked_ugps/navsatfix):
  A  /waterlinked_ugps/navsatfix_corrected  vendor FILTERED fix, horizontal distance from the receiver-array centre
                                            scaled by c/1475 with our pressure depth, bearing kept. Smooth; residual in a
                                            noise-free test: mm; the real box filter is a black box.
  B  /waterlinked_ugps/navsatfix_own        our own robust solve: every raw range scaled by c/1475, then
                                            solve_from_ranges (pressure depth, robust mixture, mirror / ambiguity
                                            rejection) — the same maths as the EKF's default SBL path. One fix per
                                            ping; rejected pings are not published.
  /sbl_corrected/status                     JSON: c, scale, topside pose source / age, counts per reason.

Topside pose (lat, lon, heading clockwise from north) from the box, GET <waterlinked_url>/api/v1/position/master,
every topside_poll_s (follows the step-4 / step-7 calibrations). Parameters topside_lat / topside_lon /
topside_heading_deg (non-zero lat) override it (bag replays without the box).
"""
from __future__ import annotations

import json
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float64, String

from ekf_localization_pkg.sbl_corrected_math import (
    cov_topside_to_en, en_to_latlon, navsat_covariance, rescale_about_centre, topside_to_en,
)
from ekf_localization_pkg.sbl_fusion_math import (
    BOX_SOUND_SPEED_M_S, RangeSolveConfig, lever_from_mount_msg, solve_from_ranges)

try:
    from custom_msgs.msg import SblRaw, SblReceiverConfig
except ImportError:  # pragma: no cover
    SblRaw = SblReceiverConfig = None


class SblCorrectedFix(Node):
    def __init__(self) -> None:
        super().__init__("sbl_corrected_fix")
        P = self.declare_parameter
        P("waterlinked_url", "http://192.168.194.94")
        P("topside_poll_s", 10.0)
        P("http_timeout_s", 2.0)
        P("topside_lat", 0.0)                 # non-zero -> fixed topside pose (replays), no box polling
        P("topside_lon", 0.0)
        P("topside_heading_deg", 0.0)
        P("sound_speed_topic", "/sensors/water/speed_of_sound_m_s")
        P("depth_topic", "/sensors/pressure/pose_enu")
        P("receiver_config_topic", "/waterlinked/ugps/sbl_receiver_config")
        P("sbl_raw_topic", "/waterlinked/ugps/sbl_raw")
        P("relative_topic", "/waterlinked_ugps/locator_position_relative_wrt_topside")
        P("quality_topic", "/waterlinked_ugps/locator_acoustic_quality")
        P("corrected_topic", "/waterlinked_ugps/navsatfix_corrected")
        P("own_topic", "/waterlinked_ugps/navsatfix_own")
        P("status_topic", "/sbl_corrected/status")
        P("locator_lever_arm", [-0.661783, 0.00025, 0.198384])   # TOP mount; replaced by /sbl/mount (base_link -> sbl_link) (sensors launch static TF)
        P("mount_topic", "/sbl/mount")   # latched JSON from uwgpsg2 sbl_mount (top / bottom)
        P("near_field_m", 2.5)
        P("depth_max_age_s", 2.0)
        P("use_own_depth", True)              # A: our pressure depth for the horizontal range (False: box z)
        P("pair_max_dt_s", 0.2)               # A: relative fix <-> acoustic quality of the same poll
        P("var_up_m2", 0.04)
        P("range_sigma_a", RangeSolveConfig.sigma_a)
        P("range_sigma_b", RangeSolveConfig.sigma_b)
        P("range_eps", RangeSolveConfig.eps)
        P("range_rho_span", RangeSolveConfig.rho_span)
        P("range_min_inliers", RangeSolveConfig.min_inliers)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.url = str(g("waterlinked_url")).rstrip("/")
        self.poll_s = float(g("topside_poll_s"))
        self.http_timeout = float(g("http_timeout_s"))
        self.lever = np.array(g("locator_lever_arm"), dtype=float)
        self.near_field = float(g("near_field_m"))
        self.depth_max_age = float(g("depth_max_age_s"))
        self.var_up = float(g("var_up_m2"))
        self.use_own_depth = bool(g("use_own_depth"))
        self.pair_dt = float(g("pair_max_dt_s"))
        self.range_cfg = RangeSolveConfig(sigma_a=float(g("range_sigma_a")), sigma_b=float(g("range_sigma_b")),
                                          eps=float(g("range_eps")), rho_span=float(g("range_rho_span")),
                                          min_inliers=int(g("range_min_inliers")))
        self._lock = threading.Lock()
        self.topside = None          # (lat, lon, heading_deg, source, unix time)
        fixed_lat = float(g("topside_lat"))
        if abs(fixed_lat) > 0.1:
            self.topside = (fixed_lat, float(g("topside_lon")), float(g("topside_heading_deg")), "parameters",
                            time.time())
        self.c: Optional[float] = None
        self.depth: Optional[float] = None
        self.depth_t = -1e9
        self.rec: Optional[np.ndarray] = None
        # A pairing: the driver stamps the relative fix and the acoustic quality (= stamp of the global fix) with
        # two separate time.time() calls of the same poll, relative first -> pair by time, either arrival order.
        self.pending_rel = None      # (t, msg) relative fix waiting for its quality
        self.pending_q = None        # (t, std, valid) quality waiting for its relative fix
        self.last_sig = None
        self.counts = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Float64, str(g("sound_speed_topic")), self._on_c, latched)
        self.create_subscription(String, str(g("mount_topic")), self._on_mount, latched)
        self.create_subscription(PoseWithCovarianceStamped, str(g("depth_topic")), self._on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(Vector3Stamped, str(g("quality_topic")), self._on_quality, 20)
        self.create_subscription(Vector3Stamped, str(g("relative_topic")), self._on_relative, 20)
        if SblRaw is not None:
            self.create_subscription(SblReceiverConfig, str(g("receiver_config_topic")), self._on_rec_cfg, latched)
            self.create_subscription(SblRaw, str(g("sbl_raw_topic")), self._on_raw, 20)
        else:
            self.get_logger().warn("custom_msgs SblRaw not available: only the corrected vendor fix (A)")
        self.pub_a = self.create_publisher(NavSatFix, str(g("corrected_topic")), qos_profile_sensor_data)
        self.pub_b = self.create_publisher(NavSatFix, str(g("own_topic")), qos_profile_sensor_data)
        self.pub_status = self.create_publisher(String, str(g("status_topic")), 10)
        self.create_timer(2.0, self._publish_status)
        if self.topside is None:
            threading.Thread(target=self._poll_topside, daemon=True).start()
        self.get_logger().info(
            f"sbl_corrected_fix: A -> {g('corrected_topic')}, B -> {g('own_topic')}; topside pose "
            f"{'from parameters' if self.topside else 'from ' + self.url + '/api/v1/position/master'}")

    # ------------------------------------------------------------------ inputs
    def _count(self, key: str) -> None:
        self.counts[key] = self.counts.get(key, 0) + 1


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
    def _on_c(self, m: Float64) -> None:
        if 1300.0 < m.data < 1700.0:
            self.c = float(m.data)

    def _on_depth(self, m: PoseWithCovarianceStamped) -> None:
        self.depth = -float(m.pose.pose.position.z)
        self.depth_t = time.time()

    def _on_rec_cfg(self, m) -> None:
        n = int(m.num_receivers) or len(m.receiver_x)
        if n < 3 or len(m.receiver_x) < n:
            self.get_logger().warn(f"receiver config with {n} receivers ignored")
            return
        self.rec = np.column_stack([m.receiver_x[:n], m.receiver_y[:n], m.receiver_z[:n]]).astype(float)

    @staticmethod
    def _stamp_s(m) -> float:
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _on_quality(self, m: Vector3Stamped) -> None:
        tq, std, valid = self._stamp_s(m), float(m.vector.x), bool(m.vector.y >= 0.5)
        if self.pending_rel is not None and abs(tq - self.pending_rel[0]) <= self.pair_dt:
            _, rel = self.pending_rel
            self.pending_rel = None
            self._publish_a(rel, std, valid)
            return
        self.pending_q = (tq, std, valid)

    def _on_relative(self, m: Vector3Stamped) -> None:
        tr = self._stamp_s(m)
        if self.pending_q is not None and abs(self.pending_q[0] - tr) <= self.pair_dt:
            _, std, valid = self.pending_q
            self.pending_q = None
            self._publish_a(m, std, valid)
            return
        if self.pending_rel is not None:      # previous fix never got its quality: publish it, validity unknown
            self._publish_a(self.pending_rel[1], -1.0, True, paired=False)
        self.pending_rel = (tr, m)

    def _poll_topside(self) -> None:
        import requests
        while rclpy.ok():
            try:
                r = requests.get(self.url + "/api/v1/position/master", timeout=self.http_timeout)
                d = r.json() if r.ok else {}
                lat, lon = d.get("lat"), d.get("lon", d.get("long"))
                if lat is not None and lon is not None and abs(float(lat)) > 0.1:
                    with self._lock:
                        self.topside = (float(lat), float(lon), float(d.get("orientation", 0.0)), "box",
                                        time.time())
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"topside pose poll failed: {exc}", throttle_duration_sec=60.0)
            time.sleep(self.poll_s)

    # ------------------------------------------------------------------ common
    def _ready(self) -> Optional[str]:
        if self.c is None:
            return "no_sound_speed"
        if self.topside is None:
            return "no_topside_pose"
        return None

    def _locator_depth(self) -> Optional[float]:
        if self.depth is None or time.time() - self.depth_t > self.depth_max_age:
            return None
        return self.depth - float(self.lever[2])      # locator depth: lever z is up (+top, -bottom mount)

    def _fix(self, header, xy, cov_topside, status_ok: bool, std: Optional[float],
             depth_down: Optional[float] = None) -> NavSatFix:
        with self._lock:
            lat0, lon0, heading, _, _ = self.topside
        e, n = topside_to_en(float(xy[0]), float(xy[1]), heading)
        lat, lon = en_to_latlon(e, n, lat0, lon0)
        out = NavSatFix()
        out.header = header
        out.header.frame_id = "sbl_link"
        out.latitude, out.longitude = lat, lon
        z = depth_down if depth_down is not None else self._locator_depth()
        out.altitude = -z if z is not None else 0.0
        out.status.service = NavSatStatus.SERVICE_GPS
        out.status.status = NavSatStatus.STATUS_FIX if status_ok else NavSatStatus.STATUS_NO_FIX
        if cov_topside is not None:
            cov, known = navsat_covariance(cov_topside_to_en(cov_topside, heading), self.var_up)
        elif std is not None and std > 0.0:
            cov, known = navsat_covariance(np.diag([std * std, std * std]), max((2.0 * std) ** 2, 1.0))
        else:
            cov, known = [0.0] * 9, False
        out.position_covariance = cov
        out.position_covariance_type = (NavSatFix.COVARIANCE_TYPE_KNOWN if known
                                        else NavSatFix.COVARIANCE_TYPE_UNKNOWN)
        return out

    # ------------------------------------------------------------------ A: vendor fix, rescaled
    def _publish_a(self, m: Vector3Stamped, std: float, valid: bool, paired: bool = True) -> None:
        reason = self._ready() or (None if self.rec is not None else "no_receiver_config")
        if reason is not None:
            self._count("A " + reason)
            return
        scale = self.c / BOX_SOUND_SPEED_M_S
        z_loc = self._locator_depth() if self.use_own_depth else None
        rz = float(np.mean(self.rec[:, 2]))
        dz = None if z_loc is None else z_loc - rz
        xy = rescale_about_centre((m.vector.x, m.vector.y), float(m.vector.z), self.rec[:, :2].mean(axis=0), rz,
                                  dz, scale)
        self.pub_a.publish(self._fix(m.header, xy, None, bool(valid), std, z_loc if z_loc is not None
                                     else float(m.vector.z)))
        self._count("A published" + ("" if valid else " (vendor invalid)") + ("" if paired else " (no quality)"))

    # ------------------------------------------------------------------ B: own range solve
    def _on_raw(self, m) -> None:
        reason = self._ready()
        sig = tuple(round(d, 3) for d in m.receiver_distance)
        frozen = sig == self.last_sig
        self.last_sig = sig
        z_loc = self._locator_depth()
        n_valid = sum(1 for v, d in zip(m.receiver_valid, m.receiver_distance) if v and d > 0.0)
        n_min = max(self.range_cfg.min_inliers, 3)
        if reason is None:
            if n_valid < n_min:
                reason = f"valid<{n_min}"          # before "frozen": repeated all-invalid polls are not "frozen"
            elif frozen:
                reason = "frozen"
            elif self.rec is None:
                reason = "no_receiver_config"
            elif z_loc is None:
                reason = "no_depth"
            elif len(m.receiver_distance) != len(self.rec):
                reason = "receiver_count_mismatch"
        if reason is not None:
            self._count("B " + reason)
            return
        sol = solve_from_ranges(list(m.receiver_distance), list(m.receiver_valid), self.rec, z_loc,
                                self.c / BOX_SOUND_SPEED_M_S, self.range_cfg)
        if not sol.ok:
            self._count("B solve: " + sol.reason)
            return
        if float(np.hypot(*(sol.xy - self.rec[:, :2].mean(axis=0)))) < self.near_field:
            self._count("B near_field")
            return
        self.pub_b.publish(self._fix(m.header, sol.xy, sol.cov, True, None, z_loc))
        self._count("B published")

    def _publish_status(self) -> None:
        ts = self.topside
        st = {"t": time.time(), "sound_speed_m_s": self.c,
              "scale": None if self.c is None else round(self.c / BOX_SOUND_SPEED_M_S, 5),
              "topside": None if ts is None else {"lat": ts[0], "lon": ts[1], "heading_deg": ts[2],
                                                  "source": ts[3], "age_s": round(time.time() - ts[4], 1)},
              "receivers": None if self.rec is None else int(len(self.rec)),
              "depth_m": self.depth, "counts": self.counts}
        self.pub_status.publish(String(data=json.dumps(st, default=float)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SblCorrectedFix()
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
