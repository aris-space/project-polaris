"""Vehicle heading from the two GNSS antennas -> /gnss/heading (custom_msgs/GnssHeading).

Receiver 1 (rear antenna, M.2 / ublox_dgnss): /gnss1/ubx_nav_hp_pos_llh + /gnss1/ubx_nav_pvt (raw antenna positions;
the un-namespaced topics are the selector's base_link output and must not be used here).
Receiver 2 (front antenna, UART bridge / ubx_serial_gnss): /gnss2/ubx_nav_hp_pos_llh + /gnss2/ubx_nav_pvt.

Both run at the same measurement rate, so their epochs carry the same GPS time of week (itow); an epoch is used
when both HPPOSLLH and both PVT of that itow have arrived. Heading = bearing rear -> front minus the baseline's yaw
in base_link (TFs base_link -> gnss_link / gnss_link_2). Valid only when both receivers are RTK FIXED and the
measured antenna distance matches the frames (an integrity check against a wrong fix). While the frames are blank
(both 0.0) every epoch is published with valid = false, reason "antenna frames not set".

TEMPORARY (assume_x_baseline, default false here, switched on in sensors.launch.py until the frames are measured):
while the TF baseline is blank, assume both antennas on the vehicle's centre line, rear -> front along +x
(baseline yaw 0), at an unknown distance in [assumed_baseline_min_m, assumed_baseline_max_m]. The measured
distance is published in baseline_m (read it off and write it into gnss_antennas.yaml). As soon as the frames
are filled in, the TF values are used and this assumption is ignored.

Read-only for the rest of the system: nothing in the EKF uses it. imu_yaw_correction uses it as the reference of
the manual heading calibration; the start-up panel shows it in step 6.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from ublox_ubx_msgs.msg import UBXNavHPPosLLH, UBXNavPVT

from custom_msgs.msg import GnssHeading
from ekf_localization_pkg import dual_gnss_heading_math as dm

KEEP_EPOCHS = 20


def hp_llh(m):
    return (m.lat * 1e-7 + m.lat_hp * 1e-9, m.lon * 1e-7 + m.lon_hp * 1e-9, m.height * 1e-3 + m.height_hp * 1e-4)


def hp_invalid(m):
    return m.invalid_lon or m.invalid_lat or m.invalid_lon_hp or m.invalid_lat_hp


class DualGnssHeading(Node):
    def __init__(self):
        super().__init__("dual_gnss_heading")
        self.declare_parameter("rear_hp_topic", "/gnss1/ubx_nav_hp_pos_llh")
        self.declare_parameter("rear_pvt_topic", "/gnss1/ubx_nav_pvt")
        self.declare_parameter("front_hp_topic", "/gnss2/ubx_nav_hp_pos_llh")
        self.declare_parameter("front_pvt_topic", "/gnss2/ubx_nav_pvt")
        self.declare_parameter("output_topic", "/gnss/heading")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("rear_frame", "gnss_link")
        self.declare_parameter("front_frame", "gnss_link_2")
        self.declare_parameter("min_baseline_m", 0.2)
        self.declare_parameter("baseline_tol_m", 0.05)
        self.declare_parameter("require_fixed", True)
        self.declare_parameter("stale_s", 2.0)
        self.declare_parameter("assume_x_baseline", False)
        self.declare_parameter("assumed_baseline_min_m", 0.4)
        self.declare_parameter("assumed_baseline_max_m", 1.2)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.base_frame, self.rear_frame, self.front_frame = p("base_frame"), p("rear_frame"), p("front_frame")
        self.min_baseline = float(p("min_baseline_m"))
        self.tol = float(p("baseline_tol_m"))
        self.require_fixed = bool(p("require_fixed"))
        self.stale_s = float(p("stale_s"))
        self.assume_x = bool(p("assume_x_baseline"))
        self.assumed_min = float(p("assumed_baseline_min_m"))
        self.assumed_max = float(p("assumed_baseline_max_m"))
        self._warned_assumed = False

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(GnssHeading, p("output_topic"), qos)
        self.hp = {"rear": {}, "front": {}}
        self.carr = {"rear": {}, "front": {}}
        self.last_rx = {"rear": 0.0, "front": 0.0}
        self.last_pair = 0.0
        self.done_itow = set()
        for side in ("rear", "front"):
            self.create_subscription(UBXNavHPPosLLH, p(f"{side}_hp_topic"),
                                     lambda m, s=side: self._on_hp(s, m), qos)
            self.create_subscription(UBXNavPVT, p(f"{side}_pvt_topic"),
                                     lambda m, s=side: self._on_pvt(s, m), qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.expected = None  # (length_m, yaw_rad)
        self.create_timer(5.0, self._update_frames)
        self.create_timer(1.0, self._watchdog)
        self.get_logger().info(
            f"heading rear ({p('rear_hp_topic')}, {self.rear_frame}) -> front ({p('front_hp_topic')}, "
            f"{self.front_frame}) -> {p('output_topic')}")

    # ------------------------------------------------------------------ inputs
    def _update_frames(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.base_frame, self.rear_frame, Time())
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.front_frame, Time())
        except TransformException:
            self.expected = None
            return
        r, f = tr.transform.translation, tf.transform.translation
        self.expected = dm.baseline_from_tf((r.x, r.y, r.z), (f.x, f.y, f.z))

    def _on_hp(self, side, m):
        self.last_rx[side] = time.monotonic()
        self._store(self.hp[side], m.itow, m)
        self._try(m.itow)

    def _on_pvt(self, side, m):
        self._store(self.carr[side], m.itow, int(m.carr_soln.status))
        self._try(m.itow)

    @staticmethod
    def _store(d, itow, value):
        d[itow] = value
        while len(d) > KEEP_EPOCHS:
            d.pop(min(d))

    # ------------------------------------------------------------------ pairing + output
    def _try(self, itow):
        if itow in self.done_itow:
            return
        if not all(itow in self.hp[s] and itow in self.carr[s] for s in ("rear", "front")):
            return
        self.done_itow.add(itow)
        self.last_pair = time.monotonic()
        while len(self.done_itow) > KEEP_EPOCHS:
            self.done_itow.discard(min(self.done_itow))
        self._publish_epoch(itow)

    def _publish_epoch(self, itow):
        if self.expected is None:
            self._update_frames()
        rear, front = self.hp["rear"][itow], self.hp["front"][itow]
        msg = GnssHeading()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.itow = itow
        msg.carr_soln_rear, msg.carr_soln_front = self.carr["rear"][itow], self.carr["front"][itow]
        if hp_invalid(rear) or hp_invalid(front):
            msg.valid, msg.reason = False, "invalid position flag in HPPOSLLH"
            self.pub.publish(msg)
            return
        length_exp, yaw_b = self.expected if self.expected is not None else (None, 0.0)
        frames_blank = length_exp is None or length_exp < self.min_baseline
        use_assumed = self.assume_x and frames_blank
        if use_assumed:
            yaw_b = 0.0  # TEMPORARY: rear -> front along +x on the centre line
            if not self._warned_assumed:
                self._warned_assumed = True
                self.get_logger().warn(
                    "antenna frames blank: TEMPORARY assumption rear -> front along +x on the centre line, "
                    f"distance {self.assumed_min:.2f}-{self.assumed_max:.2f} m (fill gnss_antennas.yaml)")
        yaw, sigma, length = dm.vehicle_heading(hp_llh(rear), hp_llh(front), rear.h_acc * 1e-4,
                                                front.h_acc * 1e-4, yaw_b)
        msg.baseline_m = length
        msg.baseline_expected_m = (length_exp if length_exp is not None and not use_assumed else float("nan"))
        msg.baseline_yaw_body_deg = math.degrees(yaw_b)
        if math.isfinite(yaw):
            msg.yaw_enu_rad = yaw
            msg.heading_compass_deg = dm.enu_to_compass_deg(yaw)
            msg.sigma_deg = sigma
        else:
            msg.yaw_enu_rad = msg.heading_compass_deg = msg.sigma_deg = float("nan")
        if use_assumed:
            msg.reason = dm.check_pair_assumed(msg.carr_soln_rear, msg.carr_soln_front, length,
                                               min_m=self.assumed_min, max_m=self.assumed_max,
                                               require_fixed=self.require_fixed)
        else:
            msg.reason = dm.check_pair(msg.carr_soln_rear, msg.carr_soln_front, length, length_exp,
                                       min_baseline_m=self.min_baseline, tol_m=self.tol,
                                       require_fixed=self.require_fixed)
        if not msg.reason and not math.isfinite(yaw):
            msg.reason = "zero measured baseline"
        msg.valid = not msg.reason
        self.pub.publish(msg)

    def _watchdog(self):
        """Publish an invalid message when one receiver is silent (no pairs -> nothing else would say why)."""
        now = time.monotonic()
        silent = [s for s in ("rear", "front") if now - self.last_rx[s] > self.stale_s]
        if not silent and now - self.last_pair <= self.stale_s:
            return
        msg = GnssHeading()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.valid = False
        names = {"rear": "receiver 1 (rear, /gnss1/*)", "front": "receiver 2 (front, /gnss2/*)"}
        if silent:
            msg.reason = "no data from " + " and ".join(names[s] for s in silent)
        else:
            # Both publish, but no epoch pair: different measurement rates / epochs, or a PVT missing.
            last = {s: (max(self.hp[s]) if self.hp[s] else None) for s in ("rear", "front")}
            msg.reason = (f"both receivers publish but their epochs do not pair (last itow rear {last['rear']}, "
                          f"front {last['front']}; same measurement rate? NAV-PVT enabled on both?)")
        msg.yaw_enu_rad = msg.heading_compass_deg = msg.sigma_deg = float("nan")
        msg.baseline_m = msg.baseline_expected_m = float("nan")
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DualGnssHeading()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
