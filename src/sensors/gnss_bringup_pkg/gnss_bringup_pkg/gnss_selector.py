"""GNSS redundancy: picks the rear (receiver 1, M.2) or the front receiver (receiver 2, UART bridge) and republishes
it on the topics the rest of the system reads, converted from the antenna to base_link.

Inputs (raw, per receiver):
  /gnss1/{fix, ubx_nav_pvt, ubx_nav_hp_pos_llh}   rear antenna, frame gnss_link   (ublox_dgnss, namespace gnss1)
  /gnss2/{fix, ubx_nav_pvt, ubx_nav_hp_pos_llh}   front antenna, frame gnss_link_2 (ubx_serial_gnss, namespace gnss2)
  /imu/data_corrected  vehicle orientation (ENU, calibrated heading) to rotate the antenna lever arm
  TF base_link -> gnss_link / gnss_link_2  antenna positions (gnss_bringup_pkg/config/gnss_antennas.yaml)

Outputs (same names, types and QoS as before the second receiver, so EKF / datum watchdog / NTRIP / panel are
unchanged): /fix, /ubx_nav_pvt, /ubx_nav_hp_pos_llh of the ACTIVE receiver, positions moved from the antenna to
base_link (p_base = p_antenna - R * lever arm), headers (stamps) kept, so same-epoch matching by stamp still works.
/fix carries frame_id base_link. Velocities, accuracies and status fields pass through unchanged.

Because both receivers are converted to the same point, a switch does not move the position (up to the lever-arm
error: heading error x lever arm, ~2 cm per degree at 1.2 m). Before the heading calibration the IMU yaw is arbitrary,
so the converted position can be off by up to the lever arm; the global EKF only starts after that step. With blank
frames (0.0) nothing is converted (and a switch jumps by the antenna distance).

Failover (gnss_select_math.Failover): rear = primary; to the front if the rear is silent > fail_timeout_s or not RTK
FIXED while the front is (for rtk_switch_s); back after the rear is healthy for return_s.
Status: /gnss/selector_status (String JSON, latched; on every switch and at 1 Hz).
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from ublox_ubx_msgs.msg import UBXNavHPPosLLH, UBXNavPVT

from gnss_bringup_pkg import gnss_select_math as gm

SIDES = ("rear", "front")


class GnssSelector(Node):
    def __init__(self):
        super().__init__("gnss_selector")
        self.declare_parameter("rear_ns", "/gnss1")
        self.declare_parameter("front_ns", "/gnss2")
        self.declare_parameter("rear_frame", "gnss_link")
        self.declare_parameter("front_frame", "gnss_link_2")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("imu_topic", "/imu/data_corrected")
        self.declare_parameter("imu_max_age_s", 5.0)
        self.declare_parameter("fail_timeout_s", 1.0)
        self.declare_parameter("rtk_switch_s", 2.0)
        self.declare_parameter("return_s", 10.0)
        self.declare_parameter("convert_to_base_link", True)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self.frames = {"rear": p("rear_frame"), "front": p("front_frame")}
        self.base_frame = p("base_frame")
        self.imu_max_age = float(p("imu_max_age_s"))
        self.convert = bool(p("convert_to_base_link"))
        self.failover = gm.Failover(float(p("fail_timeout_s")), float(p("rtk_switch_s")), float(p("return_s")))

        ubx_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)  # = ublox_dgnss SystemDefaultsQoS
        self.pub_fix = self.create_publisher(NavSatFix, "/fix", qos_profile_sensor_data)  # as ublox_nav_sat_fix_hp
        self.pub_pvt = self.create_publisher(UBXNavPVT, "/ubx_nav_pvt", ubx_qos)
        self.pub_hp = self.create_publisher(UBXNavHPPosLLH, "/ubx_nav_hp_pos_llh", ubx_qos)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_status = self.create_publisher(String, "/gnss/selector_status", latched)

        self.last_pos = {s: None for s in SIDES}  # monotonic time of the last hp / fix
        self.carr = {s: None for s in SIDES}
        self.counts = {s: 0 for s in SIDES}
        ns = {"rear": p("rear_ns").rstrip("/"), "front": p("front_ns").rstrip("/")}
        for side in SIDES:
            self.create_subscription(NavSatFix, f"{ns[side]}/fix", lambda m, s=side: self._on_fix(s, m),
                                     qos_profile_sensor_data)
            self.create_subscription(UBXNavPVT, f"{ns[side]}/ubx_nav_pvt", lambda m, s=side: self._on_pvt(s, m),
                                     qos_profile_sensor_data)
            self.create_subscription(UBXNavHPPosLLH, f"{ns[side]}/ubx_nav_hp_pos_llh",
                                     lambda m, s=side: self._on_hp(s, m), qos_profile_sensor_data)
        self.q = None
        self.q_rx = None
        self.create_subscription(Imu, p("imu_topic"), self._on_imu, qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lever = {s: None for s in SIDES}
        self.create_timer(5.0, self._update_frames)
        self.create_timer(0.1, self._evaluate)
        self.create_timer(1.0, self._publish_status)
        self._last_conv_ok = None
        self.get_logger().info(f"GNSS selector: rear {ns['rear']} (primary), front {ns['front']} -> /fix, "
                               f"/ubx_nav_pvt, /ubx_nav_hp_pos_llh (base_link: {self.convert})")

    # ------------------------------------------------------------------ inputs
    def _update_frames(self):
        for side in SIDES:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, self.frames[side], Time())
                tr = t.transform.translation
                self.lever[side] = (tr.x, tr.y, tr.z)
            except TransformException:
                self.lever[side] = None

    def _on_imu(self, m):
        o = m.orientation
        if o.x == 0.0 and o.y == 0.0 and o.z == 0.0 and o.w == 0.0:
            return
        self.q = (o.x, o.y, o.z, o.w)
        self.q_rx = time.monotonic()

    def _on_pvt(self, side, m):
        self.carr[side] = int(m.carr_soln.status)
        if side == self.failover.active:
            de, dn, du = self._shift(side)
            if de or dn or du:
                lat, lon, h = gm.shift_llh(m.lat * 1e-7, m.lon * 1e-7, m.height * 1e-3, de, dn, du)
                m.lat, m.lon = int(round(lat * 1e7)), int(round(lon * 1e7))
                m.height = int(round(h * 1e3))
                m.hmsl = int(round(m.hmsl + du * 1e3))
            self.pub_pvt.publish(m)

    def _on_hp(self, side, m):
        self.last_pos[side] = time.monotonic()
        self.counts[side] += 1
        if side == self.failover.active:
            de, dn, du = self._shift(side)
            if de or dn or du:
                lat0 = m.lat * 1e-7 + m.lat_hp * 1e-9
                lon0 = m.lon * 1e-7 + m.lon_hp * 1e-9
                h0 = m.height * 1e-3 + m.height_hp * 1e-4
                lat, lon, h = gm.shift_llh(lat0, lon0, h0, de, dn, du)
                m.lat, m.lat_hp = gm.encode_hp_deg(lat)
                m.lon, m.lon_hp = gm.encode_hp_deg(lon)
                m.height, m.height_hp = gm.encode_hp_mm(h)
                m.hmsl, m.hmsl_hp = gm.encode_hp_mm(m.hmsl * 1e-3 + m.hmsl_hp * 1e-4 + du)
            self.pub_hp.publish(m)

    def _on_fix(self, side, m):
        if side != self.failover.active:
            return
        de, dn, du = self._shift(side)
        if de or dn or du:
            m.latitude, m.longitude, m.altitude = gm.shift_llh(m.latitude, m.longitude, m.altitude, de, dn, du)
        if self._last_conv_ok:
            m.header.frame_id = self.base_frame  # position is base_link (lever arm applied, or zero lever arm)
        self.pub_fix.publish(m)

    # ------------------------------------------------------------------ conversion + failover
    def _shift(self, side):
        """(de, dn, du) antenna -> base_link for this receiver, or zeros if not possible / disabled."""
        lever = self.lever[side]
        imu_ok = self.q is not None and time.monotonic() - self.q_rx <= self.imu_max_age
        ok = self.convert and lever is not None and imu_ok
        if ok != self._last_conv_ok:
            self._last_conv_ok = ok
            if not ok and self.convert:
                why = "no antenna TF" if lever is None else "no recent /imu/data_corrected"
                self.get_logger().warn(f"antenna -> base_link conversion OFF ({why}): antenna position passed through")
            elif ok:
                self.get_logger().info("antenna -> base_link conversion ON")
        if not ok or lever == (0.0, 0.0, 0.0):
            return 0.0, 0.0, 0.0
        return gm.antenna_to_base_shift(self.q, lever)

    def _ages(self):
        now = time.monotonic()
        return {s: (now - self.last_pos[s]) if self.last_pos[s] is not None else math.inf for s in SIDES}

    def _evaluate(self):
        ages = self._ages()
        if self.failover.update(time.monotonic(), ages["rear"], ages["front"], self.carr["rear"],
                                self.carr["front"]):
            self.get_logger().warn(f"GNSS switched to {self.failover.active.upper()} receiver: "
                                   f"{self.failover.reason}")
            self._publish_status()

    def _publish_status(self):
        ages = self._ages()
        imu_age = (time.monotonic() - self.q_rx) if self.q_rx is not None else None
        st = {
            "active": self.failover.active,
            "reason": self.failover.reason,
            "switches": self.failover.switches,
            "receivers": {s: {"age_s": None if math.isinf(ages[s]) else round(ages[s], 2),
                              "carr_soln": self.carr[s], "epochs": self.counts[s],
                              "lever_arm_m": self.lever[s]} for s in SIDES},
            "base_link_conversion": bool(self._last_conv_ok),
            "imu_age_s": None if imu_age is None else round(imu_age, 2),
            "time_s": round(time.time(), 2),
        }
        self.pub_status.publish(String(data=json.dumps(st)))


def main(args=None):
    rclpy.init(args=args)
    node = GnssSelector()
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
