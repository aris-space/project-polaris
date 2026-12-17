"""Pure math of the GNSS selector (no ROS imports; unit-tested in test/test_gnss_select_math.py).

- antenna -> base_link: p_base = p_antenna - R(q) * l, with l = antenna position in base_link (static TF) and q the
  vehicle orientation in ENU (corrected IMU). Done on the WGS84 tangent plane (exact to << 1 mm over metres).
- re-encoding of shifted positions into the UBX integer fields (1e-7 deg + 1e-9 deg high-precision part, mm + 0.1 mm).
- the failover rule (rear = primary, front = backup).
"""

import math

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def rotate(q, v):
    """Rotate vector v by unit quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def shift_llh(lat_deg, lon_deg, h_m, de, dn, du):
    """Point moved by (de, dn, du) metres East / North / Up."""
    lat = math.radians(lat_deg)
    s = math.sin(lat)
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    r_n = WGS84_A * (1.0 - WGS84_E2) / (w ** 3) + h_m
    r_e = (WGS84_A / w + h_m) * math.cos(lat)
    return lat_deg + math.degrees(dn / r_n), lon_deg + math.degrees(de / r_e), h_m + du


def antenna_to_base_shift(q_enu, lever_xyz):
    """(de, dn, du) to ADD to the antenna position to get base_link = -R(q) * l."""
    e, n, u = rotate(q_enu, lever_xyz)
    return -e, -n, -u


def encode_hp_deg(value_deg):
    """deg -> (int 1e-7 deg, int8 1e-9 deg part in -50..50), value = a * 1e-7 + b * 1e-9."""
    total = int(round(value_deg * 1e9))
    a = int(round(total / 100.0))
    return a, total - a * 100


def encode_hp_mm(value_m):
    """m -> (int mm, int8 0.1 mm part in -5..5)."""
    total = int(round(value_m * 1e4))
    a = int(round(total / 10.0))
    return a, total - a * 10


class Failover:
    """Rear (primary) / front (backup) choice.

    rear -> front: the rear is silent (> fail_timeout_s) while the front is fresh, or the rear is not RTK FIXED while
    the front is, continuously for rtk_switch_s.
    front -> rear: at once if the front is silent and the rear fresh; otherwise once the rear has been healthy
    (fresh and FIXED, or at least as good as the front) continuously for return_s.
    """

    def __init__(self, fail_timeout_s=1.0, rtk_switch_s=2.0, return_s=10.0):
        self.fail_timeout_s = fail_timeout_s
        self.rtk_switch_s = rtk_switch_s
        self.return_s = return_s
        self.active = "rear"
        self.reason = "start (rear = primary)"
        self.switches = 0
        self._cond_since = None

    def _held(self, cond, now, need_s):
        if not cond:
            self._cond_since = None
            return False
        if self._cond_since is None:
            self._cond_since = now
        return now - self._cond_since >= need_s

    def update(self, now, age_rear, age_front, carr_rear, carr_front):
        """age_* = seconds since the last position of that receiver (inf if never); carr_* = 0/1/2 or None.
        Returns True if the active receiver changed."""
        fresh_r = age_rear <= self.fail_timeout_s
        fresh_f = age_front <= self.fail_timeout_s
        fixed_r, fixed_f = carr_rear == 2, carr_front == 2
        if self.active == "rear":
            if not fresh_r and fresh_f:
                return self._switch("front", f"rear silent for {age_rear:.1f} s")
            if self._held(fresh_r and fresh_f and not fixed_r and fixed_f, now, self.rtk_switch_s):
                return self._switch("front", f"rear not RTK FIXED (carr {carr_rear}) while front is, "
                                             f"for {self.rtk_switch_s:.0f} s")
            return False
        # active == front
        if not fresh_f and fresh_r:
            return self._switch("rear", f"front silent for {age_front:.1f} s")
        rear_good = fresh_r and (fixed_r or (carr_rear or 0) >= (carr_front or 0))
        if self._held(rear_good, now, self.return_s):
            return self._switch("rear", f"rear healthy again for {self.return_s:.0f} s")
        return False

    def _switch(self, to, reason):
        self.active = to
        self.reason = reason
        self.switches += 1
        self._cond_since = None
        return True
