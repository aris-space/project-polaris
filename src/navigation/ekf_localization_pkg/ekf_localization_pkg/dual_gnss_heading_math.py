"""Pure math of the dual-antenna GNSS heading (no ROS imports; unit-tested in test/test_dual_gnss_heading.py).

Conventions:
- ENU yaw: 0 = East, counter-clockwise positive, radians, wrapped to (-pi, pi]. Same as imu_yaw_correction.
- Compass heading: 0 = North, clockwise positive, degrees in [0, 360).
- Baseline: rear antenna (receiver 1) -> front antenna (receiver 2).
"""

import math

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def enu_to_compass_deg(yaw_enu_rad):
    return (90.0 - math.degrees(yaw_enu_rad)) % 360.0


def enu_delta(lat1_deg, lon1_deg, h1_m, lat2_deg, lon2_deg):
    """East / north offset (m) of point 2 from point 1 on the local tangent plane at point 1.

    Exact enough for antenna baselines of a few metres (curvature error ~ baseline^2 / R, far below 1 mm).
    """
    lat = math.radians(lat1_deg)
    s = math.sin(lat)
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    r_n = WGS84_A * (1.0 - WGS84_E2) / (w ** 3) + h1_m  # meridian radius
    r_e = (WGS84_A / w + h1_m) * math.cos(lat)  # radius of the parallel
    dlat = math.radians(lat2_deg - lat1_deg)
    dlon = math.radians(((lon2_deg - lon1_deg) + 180.0) % 360.0 - 180.0)
    return dlon * r_e, dlat * r_n


def baseline_from_tf(rear_xyz, front_xyz):
    """Horizontal length (m) and yaw (rad, in base_link) of rear -> front from the two antenna translations."""
    bx = front_xyz[0] - rear_xyz[0]
    by = front_xyz[1] - rear_xyz[1]
    return math.hypot(bx, by), math.atan2(by, bx)


def vehicle_heading(rear_llh, front_llh, h_acc_rear_m, h_acc_front_m, baseline_yaw_body_rad):
    """Vehicle ENU yaw (rad), 1-sigma (deg) and measured horizontal baseline (m).

    rear_llh / front_llh = (lat_deg, lon_deg, h_m). The bearing of the measured baseline minus the baseline's
    own yaw in base_link gives the yaw of base_link.
    """
    de, dn = enu_delta(rear_llh[0], rear_llh[1], rear_llh[2], front_llh[0], front_llh[1])
    length = math.hypot(de, dn)
    if length <= 0.0:
        return float("nan"), float("inf"), 0.0
    bearing = math.atan2(dn, de)
    yaw = wrap_pi(bearing - baseline_yaw_body_rad)
    sigma_deg = math.degrees(math.hypot(h_acc_rear_m, h_acc_front_m) / length)
    return yaw, sigma_deg, length


def check_pair(carr_rear, carr_front, length_m, expected_m, *, min_baseline_m=0.2, tol_m=0.05,
               require_fixed=True):
    """'' if the pair may be used, otherwise the reason."""
    if expected_m is None:
        return "antenna transforms base_link -> gnss_link / gnss_link_2 not available"
    if expected_m < min_baseline_m:
        return f"antenna frames not set (TF baseline {expected_m:.2f} m < {min_baseline_m:.2f} m)"
    if require_fixed and (carr_rear != 2 or carr_front != 2):
        names = {0: "none", 1: "float", 2: "fixed"}
        return (f"RTK not fixed on both receivers (rear {names.get(carr_rear, carr_rear)}, "
                f"front {names.get(carr_front, carr_front)})")
    if abs(length_m - expected_m) > tol_m:
        return (f"baseline mismatch: measured {length_m:.3f} m vs frames {expected_m:.3f} m "
                f"(tolerance {tol_m:.3f} m)")
    return ""


def check_pair_assumed(carr_rear, carr_front, length_m, *, min_m=0.4, max_m=1.2, require_fixed=True):
    """TEMPORARY check while the antenna frames are not measured ('' = usable, otherwise the reason).

    Assumes both antennas sit on the vehicle's centre line, rear -> front along +x (baseline yaw 0 in base_link),
    with an unknown distance in [min_m, max_m]. Only the distance window replaces the frame-length integrity
    check, so a wrong RTK fix is caught only if it moves the baseline out of that window.
    """
    if require_fixed and (carr_rear != 2 or carr_front != 2):
        names = {0: "none", 1: "float", 2: "fixed"}
        return (f"RTK not fixed on both receivers (rear {names.get(carr_rear, carr_rear)}, "
                f"front {names.get(carr_front, carr_front)})")
    if not min_m <= length_m <= max_m:
        return (f"baseline {length_m:.3f} m outside the assumed {min_m:.2f}-{max_m:.2f} m "
                f"(temporary frames: antennas on the centre line along x)")
    return ""
