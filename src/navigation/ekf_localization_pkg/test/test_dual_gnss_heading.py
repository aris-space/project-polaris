"""Unit tests of the dual-antenna heading math (dual_gnss_heading_math; no ROS needed)."""

import math

import pytest

from ekf_localization_pkg import dual_gnss_heading_math as dm

LAT0, LON0, H0 = 46.4983, 9.8390, 1768.0  # St. Moritz


def offset_llh(lat, lon, east_m, north_m):
    """Point east_m / north_m away (inverse of enu_delta, good to << 1 mm over metres)."""
    lat_r = math.radians(lat)
    s = math.sin(lat_r)
    w = math.sqrt(1.0 - dm.WGS84_E2 * s * s)
    r_n = dm.WGS84_A * (1.0 - dm.WGS84_E2) / w ** 3 + H0
    r_e = (dm.WGS84_A / w + H0) * math.cos(lat_r)
    return lat + math.degrees(north_m / r_n), lon + math.degrees(east_m / r_e), H0


def antennas(yaw_vehicle_deg, rear_body=(-0.6, 0.0), front_body=(0.6, 0.0)):
    """LLH of rear / front antenna for a vehicle at (LAT0, LON0) with the given ENU yaw."""
    y = math.radians(yaw_vehicle_deg)
    out = []
    for bx, by in (rear_body, front_body):
        e = bx * math.cos(y) - by * math.sin(y)
        n = bx * math.sin(y) + by * math.cos(y)
        out.append(offset_llh(LAT0, LON0, e, n))
    return out


@pytest.mark.parametrize("yaw_deg", [0.0, 37.5, 90.0, 179.9, -179.9, -90.0, -12.3])
def test_heading_along_x(yaw_deg):
    rear, front = antennas(yaw_deg)
    length, yaw_b = dm.baseline_from_tf((-0.6, 0.0, 0.3), (0.6, 0.0, 0.3))
    yaw, sigma, meas = dm.vehicle_heading(rear, front, 0.014, 0.014, yaw_b)
    assert math.degrees(dm.wrap_pi(yaw - math.radians(yaw_deg))) == pytest.approx(0.0, abs=1e-4)
    assert meas == pytest.approx(1.2, abs=1e-4) and length == pytest.approx(1.2)
    assert sigma == pytest.approx(math.degrees(math.hypot(0.014, 0.014) / 1.2), rel=1e-3)


def test_heading_with_lateral_offset_baseline():
    # front antenna 5 cm to the left: baseline yaw ~2.4 deg must be removed
    rear_b, front_b = (-0.6, 0.0), (0.6, 0.05)
    rear, front = antennas(100.0, rear_b, front_b)
    length, yaw_b = dm.baseline_from_tf((*rear_b, 0.0), (*front_b, 0.0))
    assert math.degrees(yaw_b) == pytest.approx(math.degrees(math.atan2(0.05, 1.2)))
    yaw, _, _ = dm.vehicle_heading(rear, front, 0.01, 0.01, yaw_b)
    assert math.degrees(yaw) == pytest.approx(100.0, abs=1e-4)


def test_compass_conversion():
    assert dm.enu_to_compass_deg(0.0) == pytest.approx(90.0)          # East
    assert dm.enu_to_compass_deg(math.pi / 2) == pytest.approx(0.0)   # North
    assert dm.enu_to_compass_deg(math.pi) == pytest.approx(270.0)     # West
    assert dm.enu_to_compass_deg(-math.pi / 2) == pytest.approx(180.0)


def test_check_pair_reasons():
    assert dm.check_pair(2, 2, 1.2, 1.2) == ""
    assert "not available" in dm.check_pair(2, 2, 1.2, None)
    assert "antenna frames not set" in dm.check_pair(2, 2, 1.2, 0.0)   # blank frames
    assert "RTK not fixed" in dm.check_pair(1, 2, 1.2, 1.2)
    assert "float" in dm.check_pair(1, 2, 1.2, 1.2)
    assert "baseline mismatch" in dm.check_pair(2, 2, 1.31, 1.2)
    assert dm.check_pair(1, 1, 1.2, 1.2, require_fixed=False) == ""


def test_zero_baseline():
    yaw, sigma, length = dm.vehicle_heading((LAT0, LON0, H0), (LAT0, LON0, H0), 0.01, 0.01, 0.0)
    assert math.isnan(yaw) and length == 0.0 and math.isinf(sigma)


def test_enu_delta_antimeridian_wrap():
    e, n = dm.enu_delta(0.0, 179.99999, 0.0, 0.0, -179.99999)
    assert e == pytest.approx(2 * 1e-5 * math.pi / 180 * dm.WGS84_A, rel=1e-6) and n == pytest.approx(0.0)


@pytest.mark.parametrize("yaw_deg", [0.0, 63.0, -150.0])
@pytest.mark.parametrize("half", [0.25, 0.4, 0.5])  # antenna distance 0.5 / 0.8 / 1.0 m
def test_assumed_x_baseline(yaw_deg, half):
    # Temporary mode: frames unknown, antennas on the centre line along x -> baseline yaw 0, any length in window.
    rear, front = antennas(yaw_deg, (-half, 0.0), (half, 0.0))
    yaw, _, meas = dm.vehicle_heading(rear, front, 0.014, 0.014, 0.0)
    assert math.degrees(dm.wrap_pi(yaw - math.radians(yaw_deg))) == pytest.approx(0.0, abs=1e-4)
    assert meas == pytest.approx(2 * half, abs=1e-4)
    assert dm.check_pair_assumed(2, 2, meas) == ""


def test_check_pair_assumed_reasons():
    assert dm.check_pair_assumed(2, 2, 0.8) == ""
    assert "RTK not fixed" in dm.check_pair_assumed(1, 2, 0.8)
    assert "outside the assumed" in dm.check_pair_assumed(2, 2, 0.2)
    assert "outside the assumed" in dm.check_pair_assumed(2, 2, 1.6)
    assert dm.check_pair_assumed(1, 1, 0.8, require_fixed=False) == ""
