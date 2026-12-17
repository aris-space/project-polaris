"""Unit tests of the GNSS selector math: lever-arm conversion, UBX re-encoding, failover rule (no ROS needed)."""

import math

import pytest

from gnss_bringup_pkg import gnss_select_math as gm

LAT0, LON0, H0 = 46.4983, 9.8390, 1768.0


def q_yaw(yaw_deg, roll_deg=0.0):
    """ENU quaternion (x, y, z, w) for yaw about z, then roll about x (body)."""
    y, r = math.radians(yaw_deg) / 2, math.radians(roll_deg) / 2
    qz = (0.0, 0.0, math.sin(y), math.cos(y))
    qx = (math.sin(r), 0.0, 0.0, math.cos(r))
    # q = qz * qx
    x1, y1, z1, w1 = qz
    x2, y2, z2, w2 = qx
    return (w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2)


def enu_of(lat, lon, h):
    lat_r = math.radians(LAT0)
    s = math.sin(lat_r)
    w = math.sqrt(1 - gm.WGS84_E2 * s * s)
    r_n = gm.WGS84_A * (1 - gm.WGS84_E2) / w ** 3 + H0
    r_e = (gm.WGS84_A / w + H0) * math.cos(lat_r)
    return math.radians(lon - LON0) * r_e, math.radians(lat - LAT0) * r_n, h - H0


def test_rotate_yaw_90():
    e, n, u = gm.rotate(q_yaw(90.0), (1.0, 0.0, 0.0))  # body x points North at ENU yaw 90
    assert (e, n, u) == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)


def test_rotate_roll_moves_mast_sideways():
    e, n, u = gm.rotate(q_yaw(0.0, roll_deg=10.0), (0.0, 0.0, 1.0))  # 1 m mast, roll 10 deg (right side down)
    assert u == pytest.approx(math.cos(math.radians(10)), abs=1e-12)
    assert n == pytest.approx(-math.sin(math.radians(10)), abs=1e-12)


@pytest.mark.parametrize("yaw", [0.0, 30.0, 135.0, -100.0])
def test_both_antennas_map_to_same_base_link(yaw):
    """The core redundancy property: rear and front fixes of the same vehicle pose give the same base_link."""
    rear_l, front_l = (-0.6, 0.0, 0.3), (0.6, 0.02, 0.3)
    q = q_yaw(yaw, roll_deg=3.0)
    base = (LAT0, LON0, H0)
    out = []
    for lever in (rear_l, front_l):
        e, n, u = gm.rotate(q, lever)
        ant = gm.shift_llh(*base, e, n, u)                       # where that antenna is
        de, dn, du = gm.antenna_to_base_shift(q, lever)
        out.append(gm.shift_llh(*ant, de, dn, du))               # back to base_link
    for p in out:
        e, n, u = enu_of(*p)
        assert math.hypot(e, n) < 1e-6 and abs(u) < 1e-6


def test_heading_error_effect_is_lever_times_angle():
    lever = (0.6, 0.0, 0.0)
    true_q, wrong_q = q_yaw(30.0), q_yaw(32.0)
    e1, n1, _ = gm.antenna_to_base_shift(true_q, lever)
    e2, n2, _ = gm.antenna_to_base_shift(wrong_q, lever)
    assert math.hypot(e1 - e2, n1 - n2) == pytest.approx(0.6 * math.radians(2.0), rel=1e-3)  # ~2.1 cm


@pytest.mark.parametrize("v", [46.4983046734, -12.3456789012, 9.83900390749, 0.00000000049, 179.9999999999])
def test_encode_hp_deg_roundtrip(v):
    a, b = gm.encode_hp_deg(v)
    assert -50 <= b <= 50
    assert a * 1e-7 + b * 1e-9 == pytest.approx(v, abs=6e-10)


@pytest.mark.parametrize("v", [1768.12345, -3.00049, 0.0, 520.99996])
def test_encode_hp_mm_roundtrip(v):
    a, b = gm.encode_hp_mm(v)
    assert -5 <= b <= 5
    assert a * 1e-3 + b * 1e-4 == pytest.approx(v, abs=6e-5)


INF = math.inf


def test_failover_rear_silent_switch_and_return():
    f = gm.Failover(fail_timeout_s=1.0, rtk_switch_s=2.0, return_s=10.0)
    t = 0.0
    assert not f.update(t, 0.2, 0.2, 2, 2) and f.active == "rear"
    assert not f.update(t := 1.0, 0.9, 0.2, 2, 2)          # 0.9 s: still within the timeout
    assert f.update(t := 1.2, 1.1, 0.2, 2, 2) and f.active == "front" and "silent" in f.reason
    # rear back and fixed: must stay healthy for 10 s before switching back
    assert not f.update(t := 2.0, 0.1, 0.1, 2, 2)
    assert not f.update(t := 11.9, 0.1, 0.1, 2, 2)
    assert f.update(t := 12.1, 0.1, 0.1, 2, 2) and f.active == "rear" and f.switches == 2


def test_failover_return_timer_restarts_on_bad_rear():
    f = gm.Failover()
    f.update(0.0, 5.0, 0.1, None, 2)                        # rear never there -> front
    assert f.active == "front"
    f.update(1.0, 0.1, 0.1, 2, 2)                           # rear good from t = 1
    f.update(6.0, 0.1, 0.1, 1, 2)                           # rear FLOAT at t = 6 -> timer reset
    assert not f.update(12.0, 0.1, 0.1, 2, 2)               # good again since 12
    assert not f.update(21.9, 0.1, 0.1, 2, 2)
    assert f.update(22.1, 0.1, 0.1, 2, 2) and f.active == "rear"


def test_failover_rtk_loss_needs_hold_time():
    f = gm.Failover(rtk_switch_s=2.0)
    assert not f.update(0.0, 0.1, 0.1, 1, 2)                # rear FLOAT, front FIXED: start the timer
    assert not f.update(1.5, 0.1, 0.1, 2, 2)                # rear FIXED again -> timer reset
    assert not f.update(2.5, 0.1, 0.1, 1, 2)
    assert not f.update(4.4, 0.1, 0.1, 1, 2)
    assert f.update(4.6, 0.1, 0.1, 1, 2) and f.active == "front" and "RTK" in f.reason


def test_failover_no_switch_when_both_bad_or_front_silent():
    f = gm.Failover()
    assert not f.update(0.0, 0.1, 0.1, 1, 1)                # both FLOAT: stay on rear
    assert not f.update(5.0, 0.1, 0.1, 1, 1)
    assert not f.update(6.0, 3.0, 3.0, None, None)          # both silent: stay
    assert not f.update(7.0, 0.1, INF, 0, None)             # front never there: stay
    assert f.active == "rear" and f.switches == 0


def test_failover_front_silent_returns_at_once():
    f = gm.Failover()
    f.update(0.0, 2.0, 0.1, None, 2)
    assert f.active == "front"
    assert f.update(1.0, 0.1, 1.5, 1, 2) and f.active == "rear" and "front silent" in f.reason
