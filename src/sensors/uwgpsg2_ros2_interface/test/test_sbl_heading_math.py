"""Unit tests for the ROS-free SBL heading math (run: pytest, or python this file)."""

import math
import os
import sys

import numpy as np

# Import the ROS-free module directly (no rclpy needed).
sys.path.insert(
    0,
    os.path.join(os.path.dirname(__file__), "..", "uwgpsg2_ros2_interface"),
)
import sbl_heading_math as m  # noqa: E402


def _close(a, b, tol=1e-6):
    return abs(m.norm180(a - b)) <= tol


def test_norm():
    assert m.norm360(370.0) == 10.0
    assert m.norm360(-10.0) == 350.0
    assert m.norm180(190.0) == -170.0
    assert m.norm180(-190.0) == 170.0
    assert m.norm180(180.0) == 180.0


def test_enu_to_compass():
    assert _close(m.enu_yaw_to_compass_deg(0.0), 90.0)            # East -> 90
    assert _close(m.enu_yaw_to_compass_deg(math.pi / 2), 0.0)     # North -> 0
    assert _close(m.enu_yaw_to_compass_deg(-math.pi / 2), 180.0)  # South -> 180
    assert _close(m.enu_yaw_to_compass_deg(math.pi), 270.0)       # West -> 270


def test_yaw_from_quat():
    for a in (0.0, 0.5, 1.2, -2.0, math.pi):
        q = (0.0, 0.0, math.sin(a / 2), math.cos(a / 2))
        assert abs(m.norm180(math.degrees(m.yaw_enu_from_quat(*q)) - math.degrees(a))) < 1e-6


def _line(gamma_deg, n=40, length=4.0, noise=0.0, seed=0):
    """Points (forward,right) along CW-from-forward direction gamma, start at origin."""
    rng = np.random.default_rng(seed)
    v = np.array([math.cos(math.radians(gamma_deg)), math.sin(math.radians(gamma_deg))])
    t = np.linspace(0, length, n)
    pts = np.outer(t, v)
    if noise:
        pts = pts + rng.normal(0, noise, pts.shape)
    return pts


def test_fit_course_axes():
    g, length, ratio = m.fit_course(_line(0.0))     # along forward
    assert _close(g, 0.0, 1e-6) and length > 3.9 and ratio < 1e-6
    g, _, _ = m.fit_course(_line(90.0))             # along right
    assert _close(g, 90.0, 1e-6)


def test_fit_course_disambiguation():
    # points going in -forward direction should read as 180, not 0
    pts = _line(0.0)[::-1] * np.array([1.0, 1.0])  # reverse order -> displacement points -forward
    pts = pts[::-1]  # keep order but flip sign
    pts = -_line(0.0)
    g, _, _ = m.fit_course(pts)
    assert _close(g, 180.0, 1e-6)


def test_fit_course_noisy_straightness():
    g, length, ratio = m.fit_course(_line(33.0, noise=0.02, seed=1))
    assert _close(g, 33.0, 3.0)   # within a few deg under small noise
    assert ratio < 0.15           # still counts as straight


def test_end_to_end_scenarios():
    # (true_course, gamma_body) -> expected corrected topside heading
    cases = [
        (90.0, 90.0, 0.0),      # forward points North, drive East
        (0.0, 270.0, 90.0),     # forward points East, drive North
        (45.0, 15.0, 30.0),     # forward at 30, travel 15 CW of forward
        (10.0, 350.0, 20.0),    # wrap-around
    ]
    for true_c, gamma, expected in cases:
        assert _close(m.corrected_heading(true_c, gamma), expected, 1e-6)


def test_full_pipeline():
    # Build a straight leg in the body frame for a topside whose Forward truly points at 30 deg,
    # while the vehicle travels true course 45 deg -> gamma must be 15, corrected must be 30.
    pts = _line(15.0, noise=0.01, seed=2)
    gamma, _, _ = m.fit_course(pts)
    corrected = m.corrected_heading(45.0, gamma)
    assert _close(corrected, 30.0, 2.0)



# --- crab correction (2026-12-02) ---------------------------------------------------------------------------

def _q_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


# DVL mounting from dvl_a50_pkg launch_dvl.launch.py: base_link -> DVL frame, roll pi, yaw -pi/4, 0.7216 m ahead
DVL_Q = _q_rpy(math.pi, 0.0, -math.pi / 4)
DVL_R = (0.7216, -0.000243, -0.075)


def test_dvl_mounting_matches_known_formula():
    """forward = (x - y)/sqrt2, left = -(x + y)/sqrt2 (checked against RTK on earlier bags)."""
    for vs in ((0.3, -0.1, 0.02), (-0.2, 0.25, 0.0), (0.0, 0.4, -0.1)):
        fwd, left = m.dvl_body_velocity(vs, DVL_Q, DVL_R, 0.0)
        assert abs(fwd - (vs[0] - vs[1]) / math.sqrt(2)) < 1e-12
        assert abs(left + (vs[0] + vs[1]) / math.sqrt(2)) < 1e-12


def test_dvl_lever_arm_sway_removed():
    # vehicle turning on the spot at 0.2 rad/s: the DVL 0.72 m ahead moves sideways, the body does not
    w = 0.2
    v_dvl_base = (-w * DVL_R[1], w * DVL_R[0], 0.0)            # w x r
    # express in the sensor frame (inverse rotation = conjugate quaternion)
    qx, qy, qz, qw = DVL_Q
    v_sensor = m.rotate_vec((-qx, -qy, -qz, qw), v_dvl_base)
    fwd, left = m.dvl_body_velocity(v_sensor, DVL_Q, DVL_R, w)
    assert abs(fwd) < 1e-9 and abs(left) < 1e-9


def test_crab_and_course():
    # heading North, drifting left (west) at 0.05 m/s while 0.5 m/s forward -> course slightly west of North
    crab = m.crab_ccw_deg(0.5, 0.05)
    assert abs(crab - math.degrees(math.atan2(0.05, 0.5))) < 1e-12 and crab > 0
    course = m.course_from_heading(0.0, crab)
    assert abs(m.norm180(course) + crab) < 1e-9
    # heading 90 (East), drifting right -> course > 90
    assert m.course_from_heading(90.0, m.crab_ccw_deg(0.4, -0.04)) > 90.0
    # no drift -> course = heading
    assert m.course_from_heading(123.4, m.crab_ccw_deg(0.4, 0.0)) == 123.4



def test_circular_std_constant_angles_no_crash():
    """Identical angles: R can round above 1 -> must not raise (crashed the node with a constant IMU yaw)."""
    for n in range(1, 200):
        for a in (40.0, 0.0, 359.9, 123.456789):
            mean, std = m.circular_mean_std_deg([a] * n)
            assert abs(m.norm180(mean - a)) < 1e-9 and std >= 0.0 and std < 1e-5


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    for fn in fns:
        fn()
        print(f"  ok  {fn.__name__}")
    print(f"\nAll {len(fns)} tests passed.")
