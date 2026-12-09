"""Tests for mpc_controller/path.py against cases with a known answer. Run: pytest test/test_path.py"""

import numpy as np
import pytest

from mpc_controller.path import ArcLengthPath, CubicSpline1D


def test_spline_reproduces_a_line():
    """Through points of a straight line every end condition gives exactly that line."""
    t = np.linspace(0, 4, 9)
    q = np.linspace(0, 4, 50)
    for end in ("not-a-knot", "natural"):
        s = CubicSpline1D.fit(t, 2.0 * t + 1.0, end)
        assert np.allclose(s(q), 2.0 * q + 1.0)
        assert np.allclose(s(q, 1), 2.0)
        assert np.allclose(s(q, 2), 0.0, atol=1e-10)


def test_not_a_knot_reproduces_a_cubic():
    """
    Not-a-knot needs no end information: through points of any cubic it gives back that cubic,
    including its curvature at the ends (natural would force y'' = 0 there). Uneven knots too.
    """
    t = np.array([0.0, 0.3, 0.5, 1.1, 1.4, 2.0, 2.2])
    f = lambda x: 0.5 * x**3 - x**2 + 2.0 * x - 1.0           # noqa: E731
    d2 = lambda x: 3.0 * x - 2.0                               # noqa: E731
    q = np.linspace(0, 2.2, 60)
    s = CubicSpline1D.fit(t, f(t))
    assert np.allclose(s(q), f(q))
    assert np.allclose(s(q, 2), d2(q))
    assert CubicSpline1D.fit(t, f(t), "natural")(0.0, 2) == pytest.approx(0.0, abs=1e-12)
    # Three points: the parabola through them.
    s3 = CubicSpline1D.fit([0.0, 1.0, 3.0], [0.0, 1.0, 9.0])
    assert np.allclose(s3(q), q**2)


def test_clamped_uses_the_given_slopes():
    t = np.linspace(0, 2, 6)
    s = CubicSpline1D.fit(t, np.sin(t), "clamped", (np.cos(0.0), np.cos(2.0)))
    assert s(0.0, 1) == pytest.approx(1.0)
    assert s(2.0, 1) == pytest.approx(np.cos(2.0))
    assert np.allclose(s(np.linspace(0, 2, 40)), np.sin(np.linspace(0, 2, 40)), atol=2e-3)


def test_straight_line():
    """Two points: length, tangent, normal (left), zero curvature."""
    path = ArcLengthPath.from_points([[0, 0], [10, 0]], v_ref=0.4)
    assert path.length == pytest.approx(10.0, abs=1e-9)
    assert np.allclose(path.tangent(3.0), [1, 0])
    assert np.allclose(path.normal(3.0), [0, 1])            # left of +x is +y
    assert path.curvature(3.0) == pytest.approx(0.0, abs=1e-9)
    assert path.v_ref(5.0) == pytest.approx(0.4)


def _arc_points(radius, angle, spacing, clockwise=False):
    """Planner points every `spacing` metres on a circular arc starting at the origin along +x."""
    sign = -1.0 if clockwise else 1.0
    a = np.linspace(0, angle, int(round(radius * angle / spacing)) + 1)
    return np.column_stack([radius * np.sin(a), sign * radius * (1 - np.cos(a))])


def test_passes_through_every_planner_point():
    """Nothing is smoothed: every planner point, including sharp corners, lies on the path."""
    pts = np.array([[0, 0], [5, 0], [5, 3], [1, 3]], dtype=float)
    path = ArcLengthPath.from_points(pts, segments="straight")
    on_path = path.position(path.theta_samples)
    for p in pts:
        assert np.min(np.linalg.norm(on_path - p, axis=1)) < 1e-12


def test_sharp_corner_stays_sharp():
    """
    A 90 deg corner without rounding: the length is the polyline length, and the corner shows up
    as a large curvature (reported, not changed). Limiting curvature is the planner's job.
    """
    path = ArcLengthPath.from_points([[0, 0], [5, 0], [5, 4]], segments="straight")
    assert path.length == pytest.approx(9.0, abs=5e-3)   # C2 overshoot of a few mm at the kink
    assert path.max_abs_curvature > 20.0                    # > 1 / (5 cm)


def test_smooth_planner_arc_keeps_its_curvature():
    """
    A planner path that is already smooth (points every 0.2 m on a quarter circle, R = 2 m):
    length pi R / 2, curvature 1/R, theta really is arc length. Clockwise gives -1/R.
    """
    R = 2.0
    path = ArcLengthPath.from_points(_arc_points(R, np.pi / 2, 0.2))
    assert path.length == pytest.approx(np.pi * R / 2, rel=1e-4)
    assert path.unit_speed_error < 1e-3
    # Not-a-knot (default) keeps the curvature right up to the ends.
    every = np.linspace(0.0, path.length, 80)
    assert np.allclose(path.curvature(every), 1 / R, rtol=0.02)
    assert path.heading(0.0) == pytest.approx(0.0, abs=1e-3)
    cw = ArcLengthPath.from_points(_arc_points(R, np.pi / 2, 0.2, clockwise=True))
    assert np.allclose(cw.curvature(every), -1 / R, rtol=0.02)


def test_end_conditions_on_a_curved_end():
    """
    Path that starts in a curve (R = 2 m, points every 0.2 m): natural forces kappa = 0 at the
    start (wrong) and settles over about 0.7 m; clamped with the true heading is exact.
    """
    pts = _arc_points(2.0, np.pi / 2, 0.2)
    natural = ArcLengthPath.from_points(pts, end="natural")
    clamped = ArcLengthPath.from_points(pts, end="clamped", end_tangents=([1, 0], [0, 1]))
    assert natural.curvature(0.0) == pytest.approx(0.0, abs=1e-6)
    assert natural.curvature(1.0) == pytest.approx(0.5, rel=0.02)
    assert clamped.curvature(0.0) == pytest.approx(0.5, rel=0.02)
    with pytest.raises(ValueError):
        ArcLengthPath.from_points(pts, end="clamped")              # tangents missing


def test_straight_sampling_of_a_curve_spikes_the_curvature():
    """Why segments="curve" exists: chords between points on an arc give spikes, not 1/R."""
    pts = _arc_points(2.0, np.pi / 2, 0.2)
    mid = np.linspace(1.0, np.pi - 1.0, 500)
    k_straight = ArcLengthPath.from_points(pts, segments="straight").curvature(mid)
    k_curve = ArcLengthPath.from_points(pts, segments="curve").curvature(mid)
    assert k_straight.max() > 3.0                           # spikes at the planner points
    assert np.allclose(k_curve, 0.5, rtol=0.02)


def test_v_ref_follows_the_planner_points():
    path = ArcLengthPath.from_points([[0, 0], [10, 0], [20, 0]], v_ref=[0.2, 0.4, 0.6], segments="straight")
    assert path.v_ref(0.0) == pytest.approx(0.2)
    assert path.v_ref(10.0) == pytest.approx(0.4, abs=1e-3)
    assert path.v_ref(15.0) == pytest.approx(0.5, abs=1e-3)


def test_projection_and_errors_on_a_line():
    path = ArcLengthPath.from_points([[0, 0], [10, 0]])
    p = np.array([4.0, 0.3])                                # 0.3 m left of the path at x = 4
    theta = path.project(p, theta_prev=3.8)
    assert theta == pytest.approx(4.0, abs=1e-9)
    e_c, e_l = path.errors(p, theta)
    assert e_c == pytest.approx(0.3)                        # + = left
    assert e_l == pytest.approx(0.0, abs=1e-9)              # projection: no lag error
    e_c, e_l = path.errors(p, 3.0)                          # theta behind the vehicle
    assert e_l == pytest.approx(1.0)                        # + = vehicle ahead of theta


def test_projection_off_the_path_in_a_curve():
    """
    Vehicle 0.5 m inside / 0.8 m outside an arc (R = 2 m): the closest point is on the radius
    through the vehicle. Newton with the curvature term converges to it within tol.
    """
    R = 2.0
    path = ArcLengthPath.from_points(_arc_points(R, np.pi / 2, 0.2))
    centre = np.array([0.0, R])
    for r, a in [(R - 0.5, 0.6), (R + 0.8, 0.9)]:            # distance from the centre, angle
        p = centre + r * np.array([np.sin(a), -np.cos(a)])
        theta = path.project(p, theta_prev=R * a - 0.4)       # coarse grid starts 0.4 m off
        assert theta == pytest.approx(R * a, abs=1e-5)
        e_c, e_l = path.errors(p, theta)
        assert e_l == pytest.approx(0.0, abs=1e-6)
        assert abs(e_c) == pytest.approx(abs(R - r), abs=1e-4)


def test_window_keeps_the_own_lane():
    """
    Lawnmower: lane 1 along +x at y = 0, lane 2 back along -x at y = 2. A vehicle at y = 1.2 is
    spatially closer to lane 2, but on lane 1 (theta about 5) the window keeps it there.
    """
    pts = [[0, 0], [10, 0], [10, 2], [0, 2]]
    path = ArcLengthPath.from_points(pts, segments="straight")
    p = np.array([5.0, 1.2])
    theta_window = path.project(p, theta_prev=5.0)
    theta_global = path.project(p)                          # whole path: picks lane 2
    assert path.position(theta_window)[1] == pytest.approx(0.0, abs=1e-6)
    assert path.position(theta_global)[1] == pytest.approx(2.0, abs=1e-6)


def test_transform_is_rigid():
    """map -> odom: positions move rigidly, theta / length / curvature / v_ref unchanged."""
    path = ArcLengthPath.from_points(_arc_points(2.0, np.pi / 2, 0.2), v_ref=0.4)
    alpha, offset = 0.3, np.array([2.0, -1.0])
    moved = path.transformed(alpha, offset)
    R = np.array([[np.cos(alpha), -np.sin(alpha)], [np.sin(alpha), np.cos(alpha)]])
    q = np.linspace(0, path.length, 37)
    assert moved.length == path.length
    assert np.allclose(moved.position(q), path.position(q) @ R.T + offset)
    assert np.allclose(moved.curvature(q), path.curvature(q))
    assert np.allclose(moved.tangent(q), path.tangent(q) @ R.T)
    assert np.allclose(moved.v_ref(q), path.v_ref(q))


def test_bad_input():
    with pytest.raises(ValueError):
        ArcLengthPath.from_points([[0, 0], [0, 0]])                 # one distinct point
    with pytest.raises(ValueError):
        ArcLengthPath.from_points([[0, 0], [5, 0], [0, 0]])         # U-turn on one point
    with pytest.raises(ValueError):
        ArcLengthPath.from_points([[0, 0], [5, 0]], segments="polygon")
