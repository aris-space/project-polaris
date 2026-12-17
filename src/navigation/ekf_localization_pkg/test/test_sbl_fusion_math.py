"""Unit tests for the ROS-free SBL fusion maths (run: python -m pytest test/test_sbl_fusion_math.py)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ekf_localization_pkg.sbl_fusion_math import (  # noqa: E402
    BOX_SOUND_SPEED_M_S, Candidate, ConsistencyConfig, ConsistencyWindow, DEAD_RECKONING, HygieneConfig,
    ModeConfig, OdomBuffer, PolarErrorModel, SUBMERGED_SBL, SURFACE_GNSS, SourceSelector, apply_similarity,
    correct_horizontal_range, fix_measurement, fit_similarity,
    hygiene_reason, lever_arm_map_xy, mahalanobis2, polar_about, polar_pseudo_measurement,
    sound_speed_freshwater, topside_to_map, wrap_angle,
)

TOP = np.array([10.0, -5.0])


def test_topside_to_map_heading_conventions():
    # heading 0 (north): forward = +N, right = +E
    assert np.allclose(topside_to_map(1, 0, 0.0, [0, 0]), [0, 1])
    assert np.allclose(topside_to_map(0, 1, 0.0, [0, 0]), [1, 0])
    # heading 90 (east): forward = +E, right = -N (south)
    assert np.allclose(topside_to_map(1, 0, 90.0, [0, 0]), [1, 0])
    assert np.allclose(topside_to_map(0, 1, 90.0, [0, 0]), [0, -1])
    assert np.allclose(topside_to_map(2, 0, 0.0, TOP), TOP + [0, 2])


def test_polar_cov_is_rotated():
    m = PolarErrorModel(a_rho=0.2, b_rho=0.0, a_t=0.0, sigma_theta=0.1)
    c = m.cov(50.0, 0.0)  # point due east: radial = x
    assert c[0, 0] == pytest.approx(0.04)
    assert c[1, 1] == pytest.approx(25.0)
    c = m.cov(50.0, math.pi / 2)  # due north: radial = y
    assert c[1, 1] == pytest.approx(0.04)
    assert c[0, 0] == pytest.approx(25.0)


def test_polar_pseudo_measurement_removes_arc_bias():
    m = PolarErrorModel(a_rho=0.1, b_rho=0.0, a_t=0.0, sigma_theta=0.2)
    rho = 200.0
    true = TOP + [rho, 0.0]
    # a fix with exact range but 0.2 rad bearing error lies on the arc, inside the tangent line
    fix = TOP + rho * np.array([math.cos(0.2), math.sin(0.2)])
    z1, _ = fix_measurement(fix, TOP, m)
    z2, r2 = polar_pseudo_measurement(fix, true, TOP, m)
    # variant 1: radial (x) component short by rho (1 - cos 0.2) ~ 4 m
    assert true[0] - z1[0] == pytest.approx(rho * (1 - math.cos(0.2)), rel=1e-6)
    # variant 2 at the true prior: no radial error, tangential error rho * 0.2
    assert z2[0] == pytest.approx(true[0])
    assert z2[1] - true[1] == pytest.approx(rho * 0.2)
    assert r2[0, 0] == pytest.approx(0.01)


def test_polar_pseudo_equals_ekf_range_bearing_update():
    """Position update with (z', R') must equal the EKF update with h = [rho, theta]."""
    m = PolarErrorModel(a_rho=0.3, b_rho=0.0, a_t=0.0, sigma_theta=0.05)
    prior = TOP + np.array([60.0, 25.0])
    P = np.diag([9.0, 4.0])
    fix = TOP + np.array([63.0, 20.0])
    z, R = polar_pseudo_measurement(fix, prior, TOP, m)
    K = P @ np.linalg.inv(P + R)
    x_pos = prior + K @ (z - prior)
    rho_p, th_p = polar_about(prior, TOP)
    rho_f, th_f = polar_about(fix, TOP)
    H = np.array([[math.cos(th_p), math.sin(th_p)], [-math.sin(th_p) / rho_p, math.cos(th_p) / rho_p]])
    Rp = np.diag([0.3 ** 2, 0.05 ** 2])
    y = np.array([rho_f - rho_p, wrap_angle(th_f - th_p)])
    Kp = P @ H.T @ np.linalg.inv(H @ P @ H.T + Rp)
    x_rb = prior + Kp @ y
    assert np.allclose(x_pos, x_rb, atol=1e-9)


def test_sound_speed_and_range_correction():
    c0 = sound_speed_freshwater(0.0)
    assert c0 == pytest.approx(1402.4, abs=0.2)
    assert sound_speed_freshwater(4.0) == pytest.approx(1421.6, abs=0.3)
    scale = c0 / BOX_SOUND_SPEED_M_S
    assert scale == pytest.approx(0.951, abs=0.001)
    # no depth: horizontal scales directly
    assert correct_horizontal_range(200.0, 0.0, None, scale) == pytest.approx(200.0 * scale)
    # own depth replaces the box depth
    h = correct_horizontal_range(30.0, 4.0, 2.0, 1.0)
    assert h == pytest.approx(math.sqrt(30.0 ** 2 + 4.0 ** 2 - 2.0 ** 2))


def test_lever_arm_rotation():
    lever = [-0.614, 0.0, 0.197]
    assert np.allclose(lever_arm_map_xy(lever, 0.0), [-0.614, 0.0])           # facing east
    assert np.allclose(lever_arm_map_xy(lever, math.pi / 2), [0.0, -0.614])   # facing north
    # pitch nose-down moves the (up) z offset forward a little
    v = lever_arm_map_xy(lever, 0.0, pitch=math.radians(10))
    assert v[0] == pytest.approx(-0.614 * math.cos(math.radians(10)) + 0.197 * math.sin(math.radians(10)))


def test_hygiene():
    cfg = HygieneConfig()
    ok = dict(position_valid=True, receiver_valid=[1, 1, 1, 1], receiver_distance=[10, 10, 10, 10], std=0.8,
              rho_h=10.0, frozen=False, cfg=cfg)
    assert hygiene_reason(**ok) is None
    assert hygiene_reason(**{**ok, "position_valid": False}) == "invalid"
    assert hygiene_reason(**{**ok, "receiver_valid": [1, 1, 1, 0]}) == "receivers<4"
    assert hygiene_reason(**{**ok, "receiver_distance": [10, -1.0, 10, 10]}) == "receivers<4"
    assert hygiene_reason(**{**ok, "std": 5.0}) == "std"
    assert hygiene_reason(**{**ok, "rho_h": 1.0}) == "near_field"
    assert hygiene_reason(**{**ok, "frozen": True}) == "frozen"


def test_odom_buffer_interpolation():
    b = OdomBuffer()
    b.add(0.0, 0.0, 0.0)
    b.add(1.0, 1.0, 2.0)
    assert np.allclose(b.at(0.5), [0.5, 1.0])
    assert np.allclose(b.displacement(0.0, 1.0), [1.0, 2.0])
    assert b.at(-1.0) is None


def _cand(t, p, cov, odom):
    return Candidate(t=t, p=np.asarray(p, float), cov=cov, odom=np.asarray(odom, float))


def test_window_locks_rejects_outlier_and_relocks():
    rng = np.random.default_rng(0)
    cfg = ConsistencyConfig(min_lock=5, relock_n=6, gate=3.0)
    w = ConsistencyWindow(cfg)
    cov = np.diag([1.0, 1.0])
    t = 0.0
    # vehicle moves +0.5 m/s east; odom knows the motion; SBL fixes are truth + 1 m noise
    decisions = []
    for k in range(10):
        t = float(k)
        truth = np.array([0.5 * t, 0.0])
        odom = truth.copy()
        fix = truth + rng.normal(0, 0.7, 2)
        decisions.append(w.evaluate(_cand(t, fix, cov, odom), odom))
    assert any(d.reason == "lock" for d in decisions)
    assert w.locked
    # one gross outlier is rejected
    t = 10.0
    odom = np.array([5.0, 0.0])
    d = w.evaluate(_cand(t, odom + [20.0, 0.0], cov, odom), odom)
    assert not d.accepted and d.reason == "inconsistent"
    # a persistent 15 m shift (e.g. the earlier lock was wrong) -> relock after relock_n consistent fixes
    reasons = []
    for k in range(11, 11 + cfg.relock_n):
        t = float(k)
        odom = np.array([0.5 * t, 0.0])
        reasons.append(w.evaluate(_cand(t, odom + [15.0, 0.0] + rng.normal(0, 0.3, 2), cov, odom), odom).reason)
    assert reasons[-1] == "relock"


def test_window_huber_downweights_moderate_residual():
    cfg = ConsistencyConfig(min_lock=3, gate=4.0, huber_k=2.0)
    w = ConsistencyWindow(cfg)
    cov = np.eye(2)
    for k in range(3):
        w.evaluate(_cand(float(k), [0.0, 0.0], cov, [0.0, 0.0]), np.zeros(2))
    assert w.locked
    d = w.evaluate(_cand(3.0, [3.0, 0.0], cov, [0.0, 0.0]), np.zeros(2))
    assert d.accepted and d.reason == "downweighted" and d.inflation > 1.0


def test_source_selector_gnss_priority_no_depth_gate():
    s = SourceSelector(ModeConfig(gnss_fresh_s=2.0, gnss_absent_s=3.0))   # depth guard off (default)
    s.gnss_seen(0.0)
    assert s.update(1.0, 0.1) == SURFACE_GNSS
    assert s.update(2.5, 0.1) == DEAD_RECKONING      # GNSS gone, but not long enough
    assert s.update(3.5, 0.1) == SUBMERGED_SBL       # no depth gate: SBL also right under the ice / at the surface
    s.gnss_seen(6.5)
    assert s.update(7.0, 1.0) == SURFACE_GNSS        # GNSS always wins, at any depth (clear ice)


def test_source_selector_optional_depth_guard():
    s = SourceSelector(ModeConfig(gnss_fresh_s=2.0, gnss_absent_s=3.0, sbl_min_depth_m=0.5, depth_hysteresis_m=0.2))
    s.gnss_seen(0.0)
    assert s.update(3.5, 0.2) == DEAD_RECKONING
    assert s.update(4.0, 0.6) == SUBMERGED_SBL
    assert s.update(4.5, 0.4) == SUBMERGED_SBL       # inside the hysteresis band
    assert s.update(5.0, 0.2) == DEAD_RECKONING


def _gate():
    from ekf_localization_pkg.sbl_fusion_math import GnssQualityConfig, GnssQualityGate
    return GnssQualityGate(GnssQualityConfig(h_acc_max_m=1.5, good_streak=3))


def test_gnss_gate_needs_streak_and_same_epoch_accuracy():
    g = _gate()
    odom = np.zeros(2)
    for k in range(3):
        t = float(k)
        g.add_hp(t, 0.8)
        g.add_pvt(t, True)
        good = g.evaluate(t, np.array([0.1 * k, 0.0]), 0, odom + [0.1 * k, 0.0])
    assert good                                      # third consistent fix with h_acc 0.8 m -> good
    assert not g.evaluate(10.0, np.array([0.0, 0.0]), 0, odom)    # no same-epoch h_acc -> not good
    g.add_hp(11.0, 3.0)
    assert not g.evaluate(11.0, np.array([0.0, 0.0]), 0, odom)    # h_acc too large


def test_gnss_gate_rejects_a_jump_that_claims_good_accuracy():
    g = _gate()
    for k in range(4):
        t = float(k)
        g.add_hp(t, 0.3)
        g.add_pvt(t, True)
        g.evaluate(t, np.array([0.5 * k, 0.0]), 0, np.array([0.5 * k, 0.0]))
    g.add_hp(4.0, 0.05)                              # claims 5 cm, but is 30 m off the dead-reckoned position
    g.add_pvt(4.0, True)
    assert not g.evaluate(4.0, np.array([32.0, 0.0]), 0, np.array([2.0, 0.0]))
    assert g.last_reason == "jump"
    g.add_hp(5.0, 0.3)
    g.add_pvt(5.0, False)                            # fix not ok in the same epoch
    assert not g.evaluate(5.0, np.array([2.5, 0.0]), 0, np.array([2.5, 0.0]))


def test_fit_similarity_recovers_rotation_and_scale():
    rng = np.random.default_rng(1)
    gnss = rng.uniform(-30, 30, (40, 2))
    delta, s = math.radians(-12.0), 1.03
    sbl = (np.linalg.inv(s * np.array([[math.cos(delta), -math.sin(delta)],
                                        [math.sin(delta), math.cos(delta)]])) @ gnss.T).T
    sbl += rng.normal(0, 0.05, sbl.shape)
    f = fit_similarity(sbl, gnss)
    assert f.rotation_rad == pytest.approx(delta, abs=0.005)
    assert f.scale == pytest.approx(s, abs=0.005)
    assert f.rms_after < 0.2 < f.rms_before
    back = apply_similarity(TOP + sbl[0], TOP, f.rotation_rad, f.scale)
    assert np.allclose(back, TOP + gnss[0], atol=0.3)


def test_fit_similarity_with_shift_round_trip():
    rng = np.random.default_rng(2)
    gnss = rng.uniform(-20, 20, (60, 2))
    w = 0.95 * np.exp(1j * math.radians(-10.0))
    shift = np.array([-3.2, -1.7])
    # sbl such that gnss = w * sbl + shift  (relative to the topside)
    g = gnss[:, 0] + 1j * gnss[:, 1]
    s = (g - (shift[0] + 1j * shift[1])) / w
    sbl = np.column_stack([s.real, s.imag]) + rng.normal(0, 0.05, (60, 2))
    f = fit_similarity(sbl, gnss, with_scale=True, with_translation=True)
    assert f.rotation_rad == pytest.approx(math.radians(-10.0), abs=0.01)
    assert f.scale == pytest.approx(0.95, abs=0.01)
    assert np.allclose(f.translation, shift, atol=0.1)
    back = apply_similarity(TOP + sbl[3], TOP, f.rotation_rad, f.scale, f.translation)
    assert np.allclose(back, TOP + gnss[3], atol=0.2)


def test_mahalanobis():
    assert mahalanobis2(np.array([2.0, 0.0]), np.diag([4.0, 1.0])) == pytest.approx(1.0)


# ---------------- own range solve ----------------
from ekf_localization_pkg.sbl_fusion_math import RangeSolveConfig, solve_from_ranges, polar_sigmas_from_cov  # noqa: E402

# sim T-array in a topside frame (x fwd, y right, z down); crossbar = receivers 0, 2, 3 (collinear), stem = 1
REC = np.array([[0.478, 0.093, 0.35], [-0.093, 0.478, 0.35], [-0.478, -0.093, 0.35], [0.0, 0.0, 0.35]])


def _ranges(xy, z, rec=REC):
    return np.linalg.norm(np.column_stack([xy[0] - rec[:, 0], xy[1] - rec[:, 1], z - rec[:, 2]]), axis=1)


def test_range_solve_clean_and_scaled():
    cfg = RangeSolveConfig()
    p = np.array([30.0, -12.0])
    r = _ranges(p, 3.0)
    s = solve_from_ranges(r, [1, 1, 1, 1], REC, 3.0, 1.0, cfg)
    assert s.ok and np.allclose(s.xy, p, atol=1e-3)
    # box ranges computed with 1475 m/s in 1420 m/s water: scaling the RANGES recovers the exact position
    k = 1475.0 / 1420.0
    s = solve_from_ranges(r * k, [1, 1, 1, 1], REC, 3.0, 1.0 / k, cfg)
    assert s.ok and np.allclose(s.xy, p, atol=1e-3)
    sr, st = polar_sigmas_from_cov(s.xy, s.cov)
    assert st > 5 * sr          # short baseline: sideways much worse than range


def test_range_solve_down_weights_one_bad_range():
    cfg = RangeSolveConfig(sigma_a=0.05, sigma_b=0.0, min_inliers=3)
    p = np.array([8.0, 5.0])
    r = _ranges(p, 2.0)
    r[2] += 1.5                                  # one long range on a CROSSBAR receiver (reflection), ~30 sigma
    s = solve_from_ranges(r, [1, 1, 1, 1], REC, 2.0, 1.0, cfg)
    assert s.ok and s.weights[2] < 0.1 and np.hypot(*(s.xy - p)) < 0.3


def test_range_solve_bad_stem_range_is_not_trusted():
    # a bad STEM range leaves the three collinear crossbar receivers: the position cannot be identified
    # (mirror) -> the solve must not return a confident wrong fix
    cfg = RangeSolveConfig(sigma_a=0.05, sigma_b=0.0, min_inliers=3)
    p = np.array([8.0, 5.0])
    r = _ranges(p, 2.0)
    r[1] += 1.5
    s = solve_from_ranges(r, [1, 1, 1, 1], REC, 2.0, 1.0, cfg)
    assert (not s.ok) or np.hypot(*(s.xy - p)) < 0.5


def test_range_solve_rejects_mirror_and_too_few():
    cfg = RangeSolveConfig(min_inliers=3)
    p = np.array([10.0, 6.0])
    r = _ranges(p, 2.0)
    # stem receiver missing -> the three crossbar receivers are collinear -> mirror solutions fit equally
    s = solve_from_ranges(r, [1, 0, 1, 1], REC, 2.0, 1.0, cfg)
    assert not s.ok and s.reason in ("ambiguous", "collinear_inliers")
    s = solve_from_ranges(r, [1, 0, 1, 1], REC, 2.0, 1.0, RangeSolveConfig())   # default needs 4
    assert not s.ok and s.reason.startswith("valid<")


def test_topside_cov_to_map_matches_point_mapping():
    from ekf_localization_pkg.sbl_fusion_math import topside_cov_to_map
    rng = np.random.default_rng(5)
    cov = np.array([[0.04, 0.0], [0.0, 9.0]])          # narrow forward, wide right (topside frame)
    for hd in (0.0, 90.0, 259.0):
        pts = rng.multivariate_normal([0, 0], cov, 20000)
        mapped = np.array([topside_to_map(p[0], p[1], hd, [0, 0]) for p in pts])
        assert np.allclose(np.cov(mapped.T), topside_cov_to_map(cov, hd), atol=0.15)
