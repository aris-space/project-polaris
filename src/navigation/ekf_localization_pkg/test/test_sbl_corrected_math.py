import math

import numpy as np
import pytest

from ekf_localization_pkg.sbl_corrected_math import (
    cov_topside_to_en, en_to_latlon, navsat_covariance, rescale_about_centre, topside_to_en,
)
from ekf_localization_pkg.sbl_fusion_math import (
    BOX_SOUND_SPEED_M_S, RangeSolveConfig, solve_from_ranges, sound_speed_freshwater, topside_to_map,
)

# array ~6 m from the topside antenna (lake 10-22 layout), 1.2 m aperture, receivers 0.35 m deep
REC = np.array([[6.0, -0.6, 0.35], [6.0, 0.6, 0.35], [7.2, -0.6, 0.35], [7.2, 0.6, 0.38]])
C_TRUE = sound_speed_freshwater(4.0)       # 1421.6 m/s
SCALE = C_TRUE / BOX_SOUND_SPEED_M_S


def _ranges(p, z_loc, c_assumed):
    true = np.linalg.norm(REC - np.array([p[0], p[1], z_loc]), axis=1)
    return true * c_assumed / C_TRUE          # what a box assuming c_assumed reports


@pytest.mark.parametrize("p", [(60.0, 20.0), (-40.0, 85.0), (15.0, -30.0)])
def test_own_solve_with_scaled_ranges_is_exact(p):
    z = 3.0
    sol = solve_from_ranges(_ranges(p, z, BOX_SOUND_SPEED_M_S), [1, 1, 1, 1], REC, z, SCALE, RangeSolveConfig())
    assert sol.ok
    assert np.hypot(*(sol.xy - np.array(p))) < 0.01


@pytest.mark.parametrize("p", [(60.0, 20.0), (-40.0, 85.0), (15.0, -30.0)])
def test_rescaled_vendor_fix_is_close(p):
    z = 3.0
    # stand-in for the box: solve its (too long) ranges as they are, scale 1
    box = solve_from_ranges(_ranges(p, z, BOX_SOUND_SPEED_M_S), [1, 1, 1, 1], REC, z, 1.0, RangeSolveConfig())
    assert box.ok
    err_before = np.hypot(*(box.xy - np.array(p)))
    centre = REC[:, :2].mean(axis=0)
    rz = float(REC[:, 2].mean())
    fixed = rescale_about_centre(box.xy, z, centre, rz, z - rz, SCALE)
    err_after = np.hypot(*(fixed - np.array(p)))
    assert err_before > 1.0                    # ~3.6 % of the range uncorrected
    assert err_after < 0.05                    # noise-free: mm (estimate in the plan was 0.1-0.3 m)


def test_rescale_keeps_bearing_and_handles_centre():
    centre = np.array([6.6, 0.0])
    xy = np.array([56.6, 0.0])
    out = rescale_about_centre(xy, 0.35, centre, 0.35, 0.0, 0.9)
    assert out[1] == pytest.approx(0.0)
    assert out[0] - centre[0] == pytest.approx(45.0)
    assert np.allclose(rescale_about_centre(centre, 1.0, centre, 0.35, None, 0.9), centre)


def test_topside_frame_matches_fusion_convention():
    for heading in (0.0, 37.0, 90.0, 200.0):
        e, n = topside_to_en(12.0, -5.0, heading)
        ref = topside_to_map(12.0, -5.0, heading, (0.0, 0.0))
        assert (e, n) == pytest.approx((ref[0], ref[1]))
    assert topside_to_en(10.0, 0.0, 90.0) == pytest.approx((10.0, 0.0), abs=1e-9)   # forward = east at 90°


def test_en_to_latlon_small_offsets():
    lat0, lon0 = 47.37, 8.54
    lat, lon = en_to_latlon(0.0, 1000.0, lat0, lon0)
    assert (lat - lat0) * 111_200 == pytest.approx(1000.0, rel=2e-3)
    lat, lon = en_to_latlon(1000.0, 0.0, lat0, lon0)
    assert (lon - lon0) * 111_320 * math.cos(math.radians(lat0)) == pytest.approx(1000.0, rel=3e-3)


def test_covariance_rotation_and_navsat_layout():
    cov = np.diag([4.0, 1.0])                  # long along x (forward)
    en = cov_topside_to_en(cov, 90.0)          # forward = east
    assert en[0, 0] == pytest.approx(4.0) and en[1, 1] == pytest.approx(1.0)
    flat, known = navsat_covariance(en, 0.04)
    assert known and flat[0] == pytest.approx(4.0) and flat[4] == pytest.approx(1.0) and flat[8] == 0.04
    assert navsat_covariance(None, 0.04) == ([0.0] * 9, False)
