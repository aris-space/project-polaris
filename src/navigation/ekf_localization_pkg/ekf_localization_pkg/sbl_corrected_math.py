"""ROS-free maths of sbl_corrected_fix (tests: test/test_sbl_corrected_math.py)."""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import numpy as np

from ekf_localization_pkg.sbl_fusion_math import correct_horizontal_range

_A = 6378137.0                 # WGS84
_E2 = 6.69437999014e-3


def rescale_about_centre(xy: Sequence[float], z_box_down: float, centre: Sequence[float], receiver_z: float,
                         dz_own: Optional[float], scale: float) -> np.ndarray:
    """Vendor fix (topside frame) with its horizontal distance from the RECEIVER-ARRAY CENTRE corrected.

    The box solved with 1475 m/s; every range is too long by 1/scale (scale = c / 1475). The slant distance from the
    array centre is scaled and the horizontal part recovered with our own vertical offset (``dz_own`` = locator
    depth - receiver depth, None -> the box's z), bearing about the centre kept. Exact only for receivers in one
    point; noise-free test with a 1.2 m array 6 m from the antenna: mm (scaling about the antenna instead: ~0.25 m).
    """
    p = np.asarray(xy, dtype=float)
    c = np.asarray(centre, dtype=float)
    d = p - c
    rho = float(np.hypot(*d))
    if rho < 1e-6:
        return p.copy()
    rho_c = correct_horizontal_range(rho, float(z_box_down) - float(receiver_z), dz_own, float(scale))
    return c + d * (rho_c / rho)


def topside_to_en(x_fwd: float, y_right: float, heading_deg: float) -> Tuple[float, float]:
    """Topside frame (x forward, y right) -> (east, north) offset; heading clockwise from north (Water Linked)."""
    h = math.radians(heading_deg)
    north = x_fwd * math.cos(h) - y_right * math.sin(h)
    east = x_fwd * math.sin(h) + y_right * math.cos(h)
    return east, north


def en_to_latlon(east: float, north: float, lat0: float, lon0: float) -> Tuple[float, float]:
    """Small offset (< a few km) east / north [m] from (lat0, lon0) -> (lat, lon) [deg], WGS84 local radii."""
    phi = math.radians(lat0)
    s = math.sin(phi)
    w = math.sqrt(1.0 - _E2 * s * s)
    r_n = _A / w                               # prime vertical
    r_m = _A * (1.0 - _E2) / (w ** 3)          # meridian
    return lat0 + math.degrees(north / r_m), lon0 + math.degrees(east / (r_n * math.cos(phi)))


def cov_topside_to_en(cov: np.ndarray, heading_deg: float) -> np.ndarray:
    """2x2 covariance topside (x fwd, y right) -> (east, north), same rotation as topside_to_en."""
    h = math.radians(heading_deg)
    m = np.array([[math.sin(h), math.cos(h)], [math.cos(h), -math.sin(h)]])
    return m @ np.asarray(cov, dtype=float) @ m.T


def navsat_covariance(cov_en: Optional[np.ndarray], var_up: float) -> Tuple[list, bool]:
    """Row-major 3x3 ENU covariance for NavSatFix (east, north, up); (list, known)."""
    out = [0.0] * 9
    if cov_en is None:
        return out, False
    out[0], out[1], out[3], out[4] = float(cov_en[0, 0]), float(cov_en[0, 1]), float(cov_en[1, 0]), float(cov_en[1, 1])
    out[8] = float(var_up)
    return out, True
