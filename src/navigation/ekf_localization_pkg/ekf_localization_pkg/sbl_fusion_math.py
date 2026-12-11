"""
sbl_fusion_math — ROS-free maths of the SBL pre-filter (`sbl_position_filter`).

Everything here is plain numpy so it can be unit-tested and reused offline (bag analysis, replays).

Frames and conventions
----------------------
* map   : ENU, metres, anchored at the GNSS datum (same frame as /odometry/gps_map).
* topside frame (Water Linked): x forward, y right, z down, origin at the topside unit. Its heading
  ``topside_heading_deg`` is a compass heading (clockwise from north) of the topside x axis.
* Positions in the map are 2-D numpy arrays [east, north]. Bearings ``theta`` are mathematical angles
  in the map (counter-clockwise from east), radians.

Measurement model (why polar)
-----------------------------
A single SBL fix is accurate in distance from the topside (range) and poor in direction (short baseline):
sideways error ≈ range × angle error. The covariance is therefore built in polar form about the topside and
rotated into the map:

    Σ = R(θ) · diag(σ_ρ², σ_t²) · R(θ)ᵀ,   σ_ρ² = a_ρ² + (b_ρ ρ)²,   σ_t² = a_t² + (σ_θ ρ)²

Variant 1 ("fix") feeds the fix itself with Σ evaluated at the fix. Far out this is biased towards the topside
because a fix with a large angle error lies on the range arc, not on the straight tangent line.

Variant 2 ("polar") linearises at a prior position p̂ (the global EKF estimate, used ONLY as linearisation
point): with h(p) = [ρ(p), θ(p)], H = [e_rᵀ; e_tᵀ/ρ̂] is square and invertible, so the EKF range/bearing update
is exactly equivalent to a position pseudo-measurement

    z' = p̂ + Δρ · e_r(θ̂) + ρ̂ · Δθ · e_t(θ̂),   R' = R(θ̂) · diag(σ_ρ², ρ̂² σ_θ²) · R(θ̂)ᵀ

with Δρ = ρ_fix − ρ̂ and Δθ = wrap(θ_fix − θ̂). This keeps the good range information and removes the arc bias.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

BOX_SOUND_SPEED_M_S = 1475.0  # fixed, read-only on the Water Linked G2 (docs/SBL_API_POOL_VALIDATION.md)


# ----------------------------------------------------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------------------------------------------------
def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rot2(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def topside_to_map(x_fwd: float, y_right: float, topside_heading_deg: float,
                   topside_map: Sequence[float]) -> np.ndarray:
    """Topside-frame horizontal position (x forward, y right) -> map ENU.

    Forward unit vector of a compass heading ψ in ENU is (sin ψ, cos ψ); right is (cos ψ, -sin ψ).
    """
    psi = math.radians(topside_heading_deg)
    e = x_fwd * math.sin(psi) + y_right * math.cos(psi)
    n = x_fwd * math.cos(psi) - y_right * math.sin(psi)
    return np.array([topside_map[0] + e, topside_map[1] + n])


def polar_about(p: Sequence[float], centre: Sequence[float]) -> Tuple[float, float]:
    """(range, bearing) of map point p about centre; bearing counter-clockwise from east."""
    d = np.asarray(p, dtype=float) - np.asarray(centre, dtype=float)
    return float(math.hypot(d[0], d[1])), float(math.atan2(d[1], d[0]))


def yaw_pitch_roll_from_quat(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """ZYX Euler angles (yaw, pitch, roll) from a quaternion."""
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny, cosy)
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)
    return yaw, pitch, roll


def lever_arm_map_xy(lever_body: Sequence[float], yaw: float, pitch: float = 0.0, roll: float = 0.0) -> np.ndarray:
    """Horizontal (E, N) components of a body-frame lever arm (base_link -> sensor) rotated into ENU.

    base_link follows REP-103 (x forward, y left, z up); yaw is the ENU yaw of base_link.
    """
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    r = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    v = r @ np.asarray(lever_body, dtype=float)
    return v[:2]


def sound_speed_freshwater(temp_c: float) -> float:
    """Speed of sound in pure water at atmospheric pressure, Marczak (1997), valid 0–95 °C.

    Same formula as the thesis' ``sbl_water.sound_speed_freshwater``.
    """
    t = float(temp_c)
    return (1.402385e3 + 5.038813 * t - 5.799136e-2 * t ** 2 + 3.287156e-4 * t ** 3
            - 1.398845e-6 * t ** 4 + 2.787860e-9 * t ** 5)


def correct_horizontal_range(rho_h_box: float, z_box_down: float, dz_true: Optional[float],
                             scale: float) -> float:
    """Horizontal range after a sound-speed scale and an own depth difference.

    The box solves with 1475 m/s; all its ranges are too long by 1/scale (scale = c_true / 1475). The slant range
    from the box solution is scaled, then the horizontal part is recovered with our own vertical offset
    ``dz_true`` (locator depth − receiver depth, from the pressure sensor) when given, else with the box's z.
    """
    slant = math.hypot(rho_h_box, z_box_down) * scale
    dz = z_box_down * scale if dz_true is None else dz_true
    return math.sqrt(max(slant * slant - dz * dz, 0.0))


# ----------------------------------------------------------------------------------------------------------------
# Error model
# ----------------------------------------------------------------------------------------------------------------
@dataclass
class PolarErrorModel:
    """σ_ρ² = a_rho² + (b_rho ρ)²;  σ_t² = a_t² + (sigma_theta ρ)²  (all metres / radians, 1σ)."""
    a_rho: float = 0.5
    b_rho: float = 0.01
    a_t: float = 1.0
    sigma_theta: float = 0.10

    def sigmas(self, rho: float) -> Tuple[float, float]:
        s_r = math.sqrt(self.a_rho ** 2 + (self.b_rho * rho) ** 2)
        s_t = math.sqrt(self.a_t ** 2 + (self.sigma_theta * rho) ** 2)
        return s_r, s_t

    def cov(self, rho: float, theta: float) -> np.ndarray:
        s_r, s_t = self.sigmas(rho)
        r = rot2(theta)
        return r @ np.diag([s_r ** 2, s_t ** 2]) @ r.T


def fix_measurement(p_fix: np.ndarray, topside: np.ndarray, model: PolarErrorModel) -> Tuple[np.ndarray, np.ndarray]:
    """Variant 1: the fix itself with the rotated covariance at the fix."""
    rho, theta = polar_about(p_fix, topside)
    return np.asarray(p_fix, dtype=float).copy(), model.cov(rho, theta)


def polar_pseudo_measurement(p_fix: np.ndarray, p_prior: np.ndarray, topside: np.ndarray,
                             model: PolarErrorModel, min_prior_range: float = 1.0
                             ) -> Tuple[np.ndarray, np.ndarray]:
    """Variant 2: range/bearing update expressed as a position pseudo-measurement linearised at p_prior.

    Falls back to variant 1 when the prior is too close to the topside for a meaningful bearing.
    """
    rho_f, th_f = polar_about(p_fix, topside)
    rho_p, th_p = polar_about(p_prior, topside)
    if rho_p < min_prior_range:
        return fix_measurement(p_fix, topside, model)
    e_r = np.array([math.cos(th_p), math.sin(th_p)])
    e_t = np.array([-math.sin(th_p), math.cos(th_p)])
    d_rho = rho_f - rho_p
    d_th = wrap_angle(th_f - th_p)
    z = np.asarray(p_prior, dtype=float) + d_rho * e_r + rho_p * d_th * e_t
    return z, model.cov(rho_p, th_p)


def mahalanobis2(r: np.ndarray, cov: np.ndarray) -> float:
    return float(r @ np.linalg.solve(cov, r))


# ----------------------------------------------------------------------------------------------------------------
# Hygiene (layer 1)
# ----------------------------------------------------------------------------------------------------------------
@dataclass
class HygieneConfig:
    min_valid_receivers: int = 4
    near_field_m: float = 2.5
    std_sentinel: float = 5.0       # box reports this when it has no solution
    max_std: float = 50.0            # vendor std is unreliable; only used to drop clearly broken output


def hygiene_reason(position_valid: bool, receiver_valid: Sequence[int], receiver_distance: Sequence[float],
                   std: float, rho_h: float, frozen: bool, cfg: HygieneConfig) -> Optional[str]:
    """Return None if the raw fix passes, else a short reason string."""
    if not position_valid:
        return "invalid"
    if frozen:
        return "frozen"
    n_valid = 0
    for v, d in zip(receiver_valid, receiver_distance):
        if v and d is not None and d > 0.0:
            n_valid += 1
    if receiver_valid and n_valid < cfg.min_valid_receivers:
        return f"receivers<{cfg.min_valid_receivers}"
    if std is not None and (abs(std - cfg.std_sentinel) < 1e-6 or std > cfg.max_std or std < 0.0):
        return "std"
    if rho_h < cfg.near_field_m:
        return "near_field"
    return None


# ----------------------------------------------------------------------------------------------------------------
# Odometry buffer (local EKF positions, odom frame) for propagation
# ----------------------------------------------------------------------------------------------------------------
class OdomBuffer:
    """Time-ordered buffer of local-EKF horizontal positions; linear interpolation in time.

    The local EKF never fuses the SBL, so displacements taken from it are independent of the SBL and of the global
    EKF (no feedback). The odom and map frames share their axes (both true ENU yaw from imu_yaw_correction), so an
    odom displacement equals a map displacement.
    """

    def __init__(self, max_age_s: float = 120.0):
        self._t: Deque[float] = deque()
        self._p: Deque[np.ndarray] = deque()
        self.max_age_s = max_age_s

    def add(self, t: float, x: float, y: float) -> None:
        if self._t and t <= self._t[-1]:
            return
        self._t.append(t)
        self._p.append(np.array([x, y], dtype=float))
        while self._t and self._t[-1] - self._t[0] > self.max_age_s:
            self._t.popleft()
            self._p.popleft()

    def __len__(self) -> int:
        return len(self._t)

    def at(self, t: float) -> Optional[np.ndarray]:
        if not self._t or t < self._t[0] - 1e-9 or t > self._t[-1] + 0.5:
            return None
        if t >= self._t[-1]:
            return self._p[-1].copy()
        ts = self._t
        lo, hi = 0, len(ts) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if ts[mid] <= t:
                lo = mid
            else:
                hi = mid
        t0, t1 = ts[lo], ts[hi]
        w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        return self._p[lo] * (1.0 - w) + self._p[hi] * w

    def displacement(self, t_from: float, t_to: float) -> Optional[np.ndarray]:
        a = self.at(t_from)
        b = self.at(t_to)
        if a is None or b is None:
            return None
        return b - a


# ----------------------------------------------------------------------------------------------------------------
# Consistency window (layers 2–4): EKF-independent acceptance, robust weighting, re-acquisition
# ----------------------------------------------------------------------------------------------------------------
@dataclass
class ConsistencyConfig:
    window_s: float = 30.0          # candidates older than this are dropped
    max_candidates: int = 15
    min_lock: int = 5                # M consistent candidates needed before anything is accepted
    gate: float = 3.0                # sigma gate (in Mahalanobis distance) for acceptance
    huber_k: float = 2.0             # above this, R is inflated by (d / huber_k) (Huber weight)
    relock_n: int = 6                # this many consecutive rejected, mutually consistent fixes -> relock
    dr_drift_m_per_s: float = 0.03   # 1σ growth of DVL dead-reckoning error per second, for the window spread


@dataclass(eq=False)
class Candidate:
    t: float                 # measurement time (s)
    p: np.ndarray            # map position at measurement time (after corrections)
    cov: np.ndarray          # 2x2 rotated polar covariance at the candidate
    odom: np.ndarray         # local-odom position at measurement time


@dataclass
class Decision:
    accepted: bool
    reason: str
    distance: float = float("nan")   # Mahalanobis distance to the window centre
    inflation: float = 1.0           # factor applied to R (Huber)
    centre: Optional[np.ndarray] = None
    n_window: int = 0


def _propagate(c: Candidate, odom_now: np.ndarray) -> np.ndarray:
    return c.p + (odom_now - c.odom)


class ConsistencyWindow:
    """Decides on each fix using only other SBL fixes propagated with the local-EKF displacement."""

    def __init__(self, cfg: ConsistencyConfig):
        self.cfg = cfg
        self.accepted: Deque[Candidate] = deque()
        self.rejected: Deque[Candidate] = deque()
        self.locked = False

    def reset(self) -> None:
        self.accepted.clear()
        self.rejected.clear()
        self.locked = False

    def _prune(self, t_now: float) -> None:
        for dq in (self.accepted, self.rejected):
            while dq and t_now - dq[0].t > self.cfg.window_s:
                dq.popleft()
            while len(dq) > self.cfg.max_candidates:
                dq.popleft()

    def _cluster_distance(self, cands: Sequence[Candidate], new: Candidate, odom_now: np.ndarray
                          ) -> Tuple[float, np.ndarray]:
        pts = np.array([_propagate(c, odom_now) for c in cands])
        centre = np.median(pts, axis=0)
        age = np.mean([new.t - c.t for c in cands]) if cands else 0.0
        n = max(len(cands), 1)
        drift = (self.cfg.dr_drift_m_per_s * max(age, 0.0)) ** 2
        cov = new.cov * (1.0 + 1.0 / n) + drift * np.eye(2)
        d = math.sqrt(mahalanobis2(_propagate(new, odom_now) - centre, cov))
        return d, centre

    def _mutually_consistent(self, cands: Sequence[Candidate], odom_now: np.ndarray) -> bool:
        if len(cands) < 2:
            return False
        for c in cands:
            others = [o for o in cands if o is not c]
            d, _ = self._cluster_distance(others, c, odom_now)
            if d > self.cfg.gate:
                return False
        return True

    def evaluate(self, new: Candidate, odom_now: np.ndarray) -> Decision:
        """Classify ``new`` (all candidate positions are compared after propagation to ``odom_now``)."""
        cfg = self.cfg
        self._prune(new.t)

        if not self.locked:
            # Start-up: collect candidates until M of them agree (thesis: median of the first fixes).
            pool = list(self.rejected) + [new]
            if len(pool) >= cfg.min_lock:
                pts = np.array([_propagate(c, odom_now) for c in pool])
                centre = np.median(pts, axis=0)
                inliers = [c for c, p in zip(pool, pts)
                           if math.sqrt(mahalanobis2(p - centre, c.cov * 2.0)) <= cfg.gate]
                if len(inliers) >= cfg.min_lock and any(c is new for c in inliers):
                    self.locked = True
                    self.accepted.clear()
                    self.accepted.extend(inliers)
                    self.rejected.clear()
                    return Decision(True, "lock", 0.0, 1.0, centre, len(self.accepted))
            self.rejected.append(new)
            return Decision(False, "waiting_for_lock", n_window=len(pool))

        d, centre = self._cluster_distance(list(self.accepted), new, odom_now)
        if d <= cfg.gate:
            infl = 1.0 if d <= cfg.huber_k else d / cfg.huber_k
            self.accepted.append(new)
            self.rejected.clear()
            return Decision(True, "consistent" if infl == 1.0 else "downweighted", d, infl, centre,
                            len(self.accepted))

        # Rejected. If the recent rejections agree with each other and not with the lock, the lock was wrong
        # (or the SBL error state changed): relock onto the new cluster instead of locking out forever.
        self.rejected.append(new)
        recent = list(self.rejected)[-cfg.relock_n:]
        if len(recent) >= cfg.relock_n and self._mutually_consistent(recent, odom_now):
            self.accepted.clear()
            self.accepted.extend(recent)
            self.rejected.clear()
            return Decision(True, "relock", d, 1.0, centre, len(self.accepted))
        return Decision(False, "inconsistent", d, 1.0, centre, len(self.accepted))


# ----------------------------------------------------------------------------------------------------------------
# GNSS / SBL source logic
# ----------------------------------------------------------------------------------------------------------------
# Mode names. GNSS_PRIORITY: a good GNSS fix is recent -> the SBL is NOT fused (GNSS has strict priority).
# SBL_FUSION: no good GNSS for a while -> the SBL is fused. DEAD_RECKONING: neither.
# (The old names SURFACE_GNSS / SUBMERGED_SBL are kept as aliases.)
GNSS_PRIORITY = "GNSS_PRIORITY"
SBL_FUSION = "SBL_FUSION"
DEAD_RECKONING = "DEAD_RECKONING"
SURFACE_GNSS = GNSS_PRIORITY
SUBMERGED_SBL = SBL_FUSION


@dataclass
class ModeConfig:
    gnss_fresh_s: float = 2.0       # GNSS counts as active while its last GOOD fix is younger than this
    gnss_absent_s: float = 3.0      # the SBL may be fused only after GNSS has been absent this long
    sbl_min_depth_m: float = 0.0    # optional depth guard (base_link, positive down); 0 = off. Gleb 2026-11-25: a
                                    # fixed 0.5 m is wrong (under ice the vehicle is at ~0.5 m; open water may work
                                    # shallower) -> off by default, a calibration item for the March site.
    depth_hysteresis_m: float = 0.2  # leave SBL fusion only above sbl_min_depth_m - hysteresis


class SourceSelector:
    """GNSS has strict priority; the SBL is fused only when no good GNSS has been seen for ``gnss_absent_s``.

    "Good GNSS" is decided outside (GnssQualityGate / the watchdog's /gps/validated). Depth is only an optional guard
    (``sbl_min_depth_m``), not the switch: under clear ice GNSS may still work, and the vehicle under ice is shallow.
    """

    def __init__(self, cfg: ModeConfig):
        self.cfg = cfg
        self.mode = DEAD_RECKONING
        self.last_gnss_t: Optional[float] = None

    def gnss_seen(self, t: float) -> None:
        if self.last_gnss_t is None or t > self.last_gnss_t:
            self.last_gnss_t = t

    def update(self, t: float, depth_m: Optional[float]) -> str:
        cfg = self.cfg
        gnss_age = float("inf") if self.last_gnss_t is None else t - self.last_gnss_t
        if gnss_age <= cfg.gnss_fresh_s:
            self.mode = GNSS_PRIORITY
            return self.mode
        if gnss_age < cfg.gnss_absent_s:
            self.mode = DEAD_RECKONING
            return self.mode
        if cfg.sbl_min_depth_m <= 0.0:
            self.mode = SBL_FUSION
            return self.mode
        if depth_m is None:
            self.mode = DEAD_RECKONING
        elif self.mode == SBL_FUSION:
            if depth_m < cfg.sbl_min_depth_m - cfg.depth_hysteresis_m:
                self.mode = DEAD_RECKONING
        elif depth_m >= cfg.sbl_min_depth_m:
            self.mode = SBL_FUSION
        else:
            self.mode = DEAD_RECKONING
        return self.mode


@dataclass
class GnssQualityConfig:
    h_acc_max_m: float = 1.5        # Gleb 2026-11-25: no SBL while GNSS with h_acc <= ~1-2 m is present
    require_fix_ok: bool = True     # UBX-NAV-PVT gnss_fix_ok of the same epoch (when available)
    match_s: float = 0.05           # same-epoch match of /fix and UBX messages (header stamps)
    good_streak: int = 3            # consecutive good + mutually consistent fixes before GNSS counts as good
    jump_floor_m: float = 2.0       # plausibility: a fix may differ from the previous good fix (moved with the
    jump_sigma: float = 4.0         #   local-EKF displacement) by max(jump_floor_m, jump_sigma * h_acc combined)
    max_gap_s: float = 5.0          # older previous fix -> streak restarts (no jump check across long gaps)


class GnssQualityGate:
    """Decides whether a raw GNSS fix is good enough to keep the SBL muted (it does NOT fuse GNSS itself).

    Defences against a receiver that reports wrong quality (2026-10-14 pool: fixes up to 36 m wrong claimed
    centimetres because the ublox NavSatFix carries the previous epoch's covariance):
      * h_acc and gnss_fix_ok from the SAME epoch (UBX-NAV-HPPOSLLH / UBX-NAV-PVT matched by header stamp),
      * a streak of consecutive good fixes,
      * a jump check against the previous good fix moved with the local-EKF (DVL + IMU) displacement.
    """

    def __init__(self, cfg: GnssQualityConfig):
        self.cfg = cfg
        self.hp: Deque[Tuple[float, float]] = deque(maxlen=50)
        self.pvt: Deque[Tuple[float, bool]] = deque(maxlen=50)
        self.prev: Optional[Tuple[float, np.ndarray, np.ndarray, float]] = None  # t, pos, odom, h_acc
        self.streak = 0
        self.last_reason = ""

    def add_hp(self, t: float, h_acc_m: float) -> None:
        self.hp.append((t, h_acc_m))

    def add_pvt(self, t: float, fix_ok: bool) -> None:
        self.pvt.append((t, fix_ok))

    def _match(self, ring, t):
        best = None
        for tt, v in ring:
            if abs(tt - t) <= self.cfg.match_s and (best is None or abs(tt - t) < abs(best[0] - t)):
                best = (tt, v)
        return None if best is None else best[1]

    def ready(self, t: float) -> bool:
        """True once the same-epoch accuracy of a fix at time t has arrived (fixes can arrive before it)."""
        return self._match(self.hp, t) is not None

    def evaluate(self, t: float, pos: np.ndarray, status: int, odom: Optional[np.ndarray]) -> bool:
        cfg = self.cfg
        h = self._match(self.hp, t)
        ok = self._match(self.pvt, t)
        reason = ""
        if status < 0:
            reason = "no_fix"
        elif h is None:
            reason = "no_same_epoch_h_acc"
        elif not (0.0 < h <= cfg.h_acc_max_m):
            reason = f"h_acc {h:.2f}"
        elif cfg.require_fix_ok and ok is False:
            reason = "gnss_fix_ok false"
        if reason:
            self.streak = 0
            self.prev = None
            self.last_reason = reason
            return False
        pos = np.asarray(pos, dtype=float)
        if self.prev is not None and t - self.prev[0] <= cfg.max_gap_s:
            tp, pp, op, hp_ = self.prev
            moved = (odom - op) if (odom is not None and op is not None) else np.zeros(2)
            lim = max(cfg.jump_floor_m, cfg.jump_sigma * math.hypot(h, hp_))
            if float(np.hypot(*(pos - (pp + moved)))) > lim:
                self.streak = 0
                self.prev = (t, pos, odom, h)
                self.last_reason = "jump"
                return False
            self.streak += 1
        else:
            self.streak = 1
        self.prev = (t, pos, odom, h)
        self.last_reason = "ok" if self.streak >= cfg.good_streak else f"streak {self.streak}"
        return self.streak >= cfg.good_streak


# ----------------------------------------------------------------------------------------------------------------
# Surface calibration: SBL vs GNSS -> rotation (+ scale, + optional translation) about the topside
# ----------------------------------------------------------------------------------------------------------------
@dataclass
class SimilarityFit:
    rotation_rad: float      # rotate SBL positions (about the topside) by this to match GNSS
    scale: float             # multiply SBL ranges by this
    translation: np.ndarray  # map-frame shift added after rotation/scale (zero if not fitted)
    rms_before: float
    rms_after: float
    n: int


def fit_similarity(sbl_rel: np.ndarray, gnss_rel: np.ndarray, with_scale: bool = True,
                   with_translation: bool = False) -> SimilarityFit:
    """Least-squares b ≈ s·R(δ)·a (+ t) for 2-D points relative to the topside.

    Complex-number form: w = Σ conj(a)·b / Σ |a|²  ->  s = |w|, δ = arg(w)   (no translation).
    """
    a = np.asarray(sbl_rel, dtype=float)
    b = np.asarray(gnss_rel, dtype=float)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 2 or len(a) < 2:
        raise ValueError("need N>=2 paired 2-D points")
    ac = a[:, 0] + 1j * a[:, 1]
    bc = b[:, 0] + 1j * b[:, 1]
    if with_translation:
        am, bm = ac.mean(), bc.mean()
        w = np.sum(np.conj(ac - am) * (bc - bm)) / np.sum(np.abs(ac - am) ** 2)
    else:
        w = np.sum(np.conj(ac) * bc) / np.sum(np.abs(ac) ** 2)
    s = float(abs(w)) if with_scale else 1.0
    delta = float(np.angle(w))
    wr = s * np.exp(1j * delta)
    t = (bm - wr * am) if with_translation else 0.0
    pred = wr * ac + t
    rms_before = float(np.sqrt(np.mean(np.abs(bc - ac) ** 2)))
    rms_after = float(np.sqrt(np.mean(np.abs(bc - pred) ** 2)))
    return SimilarityFit(delta, s, np.array([np.real(t), np.imag(t)]) if with_translation else np.zeros(2),
                         rms_before, rms_after, len(a))


def apply_similarity(p_map: np.ndarray, topside: np.ndarray, fit_rotation_rad: float, fit_scale: float,
                     translation: Optional[np.ndarray] = None) -> np.ndarray:
    rel = np.asarray(p_map, dtype=float) - np.asarray(topside, dtype=float)
    out = fit_scale * (rot2(fit_rotation_rad) @ rel) + np.asarray(topside, dtype=float)
    if translation is not None:
        out = out + translation
    return out


# ----------------------------------------------------------------------------------------------------------------
# Own position solve from the raw per-receiver ranges (Gleb 2026-11-25), loosely coupled: one fix per ping.
# ----------------------------------------------------------------------------------------------------------------
@dataclass
class RangeSolveConfig:
    """Robust depth-constrained solve of the locator position from the raw ranges (topside frame, metres).

    Per-range weights are the inlier probability under the thesis' robust mixture (arm D):
        w_j = (1-eps) N(res_j; 0, s_j^2) / ((1-eps) N(res_j; 0, s_j^2) + eps / rho_span)
    i.e. a range far from what the other ranges imply gets w ~ 0 = no influence (the "flat tail").
    Values (research session 2026-11-25): eps 0.03 (insensitive), rho_span = max operating range (200 m); the
    switch from "normal" to "outlier" is at ~4 sigma_delta, so sigma_delta is what matters -> CAUTIOUS until the lake
    day (real per-range noise unknown; sim placeholder 0.1 m + 0.2 % of range).
    """
    sigma_a: float = 0.3            # per-range noise sigma_delta = sigma_a + sigma_b * range  (cautious, PRELIMINARY)
    sigma_b: float = 0.005
    eps: float = 0.03
    rho_span: float = 200.0
    min_inliers: int = 4            # 4 = two spare ranges (bad range can be identified). 3 only after tests (F13).
    inlier_w: float = 0.5           # a range counts as inlier when its weight is above this
    n_starts: int = 12              # multi-start bearings (no start from the previous fix: thesis streak problem)
    irls_iters: int = 6
    gn_iters: int = 12
    ambiguity_ratio: float = 2.0    # a second, distinct minimum with cost < ratio * best -> ambiguous (mirror)
    ambiguity_min_sep_m: float = 1.0
    collinear_tol_m: float = 0.05   # inlier receivers closer than this to one line -> mirror ambiguity -> reject


@dataclass
class RangeSolution:
    ok: bool
    reason: str
    xy: Optional[np.ndarray] = None      # topside frame (x forward, y right)
    cov: Optional[np.ndarray] = None     # 2x2, topside frame, from the weighted geometry
    weights: Optional[np.ndarray] = None
    n_inliers: int = 0
    rms_inlier_res: float = float("nan")


def _gn_solve(xy0, rec, rng, z_loc, w, iters):
    """Weighted Gauss-Newton on (x, y) with the locator depth fixed. rec: (n,3) receivers (x fwd, y right, z down)."""
    xy = np.asarray(xy0, dtype=float).copy()
    for _ in range(iters):
        d = np.column_stack([xy[0] - rec[:, 0], xy[1] - rec[:, 1], z_loc - rec[:, 2]])
        pred = np.linalg.norm(d, axis=1)
        pred = np.maximum(pred, 1e-6)
        J = d[:, :2] / pred[:, None]
        res = rng - pred
        A = J.T @ (w[:, None] * J)
        if np.linalg.cond(A) > 1e12:
            break
        step = np.linalg.solve(A, J.T @ (w * res))
        lim = max(2.0, 0.3 * float(np.hypot(*xy)))     # step limit: Gauss-Newton runs away on a weak geometry
        nrm = float(np.hypot(*step))
        if nrm > lim:
            step = step * (lim / nrm)
        xy = xy + step
        if np.hypot(*step) < 1e-4:
            break
    d = np.column_stack([xy[0] - rec[:, 0], xy[1] - rec[:, 1], z_loc - rec[:, 2]])
    pred = np.maximum(np.linalg.norm(d, axis=1), 1e-6)
    return xy, rng - pred, d[:, :2] / pred[:, None]


def _mixture(res, sig, cfg):
    g = (1.0 - cfg.eps) * np.exp(-0.5 * (res / sig) ** 2) / (sig * math.sqrt(2.0 * math.pi))
    pin = g / (g + cfg.eps / cfg.rho_span)
    cost = float(-np.sum(np.log(g + cfg.eps / cfg.rho_span)))
    return pin, cost


def _collinear(rec_xy: np.ndarray, tol_m: float) -> bool:
    """True when the horizontal receiver positions lie (almost) on one line -> left/right mirror ambiguity."""
    if len(rec_xy) < 3:
        return True
    c = rec_xy - rec_xy.mean(axis=0)
    sv = np.linalg.svd(c, compute_uv=False)
    return bool(sv[-1] / math.sqrt(len(rec_xy)) < tol_m)


def solve_from_ranges(ranges_box: Sequence[float], valid: Sequence[int], receivers: np.ndarray, z_loc: float,
                      scale: float, cfg: RangeSolveConfig) -> RangeSolution:
    """Position of the locator from the raw ranges (robust, depth-constrained).

    ranges_box : ranges as reported by the box (computed with 1475 m/s)
    receivers  : (n, 3) receiver positions in the topside frame (x forward, y right, z down), same order
    z_loc      : locator depth in the topside frame (z down), from OUR pressure sensor
    scale      : c_true / 1475 — applied to the RANGES (removes the bearing bias of scaling a fix afterwards)

    With only ~4 ranges an iterative robust fit can settle on a compromise that fits no range (one range error can be
    larger than the ~1 m array). So the candidates are enumerated: every subset of >= min_inliers ranges is solved by
    plain least squares from several start bearings; each candidate is scored with the robust mixture over ALL ranges
    (thesis arm D); the best is kept. Rejected: fewer inliers than min_inliers, inlier receivers (almost) on one line
    (mirror), or a distinct second candidate that fits almost as well (ambiguous).
    """
    from itertools import combinations
    r = np.asarray(ranges_box, dtype=float) * scale
    v = np.asarray(valid, dtype=bool) & np.isfinite(r) & (r > 0.0)
    rec = np.asarray(receivers, dtype=float)
    if v.sum() < max(cfg.min_inliers, 3):
        return RangeSolution(False, f"valid<{max(cfg.min_inliers, 3)}")
    r, rec = r[v], rec[v]
    n = len(r)
    sig = cfg.sigma_a + cfg.sigma_b * r
    dz = z_loc - float(np.mean(rec[:, 2]))
    rh = math.sqrt(max(float(np.median(r)) ** 2 - dz * dz, 0.25))
    centre = rec[:, :2].mean(axis=0)
    cands = []
    sizes = range(n, max(cfg.min_inliers, 3) - 1, -1)
    for size in sizes:
        for sub in combinations(range(n), size):
            idx = np.array(sub)
            w = np.zeros(n)
            w[idx] = 1.0 / sig[idx] ** 2
            for k in range(cfg.n_starts):
                b = 2.0 * math.pi * k / cfg.n_starts
                xy0 = centre + rh * np.array([math.cos(b), math.sin(b)])
                xy, res, J = _gn_solve(xy0, rec, r, z_loc, w, cfg.gn_iters)
                if not np.all(np.isfinite(xy)):
                    continue
                pin, cost = _mixture(res, sig, cfg)
                cands.append((cost, xy, res, J, pin))
    if not cands:
        return RangeSolution(False, "no_solution")
    cands.sort(key=lambda c: c[0])
    cost, xy, res, J, pin = cands[0]
    # polish with the robust weights (IRLS at the real sigma, starting at the best candidate)
    for _ in range(cfg.irls_iters):
        xy_new, res, J = _gn_solve(xy, rec, r, z_loc, np.maximum(pin, 1e-12) / sig ** 2, cfg.gn_iters)
        pin, cost = _mixture(res, sig, cfg)
        if np.hypot(*(xy_new - xy)) < 1e-4:
            xy = xy_new
            break
        xy = xy_new
    inl = pin > cfg.inlier_w
    n_in = int(inl.sum())
    if n_in < cfg.min_inliers:
        return RangeSolution(False, f"inliers {n_in}<{cfg.min_inliers}", xy, None, pin, n_in)
    if _collinear(rec[inl, :2], cfg.collinear_tol_m):
        return RangeSolution(False, "collinear_inliers", xy, None, pin, n_in)
    for c2, xy2, *_ in cands[1:]:
        if np.hypot(*(xy2 - xy)) > cfg.ambiguity_min_sep_m:
            if (c2 - cost) < math.log(cfg.ambiguity_ratio):
                return RangeSolution(False, "ambiguous", xy, None, pin, n_in)
            break
    A = J.T @ ((inl / sig ** 2)[:, None] * J)
    try:
        cov = np.linalg.inv(A)
    except np.linalg.LinAlgError:
        return RangeSolution(False, "singular", xy, None, pin, n_in)
    rms = float(np.sqrt(np.mean(res[inl] ** 2))) if n_in else float("nan")
    return RangeSolution(True, "ok", xy, cov, pin, n_in, rms)


def polar_sigmas_from_cov(xy_topside: np.ndarray, cov: np.ndarray, centre: Sequence[float] = (0.0, 0.0)
                          ) -> Tuple[float, float]:
    """Radial / tangential 1-sigma of a 2x2 covariance about the topside (for the polar measurement model)."""
    d = np.asarray(xy_topside, dtype=float) - np.asarray(centre, dtype=float)
    rho = float(np.hypot(*d))
    if rho < 1e-6:
        s = math.sqrt(max(float(np.trace(cov)) / 2.0, 0.0))
        return s, s
    er = d / rho
    et = np.array([-er[1], er[0]])
    return math.sqrt(max(float(er @ cov @ er), 0.0)), math.sqrt(max(float(et @ cov @ et), 0.0))


def topside_cov_to_map(cov_topside: np.ndarray, topside_heading_deg: float) -> np.ndarray:
    """2x2 covariance from the topside frame (x forward, y right) into map ENU (same rotation as topside_to_map)."""
    psi = math.radians(topside_heading_deg)
    m = np.array([[math.sin(psi), math.cos(psi)], [math.cos(psi), -math.sin(psi)]])
    return m @ np.asarray(cov_topside, dtype=float) @ m.T


class FixedPolarModel:
    """Polar error model with given sigmas (from the range solve), same interface as PolarErrorModel."""

    def __init__(self, s_r: float, s_t: float):
        self.s_r, self.s_t = s_r, s_t

    def sigmas(self, rho: float) -> Tuple[float, float]:
        return self.s_r, self.s_t

    def cov(self, rho: float, theta: float) -> np.ndarray:
        r = rot2(theta)
        return r @ np.diag([self.s_r ** 2, self.s_t ** 2]) @ r.T


def lever_from_mount_msg(data: str):
    """(mount name, lever arm np.array(3)) from a /sbl/mount payload (uwgpsg2_ros2_interface/sbl_mount).

    JSON {"mount": "top"|"bottom", "lever_arm_m": [x, y, z]} (base_link -> sbl_link, FLU, m).
    Raises ValueError if the payload is malformed or not finite.
    """
    import json
    d = json.loads(data)
    arm = d.get("lever_arm_m")
    if not isinstance(arm, (list, tuple)) or len(arm) != 3:
        raise ValueError(f"bad lever_arm_m in /sbl/mount: {arm!r}")
    v = np.array([float(a) for a in arm], dtype=float)
    if not np.all(np.isfinite(v)):
        raise ValueError(f"non-finite lever_arm_m in /sbl/mount: {arm!r}")
    return str(d.get("mount", "")), v
