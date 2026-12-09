"""
Arc-length parameterised reference path for the planar MPC. No ROS, numpy only.

Built ONCE when a plan arrives, not every control tick, in the frame the plan comes in (map, ENU).
The controller later moves it into odom with a rigid transform (see ArcLengthPath.transformed).

Why arc length: theta = metres along the path. Then the path speed |p_ref'(theta)| = 1, the progress
rate v_theta is in m/s, and the tangent is simply p_ref'(theta). MPCC needs exactly this.

Goal: follow the planner's path AS EXACTLY AS POSSIBLE. Nothing here smooths or rounds the path:
the spline passes through every planner point and every sample between them. Limiting the
curvature (corners the vehicle can drive) is the planner's job. A sharp corner in the plan stays
sharp and shows up as a large curvature; max_abs_curvature reports it, but nothing is changed.

Build pipeline (ArcLengthPath.from_points), one step per function below:

    planner points (+ v_ref per point)
      0. clean:      drop repeated points (zero-length segments have no direction)
      1. sample:     samples every sample_step metres along the curve the planner points
                     describe, keeping every planner point itself as a sample:
                       segments="curve" (default): first a cubic spline through the planner
                         points (chord-length parameter), then sample THAT spline densely
                       segments="straight": sample the straight lines between the points
                         (only for corner points of straight segments, e.g. today's waypoints)
      2. arc length: sum the chord lengths between neighbouring samples -> theta_j, total length L
      3. fit:        cubic splines x_ref(theta), y_ref(theta) through ALL samples
      4. refit:      the fitted curve is slightly longer than the chords, so re-measure its arc
                     length at the samples and fit again over the corrected theta
      5. speed:      v_ref(theta), piecewise linear over the samples

Evaluation (analytic, from the spline polynomials; all accept scalars or arrays of theta):
    position(theta)   p_ref(theta)                          [m], shape (..., 2)
    tangent(theta)    t = p_ref' / |p_ref'|                 unit vector, direction of travel
    normal(theta)     n = t rotated by +90 deg              unit vector, LEFT of the path (FLU/ENU)
    heading(theta)    phi = atan2(t_y, t_x)                 [rad], wrapped to (-pi, pi]
    curvature(theta)  kappa, + = path turns left            [1/m]
    v_ref(theta)      planner speed at that metre           [m/s]

Per control tick (cheap):
    project(p, theta_prev)   where is the vehicle on the path? windowed search + Newton until converged
    errors(p, theta)         contouring error e_c and lag error e_l at theta
    transformed(alpha, t)    the same path after a rigid 2D transform (map -> odom)

Conventions: world frame ENU (x east, y north), angles counter-clockwise from x, as in REP-103.
"Left of the path" is +n, so a positive contouring error means the vehicle is left of the path.
"""

import numpy as np


# ======================================================================================
# Cubic spline in one variable
# ======================================================================================

class CubicSpline1D:
    """
    Piecewise cubic polynomial y(theta) through given points (knots), C2 continuous:
    value, slope and second derivative are continuous at every knot.

    On segment i (theta_i <= theta <= theta_{i+1}), with the local variable tau = theta - theta_i:

        y(theta) = a_i + b_i tau + c_i tau^2 + d_i tau^3

    The coefficients are stored as an array coef of shape (m, 4) = [a, b, c, d] per segment, so the
    same table can later be used to build the identical polynomial in CasADi for the solver.

    End conditions (two extra equations are needed to fix a cubic spline; `end` chooses them):
      "not-a-knot" (default): the first two segments are ONE cubic (the third derivative is
                   continuous at the second knot), and the same at the other end. Needs no extra
                   information: the end continues the shape of the next points. Default in MATLAB's
                   spline and scipy's CubicSpline. Chosen because the planner (an optimiser that
                   only enforces zero net yaw) guarantees nothing about straight ends.
      "natural":   zero second derivative at both ends, i.e. zero curvature. Exact only if the
                   path starts and ends on a straight line; on a curved end the curvature is wrong
                   over the first/last 3-4 knots (0.7 m at 0.2 m spacing).
      "clamped":   the slope dy/dtheta at both ends is given (end_slopes). Only as good as those
                   slopes: exact with the true end heading (e.g. from the planner), worse than
                   natural with a guessed one (a 5 deg error gave curvature -1.04 instead of 0.5).
    The end condition only affects the first/last 3-4 knots: its error shrinks by about
    2 - sqrt(3) = 0.27 per knot. Notion: "Path preprocessing", section "Open point: spline end
    condition".
    """

    def __init__(self, knots, coef):
        self.knots = np.asarray(knots, dtype=float)   # theta_0 .. theta_m, strictly increasing
        self.coef = np.asarray(coef, dtype=float)     # (m, 4): a, b, c, d per segment

    @classmethod
    def fit(cls, knots, values, end="not-a-knot", end_slopes=None):
        """
        Interpolating cubic spline through (knots[i], values[i]).

        end:        "not-a-knot" (default), "natural" or "clamped" (see the class docstring)
        end_slopes: (slope at the first knot, slope at the last knot), only for "clamped"

        Unknowns: the second derivatives M_i = y''(theta_i) at all n knots. Requiring that the
        slope is continuous at every inner knot gives one linear equation per inner knot
        (h_i = theta_{i+1} - theta_i is the length of segment i):

            h_{i-1} M_{i-1} + 2 (h_{i-1} + h_i) M_i + h_i M_{i+1}
                = 6 [ (y_{i+1} - y_i) / h_i  -  (y_i - y_{i-1}) / h_{i-1} ]

        The end condition adds the first and the last row (see _end_rows). The system is
        tridiagonal, so it is solved in O(n) with the Thomas algorithm (Gaussian elimination that
        only touches the three diagonals); a dense solve would need O(n^2) memory, too much for a
        long mission path.
        """
        t = np.asarray(knots, dtype=float)
        y = np.asarray(values, dtype=float)
        n = len(t)                           # number of knots = m + 1
        if n < 2:
            raise ValueError("a spline needs at least 2 knots")
        h = np.diff(t)
        if np.any(h <= 0):
            raise ValueError("knots must be strictly increasing")
        if end not in ("not-a-knot", "natural", "clamped"):
            raise ValueError('end must be "not-a-knot", "natural" or "clamped"')
        if end == "clamped" and end_slopes is None:
            raise ValueError('end="clamped" needs end_slopes')
        slope = np.diff(y) / h               # slope of the chord on every segment

        # Too few knots for not-a-knot: with 2 knots it is the straight line, with 3 knots the two
        # conditions coincide and the spline is the single parabola through the three points.
        if end == "not-a-knot" and n == 2:
            end = "natural"
        if end == "not-a-knot" and n == 3:
            M = np.full(n, 2.0 * (slope[1] - slope[0]) / (h[0] + h[1]))
            return cls._from_second_derivatives(t, y, h, M)

        # Full system for M_0 .. M_{n-1}: diagonals lower (coefficient of M_{i-1}), main (M_i),
        # upper (M_{i+1}) and right-hand side. Rows 1..n-2: slope continuity (above).
        lower, main, upper, rhs = np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n)
        lower[1:-1] = h[:-1]
        main[1:-1] = 2.0 * (h[:-1] + h[1:])
        upper[1:-1] = h[1:]
        rhs[1:-1] = 6.0 * np.diff(slope)
        _end_rows(end, h, slope, end_slopes, lower, main, upper, rhs)
        M = _thomas(lower, main, upper, rhs)
        if end == "not-a-knot":
            # M_0 and M_{n-1} were eliminated from the system (see _end_rows); recover them.
            M[0] = ((h[0] + h[1]) * M[1] - h[0] * M[2]) / h[1]
            M[-1] = ((h[-2] + h[-1]) * M[-2] - h[-1] * M[-3]) / h[-2]
        return cls._from_second_derivatives(t, y, h, M)

    @classmethod
    def _from_second_derivatives(cls, t, y, h, M):
        """Coefficients per segment from the values and second derivatives at its two ends."""
        a = y[:-1]
        b = (y[1:] - y[:-1]) / h - h * (2.0 * M[:-1] + M[1:]) / 6.0
        c = M[:-1] / 2.0
        d = (M[1:] - M[:-1]) / (6.0 * h)
        return cls(t, np.column_stack([a, b, c, d]))

    def _segment(self, theta):
        """Segment index and local variable tau for each theta (theta clamped to the knot range)."""
        theta = np.clip(theta, self.knots[0], self.knots[-1])
        i = np.searchsorted(self.knots, theta, side="right") - 1
        i = np.clip(i, 0, len(self.coef) - 1)       # theta == last knot belongs to the last segment
        return i, theta - self.knots[i]

    def __call__(self, theta, der=0):
        """Value (der=0), first (der=1) or second (der=2) derivative with respect to theta."""
        i, tau = self._segment(np.asarray(theta, dtype=float))
        a, b, c, d = self.coef[i].T
        if der == 0:
            return a + tau * (b + tau * (c + tau * d))      # Horner form of a + b tau + c tau^2 + d tau^3
        if der == 1:
            return b + tau * (2.0 * c + 3.0 * d * tau)
        if der == 2:
            return 2.0 * c + 6.0 * d * tau
        raise ValueError("der must be 0, 1 or 2")


def _end_rows(end, h, slope, end_slopes, lower, main, upper, rhs):
    """
    Fill the first and last row of the spline system for the chosen end condition (in place).

    natural:    M_0 = 0 and M_{n-1} = 0.
    clamped:    y'(theta_0) = s_0 and y'(theta_{n-1}) = s_end. Written with the slope of the end
                segment in terms of M, this gives
                    2 h_0 M_0 + h_0 M_1 = 6 [ (y_1 - y_0) / h_0 - s_0 ]
                    h_{m-1} M_{m-1} + 2 h_{m-1} M_m = 6 [ s_end - (y_m - y_{m-1}) / h_{m-1} ]
    not-a-knot: the third derivative (M_{i+1} - M_i) / h_i is the same on the first two segments:
                    h_1 M_0 - (h_0 + h_1) M_1 + h_0 M_2 = 0
                That row has three unknowns M_0, M_1, M_2 and would break the tridiagonal shape.
                Instead M_0 = ((h_0 + h_1) M_1 - h_0 M_2) / h_1 is substituted into the row of
                knot 1, row 0 becomes the dummy M_0 = 0 (decoupled, M_0 is recovered after the
                solve), and the same at the other end.
    """
    if end == "natural":
        main[0] = main[-1] = 1.0                    # M_0 = 0, M_{n-1} = 0 (rhs stays 0)
    elif end == "clamped":
        s0, s1 = end_slopes
        main[0], upper[0] = 2.0 * h[0], h[0]
        rhs[0] = 6.0 * (slope[0] - s0)
        lower[-1], main[-1] = h[-1], 2.0 * h[-1]
        rhs[-1] = 6.0 * (s1 - slope[-1])
    else:  # not-a-knot
        h0, h1 = h[0], h[1]
        main[1] = 2.0 * (h0 + h1) + h0 * (h0 + h1) / h1
        upper[1] = h1 - h0 * h0 / h1
        lower[1] = 0.0
        main[0] = 1.0                               # dummy row, M_0 recovered afterwards
        ha, hb = h[-2], h[-1]
        main[-2] = 2.0 * (ha + hb) + hb * (ha + hb) / ha
        lower[-2] = ha - hb * hb / ha
        upper[-2] = 0.0
        main[-1] = 1.0                              # dummy row, M_{n-1} recovered afterwards


def _thomas(lower, main, upper, rhs):
    """Solve the tridiagonal system (lower[i] x_{i-1} + main[i] x_i + upper[i] x_{i+1} = rhs[i])."""
    main, rhs = main.copy(), rhs.copy()
    n = len(main)
    for i in range(1, n):                           # forward elimination ...
        w = lower[i] / main[i - 1]
        main[i] -= w * upper[i - 1]
        rhs[i] -= w * rhs[i - 1]
    x = np.zeros(n)                                 # ... and back substitution
    x[-1] = rhs[-1] / main[-1]
    for i in range(n - 2, -1, -1):
        x[i] = (rhs[i] - upper[i] * x[i + 1]) / main[i]
    return x


# ======================================================================================
# Build steps 0-2: clean the input, sample densely, arc length from chords
# ======================================================================================

def _clean(points, v_ref, min_dist=1e-6):
    """Step 0: drop points that repeat the previous one (closer than min_dist)."""
    keep = [0]
    for i in range(1, len(points)):
        if np.linalg.norm(points[i] - points[keep[-1]]) > min_dist:
            keep.append(i)
    return points[keep], v_ref[keep]


def _sample_straight(points, v_ref, sample_step):
    """
    Step 1, segments="straight": dense samples on the straight lines between planner points.

    Right only if the planner means straight segments with corners (a polyline). Every planner
    point is kept; between two points that are more than sample_step apart, points are added
    evenly on the line between them (k = ceil(distance / sample_step) equal pieces). Their speed
    v_ref is interpolated linearly between the two planner points.

    Do NOT use this for points that lie on a curve: the added points then lie on the chords, which
    sag below the curve (by c^2 / (8 R) in the middle of a chord of length c on a radius R). The
    spline through them is straight between the planner points and makes the whole change of
    direction at each planner point, so its curvature becomes a row of spikes instead of 1/R.

    Returns samples (k, 2) and their speeds (k,).
    """
    samples = [points[0]]
    speeds = [v_ref[0]]
    for i in range(len(points) - 1):
        p0, p1 = points[i], points[i + 1]
        k = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / sample_step)))
        for f in np.arange(1, k + 1) / k:            # f = 1/k, 2/k, ..., 1 (the end is p1 itself)
            samples.append(p0 + f * (p1 - p0))
            speeds.append(v_ref[i] + f * (v_ref[i + 1] - v_ref[i]))
    return np.array(samples), np.array(speeds)


def _sample_curve(points, v_ref, sample_step, end="not-a-knot", end_tangents=None):
    """
    Step 1, segments="curve": dense samples along the smooth curve through the planner points.

    The planner points are taken as points ON a smooth path. How the path runs between them is
    decided by a cubic spline through only the planner points, which bends evenly along a curve
    (nothing forces it to be straight between the points). Its parameter is the chord length
    between the planner points: a first estimate of the arc length, so that unevenly spaced
    points are handled well. That spline is then sampled every sample_step metres or less; every
    planner point is one of the samples (it is a knot of the spline).

    Conditions (no smoothing is done, so the input has to provide them):
      - the points describe a curve: for sparse corner points of straight segments the spline
        swings out between them (use segments="straight" for those)
      - the points are not noisy: an interpolating spline passes noise into the curvature
      - the end condition (see CubicSpline1D) decides the shape over the first/last 3-4 planner
        points; this first fit through the sparse planner points is where it matters most

    Returns samples (k, 2) and their speeds (k,), the speed interpolated linearly in chord length.
    """
    chord = _chord_length(points)
    sx, sy = _fit_xy(chord, points, end, end_tangents)

    # Sampling parameters: per planner segment k equal steps of at most sample_step, end included.
    params = [chord[:1]]
    for i in range(len(points) - 1):
        k = max(1, int(np.ceil((chord[i + 1] - chord[i]) / sample_step)))
        params.append(chord[i] + np.arange(1, k + 1) / k * (chord[i + 1] - chord[i]))
    params = np.concatenate(params)
    samples = np.column_stack([sx(params), sy(params)])
    return samples, np.interp(params, chord, v_ref)


def _chord_length(points):
    """Step 2: cumulative chord length, theta_0 = 0, theta_j = sum of |p_k - p_{k-1}| for k <= j."""
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))])


def _fit_xy(theta, points, end, end_tangents):
    """
    Splines x(theta) and y(theta) through the points with the chosen end condition.
    end_tangents (only for "clamped"): unit tangents (t_start, t_end). With theta = arc length
    (or the chord length, close to it) dx/dtheta = t_x and dy/dtheta = t_y.
    """
    if end == "clamped":
        if end_tangents is None:
            raise ValueError('end="clamped" needs end_tangents')
        t0, t1 = (np.asarray(t, dtype=float) / np.linalg.norm(t) for t in end_tangents)
        sx = CubicSpline1D.fit(theta, points[:, 0], end, (t0[0], t1[0]))
        sy = CubicSpline1D.fit(theta, points[:, 1], end, (t0[1], t1[1]))
    else:
        sx = CubicSpline1D.fit(theta, points[:, 0], end)
        sy = CubicSpline1D.fit(theta, points[:, 1], end)
    return sx, sy


def _check_no_reversal(points):
    """
    Reject a path that turns back on itself at a single point (direction change of ~180 deg).
    The tangent would flip from one sample to the next, which no curve can follow. This is a
    check of the input, not a change to it.
    """
    d = np.diff(points, axis=0)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    cos_turn = np.sum(d[:-1] * d[1:], axis=1)
    bad = np.where(cos_turn < -1.0 + 1e-6)[0]
    if len(bad):
        raise ValueError(f"point {bad[0] + 1}: the path reverses on a single point")


# ======================================================================================
# Path: build steps 3-5, evaluation and per-tick functions
# ======================================================================================

class ArcLengthPath:
    """
    Reference path p_ref(theta) with theta = arc length in metres, 0 <= theta <= length.

    Build with ArcLengthPath.from_points(...). The constructor itself only stores finished parts
    (used by from_points and transformed).
    """

    def __init__(self, sx, sy, theta_samples, v_samples):
        self.sx = sx                                  # CubicSpline1D x_ref(theta)
        self.sy = sy                                  # CubicSpline1D y_ref(theta)
        self.length = float(sx.knots[-1])             # L [m]
        self.theta_samples = theta_samples            # theta of the samples (= the knots)
        self.v_samples = v_samples                    # v_ref at the samples [m/s]

        # Diagnostics only (nothing is changed because of them), on a grid of 10 points per segment:
        fine = _fine_grid(sx.knots, per_segment=10)
        speed = np.hypot(sx(fine, 1), sy(fine, 1))
        self.unit_speed_error = float(np.max(np.abs(speed - 1.0)))   # how exactly theta = arc length
        self.max_abs_curvature = float(np.max(np.abs(self.curvature(fine))))   # [1/m], from the plan

    # --- Build -----------------------------------------------------------------------------

    @classmethod
    def from_points(cls, points, v_ref=None, segments="curve", sample_step=0.05, refits=1,
                    end="not-a-knot", end_tangents=None):
        """
        Build the path from the planner's points.

        points:      (n, 2) x, y [m], n >= 2, in the plan's frame (map)
        v_ref:       (n,) speed per point [m/s], or a single number for the whole path,
                     or None (then v_ref(theta) = 0 and only the geometry is used)
        segments:    what the points describe (see step 1): "curve" = points on a smooth path
                     (the planner), "straight" = corners of straight segments (waypoints)
        sample_step: largest distance between neighbouring samples [m], "every few centimetres".
                     The spline goes through every sample, so this also is the knot spacing
                     wherever the planner points are further apart.
        refits:      number of arc-length corrections (step 4); 1 is enough in practice
        end:         spline end condition, "not-a-knot" (default), "natural" or "clamped"
                     (see CubicSpline1D). Used for every fit, so the dense fits keep the shape
                     the first fit gave the ends.
        end_tangents: (t_start, t_end) direction vectors at the first and last point, only for
                     end="clamped", e.g. from the planner's start and end heading
        """
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        if v_ref is None:
            v_ref = 0.0
        v_ref = np.broadcast_to(np.asarray(v_ref, dtype=float), (len(points),)).copy()

        # Step 0 and 1: clean, check, sample densely.
        points, v_ref = _clean(points, v_ref)
        if len(points) < 2:
            raise ValueError("the path needs at least two distinct points")
        _check_no_reversal(points)
        if segments == "curve":
            samples, v_samples = _sample_curve(points, v_ref, sample_step, end, end_tangents)
        elif segments == "straight":
            samples, v_samples = _sample_straight(points, v_ref, sample_step)
        else:
            raise ValueError('segments must be "curve" or "straight"')

        # Step 2: arc length by summing the chords between neighbouring samples.
        theta = _chord_length(samples)

        # Step 3: interpolating splines through ALL samples, one for x and one for y, over theta.
        sx, sy = _fit_xy(theta, samples, end, end_tangents)

        # Step 4: refit. Between two samples the spline is a curve, the chord a straight line, so
        # the curve is slightly longer and theta is only approximately its arc length
        # (|p_ref'| a little above 1). Measure the fitted curve's own arc length at every sample
        # (by summing many small chords along it), and fit again through the SAME points over
        # these corrected theta values. The curve barely moves; only its parameter is corrected.
        for _ in range(refits):
            fine = _fine_grid(theta, per_segment=20)
            arc = _chord_length(np.column_stack([sx(fine), sy(fine)]))
            theta = np.interp(theta, fine, arc)
            sx, sy = _fit_xy(theta, samples, end, end_tangents)

        # Step 5: v_ref(theta) stays piecewise linear over the samples (see v_ref()).
        return cls(sx, sy, theta, v_samples)

    # --- Evaluation ------------------------------------------------------------------------

    def position(self, theta):
        """p_ref(theta) = [x_ref, y_ref] [m]. Shape (..., 2). theta is clamped to [0, L]."""
        return np.stack([self.sx(theta), self.sy(theta)], axis=-1)

    def derivative(self, theta, der=1):
        """p_ref'(theta) (der=1) or p_ref''(theta) (der=2), shape (..., 2)."""
        return np.stack([self.sx(theta, der), self.sy(theta, der)], axis=-1)

    def tangent(self, theta):
        """
        Unit tangent t = p_ref' / |p_ref'|. With an arc-length parameter |p_ref'| is already 1 up
        to unit_speed_error; dividing by it anyway makes t exactly unit length.
        """
        d1 = self.derivative(theta, 1)
        return d1 / np.linalg.norm(d1, axis=-1, keepdims=True)

    def normal(self, theta):
        """Unit normal n = t rotated by +90 deg = [-t_y, t_x]: points to the LEFT of the path."""
        t = self.tangent(theta)
        return np.stack([-t[..., 1], t[..., 0]], axis=-1)

    def heading(self, theta):
        """
        Path angle phi = atan2(y_ref', x_ref') [rad], wrapped to (-pi, pi].
        For comparing with the vehicle heading psi, use the wrap-free 1 - cos(psi - phi) or
        unwrap along the horizon; the solver formulation should not rely on this wrapped value.
        """
        d1 = self.derivative(theta, 1)
        return np.arctan2(d1[..., 1], d1[..., 0])

    def curvature(self, theta):
        """
        Signed curvature kappa = (x' y'' - y' x'') / |p'|^3 [1/m]; + = the path turns left.
        On an arc of radius R, |kappa| = 1/R. The yaw rate needed to follow the path at speed v
        is r = kappa * v.
        """
        d1 = self.derivative(theta, 1)
        d2 = self.derivative(theta, 2)
        cross = d1[..., 0] * d2[..., 1] - d1[..., 1] * d2[..., 0]
        return cross / np.linalg.norm(d1, axis=-1) ** 3

    def v_ref(self, theta):
        """
        Planner speed at theta [m/s], piecewise linear between the samples. Kept linear on purpose:
        a cubic through steps in the planner's speeds would overshoot between them. A smooth
        version for inside the solver can be fitted later from the same samples.
        """
        return np.interp(theta, self.theta_samples, self.v_samples)

    # --- Per control tick ------------------------------------------------------------------

    def errors(self, p, theta):
        """
        Errors of position p (shape (..., 2)) relative to the path point at theta:

            e_c = n^T (p - p_ref(theta))   contouring error: sideways, + = vehicle LEFT of the path
            e_l = t^T (p - p_ref(theta))   lag error: along the path, + = vehicle AHEAD of theta

        At the projection theta* (closest point), e_l = 0 and |e_c| is the distance to the path.
        Liniger et al. (2015) use the opposite sign for both; in the cost they are squared, so the
        sign only matters for reading plots.
        """
        diff = np.asarray(p, dtype=float) - self.position(theta)
        e_c = np.sum(self.normal(theta) * diff, axis=-1)
        e_l = np.sum(self.tangent(theta) * diff, axis=-1)
        return e_c, e_l

    def project(self, p, theta_prev=None, back=1.0, ahead=3.0, step=0.05, tol=1e-6, max_iter=10):
        """
        Where is the vehicle on the path? Returns theta* of the closest path point to p, searched
        only in an arc-length window around the previous value.

        Why a window: on a lawnmower pattern or a spiral, a neighbouring lane can be closer in
        space than the vehicle's own lane after a disturbance. Searching only
        [theta_prev - back, theta_prev + ahead] (in metres ALONG the path) never picks the
        neighbouring lane, because that lane is many metres away in theta.
          ahead: at least the distance travelled in one tick plus margin (0.4 m/s at 5 Hz = 8 cm).
          back:  small but not zero: being pushed back by a current is real, so don't clamp.
        theta_prev=None searches the whole path (first tick, or after "lost path").

        Steps:
          1. coarse: evaluate the distance every `step` metres in the window, take the closest.
          2. refine with Newton's method on f(theta) = t^T (p - p_ref(theta)), the tangential
             component of the vector from the path point to the vehicle. At the closest point it
             is 0 (the vector is perpendicular to the path). With arc length as the parameter,
             f'(theta) = kappa e_c - 1, so the Newton step is

                 theta <- theta + t^T (p - p_ref) / (1 - kappa e_c)

             (e_c = contouring error, kappa = curvature at theta). On a straight line or on the
             path (e_c = 0) the denominator is 1 and one step is exact; off the path in a curve
             the denominator makes the convergence quadratic instead of linear. If 1 - kappa e_c
             < 0.2 the vehicle is near the centre of curvature, where the closest point is not
             well defined; then the plain step (denominator 1) is used.
             Stops when the step is smaller than tol [m], or after max_iter steps. theta is kept
             inside the window (a step that hits the window edge ends there).

        Returns theta* (float). Use errors(p, theta*) for the contouring error.
        """
        p = np.asarray(p, dtype=float)
        if theta_prev is None:
            lo, hi = 0.0, self.length
        else:
            lo, hi = max(0.0, theta_prev - back), min(self.length, theta_prev + ahead)

        # 1. Coarse search on a grid over the window.
        grid = np.linspace(lo, hi, max(2, int(np.ceil((hi - lo) / step)) + 1))
        dist = np.linalg.norm(self.position(grid) - p, axis=-1)
        theta = float(grid[np.argmin(dist)])

        # 2. Newton refinement until the step is below tol, kept inside the window.
        for _ in range(max_iter):
            e_c, e_l = self.errors(p, theta)              # e_l = t^T (p - p_ref): the tangential part
            denom = 1.0 - self.curvature(theta) * e_c
            if denom < 0.2:
                denom = 1.0
            new = float(np.clip(theta + e_l / denom, lo, hi))
            converged = abs(new - theta) < tol or new in (lo, hi)
            theta = new
            if converged:
                break
        return theta

    def transformed(self, alpha, offset):
        """
        The same path after the rigid 2D transform p -> R(alpha) p + offset, e.g. map -> odom
        with alpha = yaw of the transform and offset = its translation.

        A rigid transform keeps every length, so theta, L, v_ref(theta) and kappa stay the same;
        tangent and normal rotate by alpha and phi shifts by alpha. Since every spline segment is
        linear in its coefficients, rotating the x/y coefficient pairs (and adding the offset to
        the constant ones) gives exactly the transformed curve: no refit needed.
        """
        c, s = np.cos(alpha), np.sin(alpha)
        cx, cy = self.sx.coef, self.sy.coef
        new_cx = c * cx - s * cy
        new_cy = s * cx + c * cy
        new_cx[:, 0] += offset[0]           # translation only enters the constant term a
        new_cy[:, 0] += offset[1]
        return ArcLengthPath(CubicSpline1D(self.sx.knots, new_cx),
                             CubicSpline1D(self.sy.knots, new_cy),
                             self.theta_samples, self.v_samples)


def _fine_grid(knots, per_segment):
    """Evaluation grid with per_segment points in every knot interval (for measuring the curve)."""
    f = np.arange(per_segment) / per_segment
    inner = (knots[:-1, None] + f[None, :] * np.diff(knots)[:, None]).ravel()
    return np.concatenate([inner, [knots[-1]]])
