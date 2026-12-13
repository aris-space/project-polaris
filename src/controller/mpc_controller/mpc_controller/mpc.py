"""
Planar MPCC (model predictive contouring control) as one optimisation problem. No ROS.

Formulation (Liniger, Domahidi & Morari 2015, with a speed reference and a heading term):

  State  x = [x, y, psi, u, v, r, theta]   vehicle in the odom frame (body velocities, FLU) plus
                                           the progress theta = arc length along the path [m]
  Input  u = [X, Y, N, v_theta]            body forces [N, N, N m] plus the progress speed [m/s]
  Dynamics: the vehicle model (RK4 step F from model.py) and theta_{k+1} = theta_k + v_theta,k dt

  theta is the reference point the errors are measured against. The solver chooses it; a large
  lag weight keeps it at the projection of the vehicle onto the path, so e_c is the true distance.

  Errors at stage k, with p_ref, t (unit tangent) and n (unit normal, left) evaluated at theta_k:
    e_c   = n^T (p - p_ref)              contouring: sideways distance, + = left of the path
    e_l   = t^T (p - p_ref)              lag: offset along the path, + = vehicle ahead of theta
    r_psi = [cos psi - t_x, sin psi - t_y]   heading residual: heading unit vector minus path tangent.
                                         |r_psi|^2 = 2 (1 - cos(psi - phi)): one minimum (psi = phi), its
                                         maximum when facing backwards, no angle wrapping, a sum of squares
                                         (Gauss-Newton / least-squares cost). |r_psi| ~ |psi - phi| for small
                                         errors, so tol_heading is roughly the heading error in rad.
    v_par = t^T p_dot                    speed along the path (p_dot = R(psi) [u, v], over ground)
    v_n   = n^T p_dot                    speed across the path

  Cost, every term with its own weight (a weight of 0 switches the term off, no rebuild needed):
      sum_k  q_c e_c^2 + q_l e_l^2 + q_psi |r_psi|^2                       (stages 1..N, x terminal_factor at N)
           + q_v (v_par - v_ref(theta))^2 + q_n v_n^2                        speed along / across the path
           + q_theta (v_theta - v_ref(theta))^2 - gamma v_theta              progress speed / Liniger's reward
           + ||tau / tau_max||^2                                                 effort
  v_theta has no cost of its own: the large lag weight keeps theta at the vehicle's projection.
  First version: v_ref drives the vehicle through q_v (supervisor's idea, meeting 07.12);
  q_n, q_theta and gamma are 0 in mpc.yaml and ready to be switched on for comparisons.

  End of the path: v_ref ramps to 0 over the last stop_distance metres (mpc.yaml), so the vehicle
  stops at theta = L.

  Constraints: x_0 = measured state, theta_0 = projection of the measured position onto the path,
  |tau| <= tau_max, total thrust limit, 0 <= v_theta <= v_theta_max, 0 <= theta <= L, and with an
  allocation B (tau = B f, planar thrusters) per thruster f_min(V) <= B^-1 tau <= f_max(V): the
  thrust each thruster can give at the battery voltage V (thrust tables, actuation.py). Asymmetric
  (reverse is weaker) and updated by set_thruster_limits when the voltage changes, no rebuild.
  tau_max stays fixed (mpc.yaml): it also normalises the effort cost and the total thrust limit,
  which should not change their meaning while the battery drains.

The path enters the problem as CasADi interpolants (bspline) of p_ref, t and linear for v_ref,
sampled from path.ArcLengthPath. The plan is fixed per mission, so the problem is (re)built once
in set_path, not every tick. The path stays in its own frame (map); the map -> odom transform
(angle + offset) is a parameter, so a drifting transform needs no rebuild.
"""

import time

import casadi as ca
import numpy as np
import yaml

from mpc_controller.debug import ipopt_stats

NX, NU = 7, 4          # state and input size (vehicle 6 + theta, forces 3 + v_theta)


def load_mpc_config(path):
    """Read mpc.yaml into a dict."""
    with open(path) as f:
        return yaml.safe_load(f)


def horizon_steps(cfg):
    """Number of steps N = prediction time / dt (mpc.yaml sets the horizon in seconds)."""
    h = cfg["horizon"]
    return max(1, int(round(h["time"] / h["dt"])))


def bryson(tol):
    """Weight from a tolerance: a deviation of tol costs 1. None (null in the yaml) or a value
    <= 0 (for ROS parameters, which cannot be null) switches the term off."""
    return 0.0 if tol is None or float(tol) <= 0.0 else 1.0 / float(tol) ** 2


class MPCC:
    def __init__(self, F, cfg, allocation=None):
        """F: discrete vehicle step from model.make_rk4 (6 states, 3 inputs); cfg: dict from mpc.yaml;
        allocation: optional 3 x 3 matrix B with tau = B f for the planar thrusters (actuation.py).
        With it, the per-thruster force limits are constraints (set_thruster_limits)."""
        self.F = F
        self.cfg = cfg
        self.dt = cfg["horizon"]["dt"]
        self.N = horizon_steps(cfg)
        self.path = None
        self.opti = None
        self.weights = dict(cfg["weights"])
        self.tau_max = np.asarray(cfg["limits"]["tau_max"], dtype=float)
        self.A = None if allocation is None else np.linalg.inv(np.asarray(allocation, dtype=float))
        self.f_min = self.f_max = None              # per-thruster limits [N], set_thruster_limits
        if self.A is not None:                      # until a voltage is known: effectively no limit
            self.f_min, self.f_max = np.full(len(self.A), -1e6), np.full(len(self.A), 1e6)
        self.alpha, self.offset = 0.0, np.zeros(2)   # map -> odom: p_odom = R(alpha) p_map + offset
        self.theta_prev = None                       # last projection, centre of the next search window
        self._X_guess = self._U_guess = None

    # --- Path: (re)builds the problem -----------------------------------------------------------

    def set_path(self, path):
        """New plan (path.ArcLengthPath, in the map frame): build the optimisation problem for it."""
        self.path = path
        self.theta_prev = None
        self._X_guess = self._U_guess = None
        self._build()

    def _interpolants(self):
        """p_ref, t and v_ref over theta as CasADi functions, sampled from the path."""
        path = self.path
        step = self.cfg["path"]["grid_step"]
        grid = np.linspace(0.0, path.length, max(4, int(np.ceil(path.length / step)) + 1))
        p, t = path.position(grid), path.tangent(grid)
        g = [grid.tolist()]
        # End of the path: v_ref goes linearly to 0 over the last stop_distance metres, so the
        # vehicle stops at theta = L instead of pushing on against the bound theta <= L.
        th = path.theta_samples
        v = path.v_samples * np.clip((path.length - th) / self.cfg["path"]["stop_distance"], 0.0, 1.0)
        return {
            "px": ca.interpolant("px", "bspline", g, p[:, 0].tolist()),
            "py": ca.interpolant("py", "bspline", g, p[:, 1].tolist()),
            "tx": ca.interpolant("tx", "bspline", g, t[:, 0].tolist()),
            "ty": ca.interpolant("ty", "bspline", g, t[:, 1].tolist()),
            "v_ref": ca.interpolant("v_ref", "linear", [th.tolist()], v.tolist()),
        }

    def _build(self):
        N, dt, cfg = self.N, self.dt, self.cfg
        ip = self._interpolants()
        opti = ca.Opti()
        self.opti = opti
        self.X = X = opti.variable(NX, N + 1)
        self.U = U = opti.variable(NU, N)

        # Parameters: change between solves without a rebuild.
        P = self.par = {
            "x0": opti.parameter(6), "theta0": opti.parameter(),
            "tau_max": opti.parameter(3), "rot": opti.parameter(2), "offset": opti.parameter(2),
        }
        for name in ("q_c", "q_l", "q_psi", "q_v", "q_n", "q_theta", "gamma", "terminal"):
            P[name] = opti.parameter()
        if self.A is not None:
            P["f_min"], P["f_max"] = opti.parameter(len(self.A)), opti.parameter(len(self.A))
            A = ca.DM(self.A)

        c, s = P["rot"][0], P["rot"][1]                      # cos, sin of the map -> odom angle

        def ref(theta):
            """Path point, unit tangent and normal (odom frame) and v_ref at theta."""
            pm = ca.vertcat(ip["px"](theta), ip["py"](theta))
            tm = ca.vertcat(ip["tx"](theta), ip["ty"](theta))
            p_ref = ca.vertcat(c * pm[0] - s * pm[1], s * pm[0] + c * pm[1]) + P["offset"]
            t = ca.vertcat(c * tm[0] - s * tm[1], s * tm[0] + c * tm[1])
            n = ca.vertcat(-t[1], t[0])
            return p_ref, t, n, ip["v_ref"](theta)

        def errors(xk):
            """e_c, e_l, heading residual r_psi (2-vector), v_par, v_n, v_ref at one state."""
            p_ref, t, n, v_ref = ref(xk[6])
            d = xk[0:2] - p_ref
            psi, u, v = xk[2], xk[3], xk[4]
            p_dot = ca.vertcat(u * ca.cos(psi) - v * ca.sin(psi), u * ca.sin(psi) + v * ca.cos(psi))
            r_psi = ca.vertcat(ca.cos(psi) - t[0], ca.sin(psi) - t[1])
            return ca.dot(n, d), ca.dot(t, d), r_psi, ca.dot(t, p_dot), ca.dot(n, p_dot), v_ref

        # Constraints.
        opti.subject_to(X[0:6, 0] == P["x0"])
        opti.subject_to(X[6, 0] == P["theta0"])
        frac = cfg["limits"]["thrust_fraction"]
        for k in range(N):
            tau = U[0:3, k]
            opti.subject_to(X[0:6, k + 1] == self.F(X[0:6, k], tau))
            opti.subject_to(X[6, k + 1] == X[6, k] + U[3, k] * dt)
            opti.subject_to(opti.bounded(-P["tau_max"], tau, P["tau_max"]))
            opti.subject_to(ca.sumsqr(tau / P["tau_max"]) <= frac**2 * 3)
            if self.A is not None:                           # thrust per thruster at the battery voltage
                opti.subject_to(opti.bounded(P["f_min"], ca.mtimes(A, tau), P["f_max"]))
        opti.subject_to(opti.bounded(0.0, U[3, :], cfg["limits"]["v_theta_max"]))
        opti.subject_to(opti.bounded(0.0, X[6, :], self.path.length))

        # Cost.
        J = 0
        for k in range(1, N + 1):
            e_c, e_l, r_psi, v_par, v_n, v_ref = errors(X[:, k])
            w = P["terminal"] if k == N else 1.0
            J += w * (P["q_c"] * e_c**2 + P["q_l"] * e_l**2 + P["q_psi"] * ca.sumsqr(r_psi))
            J += P["q_v"] * (v_par - v_ref) ** 2 + P["q_n"] * v_n**2
        for k in range(N):
            v_theta = U[3, k]
            J += P["q_theta"] * (v_theta - ip["v_ref"](X[6, k])) ** 2 - P["gamma"] * v_theta
            J += ca.sumsqr(U[0:3, k] / P["tau_max"])
        opti.minimize(J)

        sol = cfg["solver"]
        opti.solver("ipopt", {"print_time": False},
                    {"print_level": sol["print_level"], "max_iter": sol["max_iter"], "sb": "yes"})
        self.set_weights(self.weights)
        self.set_tau_max(self.tau_max)
        if self.A is not None:
            self.set_thruster_limits(self.f_min, self.f_max)
        self.set_transform(self.alpha, self.offset)

    def reset(self):
        """Forget the warm start and the last projection (e.g. when the MPC is switched on again)."""
        self._X_guess = self._U_guess = None
        self.theta_prev = None

    # --- Parameter updates (no rebuild) --------------------------------------------------------

    def set_weights(self, w):
        """Weights from the tolerances in mpc.yaml (Bryson's rule; null = term off)."""
        self.weights = dict(w)
        if self.opti is None:
            return
        sv = self.opti.set_value
        sv(self.par["q_c"], bryson(w["tol_contouring"]))
        sv(self.par["q_l"], bryson(w["tol_lag"]))
        sv(self.par["q_psi"], bryson(w["tol_heading"]))
        sv(self.par["q_v"], bryson(w["tol_speed"]))
        sv(self.par["q_n"], bryson(w["tol_normal_speed"]))
        sv(self.par["q_theta"], bryson(w["tol_progress_speed"]))
        sv(self.par["gamma"], float(w["progress_reward"]))
        sv(self.par["terminal"], float(w["terminal_factor"]))

    def set_tau_max(self, tau_max):
        self.tau_max = np.asarray(tau_max, dtype=float)
        if self.opti is not None:
            self.opti.set_value(self.par["tau_max"], self.tau_max)

    def set_thruster_limits(self, f_min, f_max):
        """Force limits per planar thruster [N] (allocation order), e.g. Actuation.force_limits(V).
        Used from the next solve on; kept across set_path."""
        if self.A is None:
            raise RuntimeError("no allocation given to MPCC: per-thruster limits are not part of the problem")
        self.f_min, self.f_max = np.asarray(f_min, dtype=float), np.asarray(f_max, dtype=float)
        if self.opti is not None:
            self.opti.set_value(self.par["f_min"], self.f_min)
            self.opti.set_value(self.par["f_max"], self.f_max)

    def wrench_limits(self):
        """Largest pure surge, sway and yaw (each alone, the others 0) the constraints allow, as
        |value| reachable in both directions: min(tau_max, thruster limits). For MpcDebug.u_max."""
        lim = self.tau_max.copy()
        if self.A is None:
            return lim
        for j in range(3):
            a = self.A[:, j]                                 # thruster forces per unit of axis j
            for sign in (1.0, -1.0):
                with np.errstate(divide="ignore"):
                    s = np.where(sign * a > 0, self.f_max / (sign * a),
                                 np.where(sign * a < 0, self.f_min / (sign * a), np.inf))
                lim[j] = min(lim[j], float(np.min(s)))
        return lim

    def set_transform(self, alpha, offset):
        """map -> odom: p_odom = R(alpha) p_map + offset (yaw and translation of the TF)."""
        self.alpha, self.offset = float(alpha), np.asarray(offset, dtype=float)
        if self.opti is not None:
            self.opti.set_value(self.par["rot"], [np.cos(self.alpha), np.sin(self.alpha)])
            self.opti.set_value(self.par["offset"], self.offset)

    # --- Solve ---------------------------------------------------------------------------------

    def project(self, p_odom):
        """theta of the closest path point to the vehicle (path.project in the map frame)."""
        c, s = np.cos(self.alpha), np.sin(self.alpha)
        d = np.asarray(p_odom, dtype=float) - self.offset
        p_map = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])     # R^T (p - offset)
        w = self.cfg["path"]
        return self.path.project(p_map, self.theta_prev, back=w["window_back"], ahead=w["window_ahead"])

    def solve(self, x0):
        """
        One MPC step for the measured vehicle state x0 = [x, y, psi, u, v, r] (odom, body velocities).
        Returns a dict:
          tau (3,) forces to apply or None if the solve failed (the caller sends neutral),
          v_theta, theta0, X (N+1, 7), U (N, 4), stats (debug.ipopt_stats), cold (warm start reset),
          errors at x0: e_c, e_l, e_psi (rad, wrapped), v_par, v_ref.
        """
        if self.opti is None:
            raise RuntimeError("no path: call set_path first")
        x0 = np.asarray(x0, dtype=float)
        theta0 = self.project(x0[0:2])
        self.theta_prev = theta0

        cold = self._X_guess is None
        if cold:
            v0 = self.v_ref(theta0)
            th = np.minimum(theta0 + v0 * self.dt * np.arange(self.N + 1), self.path.length)
            self._X_guess = np.vstack([np.tile(x0[:, None], (1, self.N + 1)), th])
            self._U_guess = np.vstack([np.zeros((3, self.N)), np.full(self.N, v0)])
        self._X_guess[6, 0] = theta0

        sv = self.opti.set_value
        sv(self.par["x0"], x0)
        sv(self.par["theta0"], theta0)
        self.opti.set_initial(self.X, self._X_guess)
        self.opti.set_initial(self.U, self._U_guess)

        start = time.perf_counter()
        try:
            sol = self.opti.solve()
            ok = True
        except RuntimeError:
            ok = False
        stats = ipopt_stats(self.opti, self.X, self.U, time.perf_counter() - start)

        out = {"stats": stats, "cold": cold, "theta0": theta0}
        out.update(self._tracking(x0, theta0))
        if not ok:
            self._X_guess = self._U_guess = None          # cold start next time
            out.update(tau=None, v_theta=None, X=None, U=None)
            return out

        X_sol, U_sol = np.asarray(sol.value(self.X)), np.asarray(sol.value(self.U))
        # Warm start for the next tick: shift by one stage, integrate the last state forward.
        self._X_guess = np.hstack([X_sol[:, 1:], X_sol[:, -1:]])
        self._U_guess = np.hstack([U_sol[:, 1:], U_sol[:, -1:]])
        last = self._X_guess[:, -2]
        self._X_guess[0:6, -1] = np.array(self.F(last[0:6], self._U_guess[0:3, -1])).flatten()
        self._X_guess[6, -1] = min(last[6] + self._U_guess[3, -1] * self.dt, self.path.length)
        out.update(tau=U_sol[0:3, 0], v_theta=float(U_sol[3, 0]), X=X_sol.T, U=U_sol.T)
        return out

    def reference_points(self, theta):
        """p_ref(theta) in the odom frame (current map -> odom transform), shape (n, 2). For plots
        and visualisation of the reference points the solver chose."""
        c, s = np.cos(self.alpha), np.sin(self.alpha)
        p = self.path.position(np.asarray(theta, dtype=float))
        return p @ np.array([[c, s], [-s, c]]) + self.offset

    def _tracking(self, x0, theta0):
        """Errors of the measured state at its projection (for logging and MpcDebug), in numpy."""
        c, s = np.cos(self.alpha), np.sin(self.alpha)
        R = np.array([[c, -s], [s, c]])
        p_ref = R @ self.path.position(theta0) + self.offset
        t = R @ self.path.tangent(theta0)
        n = np.array([-t[1], t[0]])
        psi, u, v = x0[2], x0[3], x0[4]
        p_dot = np.array([u * np.cos(psi) - v * np.sin(psi), u * np.sin(psi) + v * np.cos(psi)])
        d = x0[0:2] - p_ref
        phi = np.arctan2(t[1], t[0])
        return {"e_c": float(n @ d), "e_l": float(t @ d),
                "e_psi": float((psi - phi + np.pi) % (2 * np.pi) - np.pi),     # rad, wrapped
                "v_par": float(t @ p_dot), "v_ref": self.v_ref(theta0)}

    def v_ref(self, theta):
        """Speed reference the solver uses at theta: the plan's v_ref with the stopping ramp."""
        ramp = np.clip((self.path.length - theta) / self.cfg["path"]["stop_distance"], 0.0, 1.0)
        return float(self.path.v_ref(theta) * ramp)
