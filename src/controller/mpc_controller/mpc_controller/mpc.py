"""
Optimization problem only: built once, then solved every step with new parameter values. No ROS.

Current formulation: follow a straight path segment (point p, tangent t, normal n) at speed v_ref.
Everything that changes between solves (measured state, path, v_ref, force limits, weights) is an
opti.parameter, so updating it does not rebuild the problem.
"""

import casadi as ca
import numpy as np
import yaml


def load_mpc_config(path):
    """Read mpc.yaml into a dict."""
    with open(path) as f:
        return yaml.safe_load(f)


class MPC:
    def __init__(self, F, cfg):
        """F: discrete model step from model.make_rk4; cfg: dict from mpc.yaml."""
        self.cfg = cfg
        self.F = F
        self.N = N = cfg["horizon"]["N"]

        opti = ca.Opti()
        self.opti = opti
        self.X = X = opti.variable(6, N + 1)  # we have N+1 states because we include final state in equation
        self.U = U = opti.variable(3, N)

        # Parameters: symbolic placeholders, constant during a solve but updated every run.
        self.x0 = opti.parameter(6)           # measured state
        self.p_path = opti.parameter(2)       # point on the path
        self.t_path = opti.parameter(2)       # path tangent (unit)
        self.n_path = opti.parameter(2)       # path normal (unit)
        self.v_ref = opti.parameter()         # speed reference along the path, m/s
        self.tau_max = opti.parameter(3)      # force limits X [N], Y [N], N [N m]
        self.q_c = opti.parameter()           # cross-track weight
        self.q_v = opti.parameter()           # speed weight

        opti.subject_to(X[:, 0] == self.x0)   # start at the measurement

        """
        Loop runs over all timesteps when defining constraints
        """
        frac = cfg["limits"]["thrust_fraction"]
        for k in range(N):
            opti.subject_to(X[:, k + 1] == F(X[:, k], U[:, k]))                     # dynamics
            opti.subject_to(opti.bounded(-self.tau_max, U[:, k], self.tau_max))      # force limits
            opti.subject_to(ca.sumsqr(U[:, k] / self.tau_max) <= frac**2 * 3)        # total thrust limit

        opti.minimize(self._total_cost())
        opti.solver("ipopt", {"ipopt.print_level": cfg["solver"]["print_level"], "print_time": False})

        self.set_weights(cfg["weights"])
        self.set_tau_max(cfg["limits"]["tau_max"])

        # Warm start: first guess is "stay where you are", replaced by the shifted last plan.
        self._X_guess = None
        self._U_guess = np.zeros((3, N))

    # --- Cost -----------------------------------------------------------------------------------

    def _stage_cost(self, xk, uk):
        px, py, psi, u, v = xk[0], xk[1], xk[2], xk[3], xk[4]
        p, t, n = self.p_path, self.t_path, self.n_path
        e_c = n[0] * (px - p[0]) + n[1] * (py - p[1])            # distance from the path, we take the dot product with vector n to get the perpendicular distance.
        v_par = (t[0] * (u * ca.cos(psi) - v * ca.sin(psi))      # speed along the path, transformed before into world velocities from body velocities.
                 + t[1] * (u * ca.sin(psi) + v * ca.cos(psi)))
        effort = ca.sumsqr(uk / self.tau_max)                     # control effort, Bryson's rule on tau_max
        return self.q_c * e_c**2 + self.q_v * (v_par - self.v_ref)**2 + effort

    def _total_cost(self):
        """Sum of the stage costs over the horizon, plus a terminal term for the last state.
        Builds one symbolic formula in X and U; the solver evaluates it for each candidate plan."""
        J = 0
        for k in range(self.N):
            J += self._stage_cost(self.X[:, k + 1], self.U[:, k])     # each (state, input) pair
        J += self.cfg["weights"]["terminal_factor"] * self._stage_cost(self.X[:, self.N], ca.DM.zeros(3))  # last state, no input after it
        return J

    # --- Parameter updates ----------------------------------------------------------------------

    def set_weights(self, w):
        """Bryson's rule: a deviation of tol costs 1."""
        self.opti.set_value(self.q_c, 1 / w["tol_cross_track"]**2)
        self.opti.set_value(self.q_v, 1 / w["tol_speed"]**2)

    def set_tau_max(self, tau_max):
        self.opti.set_value(self.tau_max, np.asarray(tau_max, dtype=float))

    def set_path(self, p, t, n, v_ref):
        self.opti.set_value(self.p_path, p)
        self.opti.set_value(self.t_path, t)
        self.opti.set_value(self.n_path, n)
        self.opti.set_value(self.v_ref, v_ref)

    # --- Solve ----------------------------------------------------------------------------------

    def solve(self, x0):
        """Solve for the measured state x0. Returns (first input, planned states) or (None, None)
        if the solver fails; the caller then decides what to send (e.g. neutral)."""
        x0 = np.asarray(x0, dtype=float)
        if self._X_guess is None:
            self._X_guess = np.tile(x0[:, None], (1, self.N + 1))

        self.opti.set_value(self.x0, x0)                # new measurement
        self.opti.set_initial(self.X, self._X_guess)    # warm start
        self.opti.set_initial(self.U, self._U_guess)
        try:
            sol = self.opti.solve()
        except RuntimeError:
            self._X_guess, self._U_guess = None, np.zeros((3, self.N))  # cold start next time
            return None, None

        X_sol, U_sol = sol.value(self.X), sol.value(self.U)
        self._X_guess, self._U_guess = _shift(X_sol), _shift(U_sol)
        # instead of repeating the last state, integrate it forward with the last input
        self._X_guess[:, -1] = np.array(self.F(self._X_guess[:, -2], self._U_guess[:, -1])).flatten()
        return U_sol[:, 0], X_sol                         # apply only the first input


def _shift(plan):
    """Shift a plan one step forward and repeat the last column (warm start)."""
    return np.hstack([plan[:, 1:], plan[:, -1:]])  # adds the last column to the plan without the first column
