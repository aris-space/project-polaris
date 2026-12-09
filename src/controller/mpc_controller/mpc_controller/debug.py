"""
Solver statistics in one solver-independent dict, for the MpcDebug message. No ROS.

Both functions return the same keys: solver, return_status, success, iterations,
qp_iterations, cost, residuals, solve_time, x_plan, u_plan (plans as (N+1, nx) and (N, nu) arrays).
The node copies them into custom_msgs/MpcDebug (flatten the plans stage-major with .ravel()).
"""

import math

import numpy as np

NAN4 = [math.nan] * 4

ACADOS_STATUS = {0: "SUCCESS", 1: "NAN_DETECTED", 2: "MAXITER", 3: "MINSTEP",
                 4: "QP_FAILURE", 5: "READY", 6: "UNBOUNDED", 7: "TIMEOUT"}


def ipopt_stats(opti, X, U, wall_time):
    """CasADi Opti + IPOPT. Call after opti.solve(), also when it raised (debug values then).
    wall_time: measured around solve(), used if IPOPT did not record its own time."""
    st = opti.stats()
    it = st.get("iterations", {})
    residuals = [it["inf_du"][-1], it["inf_pr"][-1], math.nan, math.nan] if it.get("inf_du") else NAN4
    return {
        "solver": "ipopt",
        "return_status": st.get("return_status", ""),
        "success": bool(st.get("success")),
        "iterations": int(st.get("iter_count", 0)),
        "qp_iterations": 0,
        "cost": float(opti.debug.value(opti.f)),
        "residuals": residuals,            # IPOPT: dual infeasibility, primal infeasibility
        "solve_time": float(st.get("t_wall_total", wall_time)),
        "x_plan": np.asarray(opti.debug.value(X)).T,
        "u_plan": np.asarray(opti.debug.value(U)).T,
    }


def acados_stats(solver, status, N, residuals=False):
    """acados AcadosOcpSolver. status: return value of solver.solve().
    residuals=True recomputes the KKT residuals (extra cost, mainly useful with RTI)."""
    iters = solver.get_stats("nlp_iter")   # called "sqp_iter" in acados < 0.5
    return {
        "solver": "acados",
        "return_status": ACADOS_STATUS.get(int(status), "UNKNOWN"),
        "success": status == 0,
        "iterations": int(iters),
        "qp_iterations": int(np.sum(solver.get_stats("qp_iter"))),
        "cost": float(solver.get_cost()),
        "residuals": list(solver.get_residuals(recompute=True)) if residuals else NAN4,
        "solve_time": float(solver.get_stats("time_tot")),
        "x_plan": np.array([solver.get(k, "x") for k in range(N + 1)]),
        "u_plan": np.array([solver.get(k, "u") for k in range(N)]),
    }
