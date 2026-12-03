"""
Offline closed-loop sim: MPC from the package, plant = the same model (for now), then plots.
Run from anywhere:  python src/controller/mpc_controller/scripts/offline_sim.py
"""

import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))  # import mpc_controller without a colcon build

from mpc_controller.model import load_vehicle_params, build_dynamics, make_rk4  # noqa: E402
from mpc_controller.mpc import MPC, load_mpc_config  # noqa: E402
from path import p0, t, n, v_ref  # noqa: E402

cfg = load_mpc_config(PKG / "config" / "mpc.yaml")
f = build_dynamics(load_vehicle_params(PKG / "config" / "vehicle.yaml"))
dt = cfg["horizon"]["dt"]
F = make_rk4(f, dt)

mpc = MPC(F, cfg)
mpc.set_path(p0, t, n, v_ref)


# --- Plotting -------------------------------------------------------------------------------

def plot_results(xs, us, dt):
    """xs: states over time (n_steps+1 x 6), us: applied inputs (n_steps x 3)."""
    time_axis = np.arange(len(xs)) * dt
    e_c = n[0] * (xs[:, 0] - p0[0]) + n[1] * (xs[:, 1] - p0[1])
    v_par = (t[0] * (xs[:, 3] * np.cos(xs[:, 2]) - xs[:, 4] * np.sin(xs[:, 2]))
             + t[1] * (xs[:, 3] * np.sin(xs[:, 2]) + xs[:, 4] * np.cos(xs[:, 2])))

    fig, ax = plt.subplots(2, 2, figsize=(11, 7))

    s = np.array([0.0, xs[-1, 0] + 1.0])
    ax[0, 0].plot(p0[0] + s * t[0], p0[1] + s * t[1], "k--", label="path")
    ax[0, 0].plot(xs[:, 0], xs[:, 1], label="vehicle")
    ax[0, 0].set_xlabel("x [m]"); ax[0, 0].set_ylabel("y [m]"); ax[0, 0].legend()
    ax[0, 0].set_title("Trajectory")

    ax[0, 1].plot(time_axis, e_c)
    ax[0, 1].set_xlabel("t [s]"); ax[0, 1].set_ylabel("e_c [m]"); ax[0, 1].set_title("Cross-track error")

    ax[1, 0].plot(time_axis, v_par, label="along path")
    ax[1, 0].axhline(v_ref, color="k", ls="--", label="v_ref")
    ax[1, 0].set_xlabel("t [s]"); ax[1, 0].set_ylabel("speed [m/s]"); ax[1, 0].legend()
    ax[1, 0].set_title("Speed")

    ax[1, 1].step(time_axis[:-1], us, where="post")
    ax[1, 1].legend(["X [N]", "Y [N]", "N [N·m]"])
    ax[1, 1].set_xlabel("t [s]"); ax[1, 1].set_title("Inputs")

    fig.tight_layout()
    plt.show()


# --- Receding-horizon loop ------------------------------------------------------------------

if __name__ == "__main__":
    x = np.array([0.0, 1.0, 0.0, 0.0, 0.0, 0.0])  # start: 1 m left of the line, at rest, true measured state at the start.
    xs, us = [x], []  # records all the states and inputs applied

    for _ in range(200):                            # 200 steps x 0.2 s = 40 s
        u, _plan = mpc.solve(x)
        if u is None:
            raise RuntimeError("MPC solve failed")
        x = np.array(F(x, u)).flatten()             # plant moves one step (same model for now). for real vehicle this would be actual measured state from ekf.
        xs.append(x)
        us.append(u)

    plot_results(np.array(xs), np.array(us), dt)
