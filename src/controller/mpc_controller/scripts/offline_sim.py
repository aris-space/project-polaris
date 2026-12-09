"""
Offline closed-loop sim of the MPCC: path from path.py, plant = the same vehicle model (for now).
No ROS. Run from anywhere:

  python src/controller/mpc_controller/scripts/offline_sim.py --demo scurve --out sim.png
  python src/controller/mpc_controller/scripts/offline_sim.py --demo lawnmower --steps 400

Prints solve-time statistics and saves (or shows) the plots: path and vehicle, contouring / lag /
heading error, speed along the path vs v_ref, progress theta, and the forces.
"""

import argparse
import sys
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))  # import mpc_controller without a colcon build

from mpc_controller.model import load_vehicle_params, build_dynamics, make_rk4  # noqa: E402
from mpc_controller.mpc import MPCC, load_mpc_config  # noqa: E402
from mpc_controller.path import ArcLengthPath  # noqa: E402
from mpc_controller import demo_paths  # noqa: E402


def demo_path(name, v_ref):
    """Demo path (points only, like the dummy path topic) with a constant speed reference."""
    points, segments = demo_paths.make(name)
    return ArcLengthPath.from_points(points, v_ref=v_ref, segments=segments)


def run(path, mpc, F, x, steps):
    xs, us, log = [x], [], []
    for _ in range(steps):
        out = mpc.solve(x)
        if out["tau"] is None:
            raise RuntimeError(f"MPC solve failed: {out['stats']['return_status']}")
        x = np.array(F(x, out["tau"])).flatten()       # plant: one step of the same model
        xs.append(x)
        us.append(out["tau"])
        log.append([out["theta0"], out["e_c"], out["e_l"], out["e_psi"], out["v_par"], out["v_ref"],
                    out["v_theta"], out["stats"]["solve_time"], out["stats"]["iterations"]])
        if path.length - out["theta0"] < 0.05 and np.hypot(x[3], x[4]) < 0.02:
            break                                       # arrived and stopped
    return np.array(xs), np.array(us), np.array(log)


def plot(path, xs, us, log, dt, out):
    import matplotlib
    if out:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = np.arange(len(log)) * dt
    q = np.linspace(0, path.length, 500)
    p = path.position(q)
    fig, ax = plt.subplots(3, 2, figsize=(12, 10))
    a = ax[0, 0]
    a.plot(p[:, 0], p[:, 1], "k--", lw=1, label="path")
    a.plot(xs[:, 0], xs[:, 1], label="vehicle")
    k = slice(None, None, max(1, len(xs) // 25))
    a.quiver(xs[k, 0], xs[k, 1], np.cos(xs[k, 2]), np.sin(xs[k, 2]), width=0.003, color="tab:orange")
    a.set_aspect("equal", adjustable="datalim"); a.legend(); a.set_title("Trajectory (arrows: heading)")
    ax[0, 1].plot(t, log[:, 1], label="e_c [m]"); ax[0, 1].plot(t, log[:, 2], label="e_l [m]")
    ax[0, 1].legend(); ax[0, 1].set_title("Contouring / lag error at the projection")
    ax[1, 0].plot(t, np.degrees(log[:, 3])); ax[1, 0].set_title("Heading error [deg]")
    ax[1, 1].plot(t, log[:, 4], label="v along path"); ax[1, 1].plot(t, log[:, 5], "k--", label="v_ref")
    ax[1, 1].plot(t, log[:, 6], ":", label="v_theta"); ax[1, 1].legend(); ax[1, 1].set_title("Speed [m/s]")
    ax[2, 0].step(t, us, where="post"); ax[2, 0].legend(["X [N]", "Y [N]", "N [N m]"]); ax[2, 0].set_title("Forces")
    ax[2, 1].plot(t, log[:, 7] * 1e3); ax[2, 1].set_title("Solve time [ms]")
    for a in ax.flat[1:]:
        a.set_xlabel("t [s]"); a.grid(alpha=0.3)
    fig.tight_layout()
    if out:
        fig.savefig(out, dpi=110)
        print(f"saved {out}")
    else:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--demo", choices=["line", "scurve", "lawnmower"], default="scurve")
    ap.add_argument("--v-ref", type=float, default=0.4, help="constant speed reference [m/s]")
    ap.add_argument("--start", type=float, nargs=3, default=[0.0, 1.0, 0.0],
                    metavar=("X", "Y", "PSI"), help="start pose (at rest)")
    ap.add_argument("--steps", type=int, default=250, help="control steps (dt from mpc.yaml)")
    ap.add_argument("--out", help="save the plot here instead of showing it")
    args = ap.parse_args()

    cfg = load_mpc_config(PKG / "config" / "mpc.yaml")
    F = make_rk4(build_dynamics(load_vehicle_params(PKG / "config" / "vehicle.yaml")), cfg["horizon"]["dt"])
    path = demo_path(args.demo, args.v_ref)
    mpc = MPCC(F, cfg)
    mpc.set_path(path)

    x = np.array([*args.start, 0.0, 0.0, 0.0])
    xs, us, log = run(path, mpc, F, x, args.steps)

    st = log[:, 7] * 1e3
    settled = log[len(log) // 5:]
    print(f"path {args.demo}: length {path.length:.2f} m, reached theta {log[-1, 0]:.2f} m in {len(log)} steps")
    print(f"solve time [ms]: mean {st.mean():.1f}, p95 {np.percentile(st, 95):.1f}, max {st.max():.1f}; "
          f"iterations mean {log[:, 8].mean():.1f}")
    print(f"after the first 20 %: |e_c| rms {np.sqrt(np.mean(settled[:, 1]**2)):.3f} m, "
          f"max {np.abs(settled[:, 1]).max():.3f} m; |heading err| max {np.degrees(np.abs(settled[:, 3])).max():.1f} deg; "
          f"speed err rms {np.sqrt(np.mean((settled[:, 4] - settled[:, 5])**2)):.3f} m/s")
    plot(path, xs, us, log, cfg["horizon"]["dt"], args.out)


if __name__ == "__main__":
    main()
