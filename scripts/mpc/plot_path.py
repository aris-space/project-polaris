#!/usr/bin/env python3
"""
Plot what path.py makes of a list of planner points.

Use it to check a planner output at a glance before it goes to the controller:
  - top left:     the planner points and the fitted path, with tangent t (blue) and
                  left normal n (orange) every --arrow-step metres
  - top right:    curvature kappa(theta) over arc length (+ = turning left)
  - bottom left:  heading phi(theta), unwrapped, so the net yaw over the path can be read off
  - bottom right: v_ref(theta)
It also prints the diagnostics: length, unit-speed error (how exactly theta is arc length),
max |kappa| and the net heading change (should be 0 for the planner's zero-net-yaw paths).

Input: a CSV with columns x, y and optionally v (header line allowed, '#' comments ignored),
or one of the built-in demo paths.

  python scripts/mpc/plot_path.py --demo lawnmower
  python scripts/mpc/plot_path.py plan.csv --segments curve --out plan.png
"""

import argparse
import os
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")   # write a file, no window needed
import matplotlib.pyplot as plt

# path.py lives in the mpc_controller package; import it straight from the source tree.
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "src", "controller", "mpc_controller"))
from mpc_controller.path import ArcLengthPath  # noqa: E402


def demo_points(name):
    """Built-in test inputs: (points (n, 2), v_ref (n,), segments)."""
    if name == "arc":
        # Quarter circle R = 2 m, points every 0.2 m: kappa should be 0.5 1/m (minus the ends).
        s = np.arange(0.0, np.pi + 1e-9, 0.2)
        pts = np.column_stack([2 * np.sin(s / 2), 2 * (1 - np.cos(s / 2))])
        return pts, np.full(len(pts), 0.5), "curve"
    if name == "scurve":
        # Left arc then right arc (R = 3 m), points every 0.1 m: net heading change 0.
        s = np.arange(0.0, 6.0 + 1e-9, 0.1)
        pts, x, y, phi = [], 0.0, 0.0, 0.0
        for i, si in enumerate(s):
            pts.append((x, y))
            k = 1 / 3 if si < 3.0 else -1 / 3
            phi += 0.5 * k * 0.1
            x += 0.1 * np.cos(phi)
            y += 0.1 * np.sin(phi)
            phi += 0.5 * k * 0.1
        return np.array(pts), np.full(len(s), 0.4), "curve"
    if name == "lawnmower":
        # Corner waypoints of straight lanes (sharp corners stay sharp, see the kappa spikes).
        pts = np.array([[0, 0], [6, 0], [6, 2], [0, 2], [0, 4], [6, 4]], dtype=float)
        return pts, np.array([0.5, 0.5, 0.3, 0.5, 0.3, 0.5]), "straight"
    raise ValueError(f"unknown demo {name!r}")


def load_csv(path):
    """x, y[, v] per line; a header line and '#' comments are skipped."""
    rows = []
    with open(path) as f:
        for line in f:
            line = line.split("#")[0].strip()
            if not line:
                continue
            try:
                rows.append([float(c) for c in line.replace(";", ",").split(",")])
            except ValueError:
                continue   # header
    data = np.array(rows)
    v = data[:, 2] if data.shape[1] > 2 else None
    return data[:, :2], v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", help="CSV with x, y[, v]")
    ap.add_argument("--demo", choices=["arc", "scurve", "lawnmower"])
    ap.add_argument("--segments", choices=["curve", "straight"], help="default: curve (demo: its own)")
    ap.add_argument("--end", choices=["not-a-knot", "natural"], default="not-a-knot",
                    help="spline end condition (see path.py)")
    ap.add_argument("--sample-step", type=float, default=0.05, help="dense sample spacing [m]")
    ap.add_argument("--arrow-step", type=float, default=0.5, help="tangent/normal arrows every ... m")
    ap.add_argument("--out", default="path_plot.png", help="output image")
    args = ap.parse_args()

    if args.demo:
        points, v_ref, segments = demo_points(args.demo)
    elif args.csv:
        points, v_ref = load_csv(args.csv)
        segments = "curve"
    else:
        ap.error("give a CSV file or --demo")
    segments = args.segments or segments

    path = ArcLengthPath.from_points(points, v_ref=v_ref, segments=segments,
                                    sample_step=args.sample_step, end=args.end)

    theta = np.linspace(0.0, path.length, max(200, int(path.length / 0.005)))
    p = path.position(theta)
    phi = np.unwrap(path.heading(theta))
    net_yaw = np.degrees(path.net_heading_change)

    print(f"points:              {len(points)} ({segments}, end condition {args.end})")
    print(f"length:              {path.length:.4f} m")
    print(f"unit-speed error:    {path.unit_speed_error:.2e}")
    print(f"max |kappa|:         {path.max_abs_curvature:.3f} 1/m")
    print(f"net heading change:  {net_yaw:+.2f} deg")

    fig, ax = plt.subplots(2, 2, figsize=(12, 8))

    a = ax[0, 0]
    a.plot(p[:, 0], p[:, 1], "k-", lw=1.2, label="fitted path")
    a.plot(points[:, 0], points[:, 1], "o", ms=3, color="tab:red", label="planner points")
    th = np.arange(0.0, path.length, args.arrow_step)
    pa, t, n = path.position(th), path.tangent(th), path.normal(th)
    scale = 0.6 * args.arrow_step
    a.quiver(pa[:, 0], pa[:, 1], t[:, 0], t[:, 1], color="tab:blue", angles="xy", scale_units="xy",
             scale=1 / scale, width=0.003, label="tangent t")
    a.quiver(pa[:, 0], pa[:, 1], n[:, 0], n[:, 1], color="tab:orange", angles="xy", scale_units="xy",
             scale=1 / scale, width=0.003, label="normal n (left)")
    pad = 0.6 * args.arrow_step   # room for the arrows (quiver does not extend the axis limits)
    a.set_xlim(p[:, 0].min() - pad, p[:, 0].max() + pad)
    a.set_ylim(p[:, 1].min() - pad, p[:, 1].max() + pad)
    a.set_aspect("equal", adjustable="datalim")
    a.set_xlabel("x [m]")
    a.set_ylabel("y [m]")
    a.set_title("Path (plan frame)")
    a.legend(fontsize=8)
    a.grid(alpha=0.3)

    a = ax[0, 1]
    a.plot(theta, path.curvature(theta), "k-", lw=1)
    a.set_xlabel("theta [m]")
    a.set_ylabel("kappa [1/m]")
    a.set_title(f"Curvature (max |kappa| = {path.max_abs_curvature:.2f} 1/m)")
    a.grid(alpha=0.3)

    a = ax[1, 0]
    a.plot(theta, np.degrees(phi), "k-", lw=1)
    a.set_xlabel("theta [m]")
    a.set_ylabel("phi [deg]")
    a.set_title(f"Heading, unwrapped (net change {net_yaw:+.1f} deg)")
    a.grid(alpha=0.3)

    a = ax[1, 1]
    a.plot(theta, path.v_ref(theta), "k-", lw=1)
    a.set_xlabel("theta [m]")
    a.set_ylabel("v_ref [m/s]")
    a.set_title("Reference speed")
    a.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(args.out, dpi=130)
    print(f"saved {args.out}")


if __name__ == "__main__":
    main()
