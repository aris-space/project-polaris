"""
Test paths as planner-like point lists (no speeds), until Noel's planner output exists. No ROS.

Used by the offline sim (scripts/offline_sim.py) and the dummy path publisher (dummy_path_node).
Each function returns (points (n, 2) in metres, segments) with the path starting at the origin
along +x; segments is what path.ArcLengthPath.from_points should assume (see path.py, step 1).
"""

import numpy as np


def line(length=20.0):
    """Straight line along +x."""
    return np.array([[0.0, 0.0], [length, 0.0]]), "straight"


def scurve(radius=3.0, straight=2.0, angle=1.5, step=0.1):
    """Straight lead-in, left arc, right arc (same angle): zero net yaw. Points every `step` m."""
    k = np.concatenate([np.zeros(int(round(straight / step))),
                        np.full(int(round(radius * angle / step)), 1.0 / radius),
                        np.full(int(round(radius * angle / step)), -1.0 / radius)])
    phi = np.concatenate([[0.0], np.cumsum(k * step)])            # heading at each point
    mid = 0.5 * (phi[:-1] + phi[1:])                              # exact chord direction on an arc
    steps = np.column_stack([np.cos(mid), np.sin(mid)]) * step
    return np.vstack([[0.0, 0.0], np.cumsum(steps, axis=0)]), "curve"


def lawnmower(lane_length=8.0, spacing=3.0, lanes=3, step=0.2):
    """Lanes along x, joined by half circles of radius spacing / 2 (alternating sides)."""
    r = spacing / 2.0
    pts = []
    for lane in range(lanes):
        y = spacing * lane
        xs = np.arange(0.0, lane_length + 1e-9, step)
        pts += [[x, y] for x in (xs if lane % 2 == 0 else xs[::-1])]
        if lane < lanes - 1:
            n = max(3, int(np.ceil(np.pi * r / step)))
            a = np.linspace(0.0, np.pi, n + 1)[1:-1]
            cx, sgn = (lane_length, 1.0) if lane % 2 == 0 else (0.0, -1.0)
            pts += [[cx + sgn * r * np.sin(t), y + r * (1.0 - np.cos(t))] for t in a]
    return np.array(pts), "curve"


SHAPES = {"line": line, "scurve": scurve, "lawnmower": lawnmower}


def make(shape):
    """Points and segments of a named demo path."""
    if shape not in SHAPES:
        raise ValueError(f"unknown demo path {shape!r}, choose from {sorted(SHAPES)}")
    return SHAPES[shape]()


def place(points, x=0.0, y=0.0, yaw=0.0):
    """Move a demo path so it starts at (x, y) heading yaw (e.g. at the vehicle's start pose)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + [x, y]
