"""Closed-loop checks of the MPCC (mpc.py) on the vehicle model. Needs casadi (skipped without)."""

from pathlib import Path

import numpy as np
import pytest

ca = pytest.importorskip("casadi")

from mpc_controller import demo_paths  # noqa: E402
from mpc_controller.model import build_dynamics, load_vehicle_params, make_rk4  # noqa: E402
from mpc_controller.mpc import MPCC, load_mpc_config  # noqa: E402
from mpc_controller.path import ArcLengthPath  # noqa: E402

CONFIG = Path(__file__).resolve().parents[1] / "config"


def make_mpc():
    cfg = load_mpc_config(CONFIG / "mpc.yaml")
    F = make_rk4(build_dynamics(load_vehicle_params(CONFIG / "vehicle.yaml")), cfg["horizon"]["dt"])
    return MPCC(F, cfg), F


def run(mpc, F, x, steps):
    log = []
    for _ in range(steps):
        out = mpc.solve(x)
        assert out["tau"] is not None, out["stats"]["return_status"]
        x = np.array(F(x, out["tau"])).flatten()
        log.append(out)
    return x, log


def test_line_converges_and_tracks_speed():
    """Start 1 m left of a straight line at rest: back on the path, at v_ref, heading along it."""
    mpc, F = make_mpc()
    mpc.set_path(ArcLengthPath.from_points(*demo_paths.line()[:1], v_ref=0.4, segments="straight"))
    x, log = run(mpc, F, np.array([0.0, 1.0, 0.0, 0.0, 0.0, 0.0]), 60)   # 12 s
    assert abs(log[-1]["e_c"]) < 0.02
    assert abs(log[-1]["v_par"] - 0.4) < 0.02
    assert abs(log[-1]["e_psi"]) < np.radians(2)


def test_transform_is_respected():
    """The same line moved by map -> odom: the vehicle follows the moved line in odom."""
    mpc, F = make_mpc()
    mpc.set_path(ArcLengthPath.from_points(*demo_paths.line()[:1], v_ref=0.4, segments="straight"))
    alpha, offset = np.pi / 2, np.array([5.0, -2.0])     # line now runs along +y through x = 5
    mpc.set_transform(alpha, offset)
    x, log = run(mpc, F, np.array([4.0, -2.0, np.pi / 2, 0.0, 0.0, 0.0]), 50)
    assert abs(x[0] - 5.0) < 0.03                         # on the moved line
    assert x[1] > -2.0 + 2.0                              # moved forward along +y


def test_stops_at_the_end():
    mpc, F = make_mpc()
    mpc.set_path(ArcLengthPath.from_points([[0.0, 0.0], [3.0, 0.0]], v_ref=0.4, segments="straight"))
    x, log = run(mpc, F, np.zeros(6), 120)
    assert log[-1]["theta0"] == pytest.approx(3.0, abs=0.1)
    assert np.hypot(x[3], x[4]) < 0.05


def test_weights_switch_terms_off():
    """With the speed term off and no progress term, nothing drives the vehicle forward."""
    mpc, F = make_mpc()
    mpc.set_path(ArcLengthPath.from_points(*demo_paths.line()[:1], v_ref=0.4, segments="straight"))
    w = dict(mpc.weights)
    w["tol_speed"] = None
    mpc.set_weights(w)
    x, _ = run(mpc, F, np.zeros(6), 20)
    assert abs(x[0]) < 0.05


def test_thruster_limits_follow_the_voltage():
    """Per-thruster limits from the vehicle's thrust tables: lower voltage, lower limits; the solver
    respects them, and changing them needs no rebuild."""
    from mpc_controller.actuation import Actuation, load_thrusters_config

    act = Actuation(load_thrusters_config(CONFIG / "thrusters.yaml"), CONFIG / "thrusters")
    cfg = load_mpc_config(CONFIG / "mpc.yaml")
    F = make_rk4(build_dynamics(load_vehicle_params(CONFIG / "vehicle.yaml")), cfg["horizon"]["dt"])
    mpc = MPCC(F, cfg, allocation=act.B)
    mpc.set_path(ArcLengthPath.from_points(*demo_paths.scurve()[:1], v_ref=0.4))

    # Without the tau_max box (mpc.yaml), which is tighter than these thrusters at any voltage.
    mpc.tau_max = np.full(3, 1e3)
    mpc.set_thruster_limits(*act.force_limits(25.2))
    high = mpc.wrench_limits()
    mpc.set_thruster_limits(*act.force_limits(20.0))
    low = mpc.wrench_limits()
    assert np.all(low < high)
    mpc.tau_max = np.asarray(cfg["limits"]["tau_max"], dtype=float)

    # Tight limits (a quarter of the 20 V table): forces per thruster stay inside them.
    f_min, f_max = act.force_limits(20.0)
    f_min, f_max = f_min / 4, f_max / 4
    mpc.set_thruster_limits(f_min, f_max)
    opti = mpc.opti
    x, log = run(mpc, F, np.array([0.0, 1.0, 0.0, 0.0, 0.0, 0.0]), 20)
    assert mpc.opti is opti                                   # no rebuild
    for out in log:
        f = np.linalg.solve(act.B, out["tau"])
        assert np.all(f >= f_min - 1e-4) and np.all(f <= f_max + 1e-4)
