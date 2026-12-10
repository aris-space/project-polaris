"""
Actuation chain: MPC wrench tau -> MANUAL_CONTROL values. No ROS.

    tau = [X, Y, N] (FLU)
    -> f = B^-1 tau                force per planar thruster [N]
    -> pwm_i = curve_i(f_i, V)     thrust table at the battery voltage
    -> c_i = (pwm_i - 1500) / 400  normalized thruster output, +-1 (all thrusters symmetric)
    -> a = M^-1 c                  invert the ArduSub mixer: axis commands, +-1 (ArduSub body frame FRD)
    -> MANUAL_CONTROL              +-1000 per axis, heave 500 + 500 a (0..1000, 500 = neutral)

Thruster force <-> PWM from the manufacturer table.

The CSV has one PWM column and one force column per measured voltage (20, 22, 24 V).
At startup a dense table with one column per 0.1 V (the BMS resolution) is built from it in memory,
so at runtime a lookup is: pick the column for the battery voltage, then one interpolation force -> PWM.

Above the last measured voltage (24 V, the T500 rating) the table is extrapolated linearly with the
trend of the last two columns, up to v_max (25.2 V = full 6S). Force limits come from the same curve.
"""

from pathlib import Path

import numpy as np
import yaml

G = 9.80665          # kgf -> N
PWM_NEUTRAL = 1500   # us


class ThrusterCurve:
    def __init__(self, csv_path, v_step=0.1, v_max=25.2):
        with open(csv_path) as f:
            lines = [line.strip() for line in f if line.strip() and not line.startswith("#")]
        header = lines[0].split(",")
        data = np.array([[float(x) for x in line.split(",")] for line in lines[1:]])

        self.pwm = data[:, 0]
        volts_src = np.array([float(h.removeprefix("force_kgf_").removesuffix("V")) for h in header[1:]])
        forces_src = data[:, 1:] * G                       # N, one column per source voltage

        # Dense table: one row per voltage step, linear between the source columns,
        # above the last column linear extrapolation with the slope of the last two columns.
        self.v_min, self.v_max, self.v_step = volts_src[0], v_max, v_step
        self.v_rated = volts_src[-1]
        self.volts = np.round(np.arange(self.v_min, self.v_max + v_step / 2, v_step), 1)
        slope = (forces_src[:, -1] - forces_src[:, -2]) / (volts_src[-1] - volts_src[-2])
        self.table = np.array([
            [np.interp(v, volts_src, row) for row in forces_src] if v <= self.v_rated
            else forces_src[:, -1] + slope * (v - self.v_rated)
            for v in self.volts
        ])

        # Per voltage: the forward (PWM > 1500) and reverse (PWM < 1500) branches, each starting at the
        # deadband edge (force 0), so force -> PWM is a plain interpolation on an increasing curve.
        self._fwd, self._rev = [], []
        for curve in self.table:
            fwd = np.where(curve > 0)[0]
            fwd = np.concatenate([[fwd[0] - 1], fwd])          # add the deadband edge
            rev = np.where(curve < 0)[0]
            rev = np.concatenate([rev, [rev[-1] + 1]])         # add the deadband edge
            self._fwd.append((curve[fwd], self.pwm[fwd]))
            self._rev.append((curve[rev], self.pwm[rev]))

    def _index(self, voltage):
        """Column for a battery voltage, clamped to the table range."""
        v = min(max(voltage, self.v_min), self.v_max)
        return int(round((v - self.v_min) / self.v_step))

    def force_to_pwm(self, force, voltage):
        """Desired thruster force [N] -> PWM [us] at the given battery voltage. Saturates at the table ends."""
        if force == 0:
            return float(PWM_NEUTRAL)
        i = self._index(voltage)
        f_branch, pwm_branch = self._fwd[i] if force > 0 else self._rev[i]
        return float(np.interp(force, f_branch, pwm_branch))

    def force_limits(self, voltage):
        """(max reverse, max forward) force [N] at the given battery voltage."""
        curve = self.table[self._index(voltage)]
        return float(curve.min()), float(curve.max())


# --- Mixer inversion and MANUAL_CONTROL ------------------------------------------------------

# Column order of the ArduSub mixer factors (add_motor_raw_6dof).
MIXER_AXES = ["roll", "pitch", "yaw", "throttle", "forward", "lateral"]
# Field order of /pixhawk/manual_control (see send_6dof_command in ros2_receiver.py).
MANUAL_CONTROL_AXES = ["forward", "lateral", "throttle", "yaw", "roll", "pitch"]
PWM_HALF_RANGE = 400   # us, 1100..1900 around 1500


def pwm_to_normalized(pwm):
    """PWM [us] -> normalized thruster output, +-1 (ArduSub's internal motor units)."""
    return (np.asarray(pwm, dtype=float) - PWM_NEUTRAL) / PWM_HALF_RANGE


def axes_to_manual_control(a):
    """Axis commands {axis: value in +-1} -> MANUAL_CONTROL values in send_6dof_command order.
    All axes +-1000 with 0 = neutral; heave (throttle) 0..1000 with 500 = neutral.
    Assumes JS_GAIN_DEFAULT = 1 (full stick = full thruster range)."""
    out = []
    for axis in MANUAL_CONTROL_AXES:
        v = float(np.clip(a[axis], -1.0, 1.0))
        out.append(int(round(500 + 500 * v)) if axis == "throttle" else int(round(1000 * v)))
    return out


def load_thrusters_config(path):
    """Read thrusters.yaml into a dict."""
    with open(path) as f:
        return yaml.safe_load(f)


class Actuation:
    """Full chain for the planar MPC: tau [X, Y, N] (FLU) + battery voltage -> MANUAL_CONTROL values."""

    def __init__(self, cfg, curves_dir):
        """cfg: dict from thrusters.yaml; curves_dir: folder with the thrust tables."""
        self.motors = sorted(cfg["motors"])
        self.planar = list(cfg["planar_motors"])

        # Mixer M: one row per motor, columns in MIXER_AXES order. c = M a.
        self.M = np.array([cfg["motors"][m]["mixer"] for m in self.motors], dtype=float)

        # Thrust curve per motor (None = no curve yet).
        self.curves = {}
        for m in self.motors:
            name = cfg["motors"][m]["curve"]
            self.curves[m] = ThrusterCurve(Path(curves_dir) / name) if name else None

        # Allocation B (FLU) for the planar motors: tau = B f.
        # Thrust direction from the mixer's forward/lateral factors (here +-1); lateral flips sign from
        # ArduSub's body frame FRD (+right) to FLU (+left). Yaw moment N = x * Fy from the measured
        # position of each lateral thruster (the mixer's yaw factors do not match the geometry).
        # Thrusters without a lateral component are assumed on the centre line (no yaw moment).
        # (Heave would not flip: ArduSub's throttle is +up, unlike FRD z. Not part of planar B.)
        col = {axis: i for i, axis in enumerate(MIXER_AXES)}
        rows = [self.M[self.motors.index(m)] for m in self.planar]
        fx = [r[col["forward"]] for r in rows]
        fy = [0.0 - r[col["lateral"]] for r in rows]       # 0.0 - x avoids printing -0.0
        lateral_x = cfg.get("lateral_x_m") or {}
        lateral = [m for m, f in zip(self.planar, fy) if f != 0.0]

        self.missing = [f"lateral_x_m for motor {m} in thrusters.yaml" for m in lateral if m not in lateral_x]
        self.B = None
        if not self.missing:
            n = [lateral_x[m] * f if f != 0.0 else 0.0 for m, f in zip(self.planar, fy)]
            self.B = np.array([fx, fy, n])

        for m in self.planar:
            if self.curves[m] is None:
                self.missing.append(f"thrust curve for motor {m}")

    @property
    def ready(self):
        return not self.missing

    def allocate(self, tau):
        """tau [X, Y, N] -> force per planar motor [N], as {motor: force}."""
        f = np.linalg.solve(self.B, np.asarray(tau, dtype=float))
        return dict(zip(self.planar, f))

    def force_limits(self, voltage):
        """(f_min, f_max) per planar motor [N] at the battery voltage, in planar_motors order:
        max reverse (< 0) and max forward thrust from each motor's table. For the MPC's constraints."""
        if not self.ready:
            raise RuntimeError("Actuation not configured, missing: " + ", ".join(self.missing))
        lim = np.array([self.curves[m].force_limits(voltage) for m in self.planar])
        return lim[:, 0], lim[:, 1]

    def command(self, tau, voltage):
        """tau [X, Y, N] (FLU) + battery voltage [V] -> (MANUAL_CONTROL values, details for debugging)."""
        if not self.ready:
            raise RuntimeError("Actuation not configured, missing: " + ", ".join(self.missing))

        forces = self.allocate(tau)
        pwm = {m: float(PWM_NEUTRAL) for m in self.motors}              # non-planar motors: neutral
        for m, f in forces.items():
            pwm[m] = self.curves[m].force_to_pwm(f, voltage)

        c = pwm_to_normalized([pwm[m] for m in self.motors])
        a = dict(zip(MIXER_AXES, np.linalg.solve(self.M, c)))           # invert the mixer
        return axes_to_manual_control(a), {"forces": forces, "pwm": pwm, "axes": a}
