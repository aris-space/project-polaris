"""ROS-free logic of the water sound-speed node (tested in test/test_water_math.py)."""
from __future__ import annotations

import json
import math
from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

MODES = ("typed", "keller")
TYPED_T_MIN_C, TYPED_T_MAX_C = -2.0, 30.0


def sound_speed_fresh_water(temp_c: float) -> float:
    """Speed of sound in pure water at 1 atm, Marczak (1997), valid 0–95 °C [m/s].

    Lake water: salinity (< 0.5 PSU) and pressure (10 m: +0.16 m/s) add < 0.5 m/s and are left out.
    """
    t = float(temp_c)
    return (1.402385e3 + 5.038813 * t - 5.799136e-2 * t ** 2 + 3.287156e-4 * t ** 3
            - 1.398845e-6 * t ** 4 + 2.787860e-9 * t ** 5)


def parse_mode(raw) -> str:
    m = str(raw).strip().lower()
    if m not in MODES:
        raise ValueError(f"mode must be one of {MODES}, got '{raw}'")
    return m


def parse_typed_temperature(raw) -> Optional[float]:
    """'' / None -> not set; else a number within TYPED_T_MIN_C..TYPED_T_MAX_C (ValueError otherwise)."""
    if raw is None:
        return None
    s = str(raw).strip().replace(",", ".")
    if s == "":
        return None
    t = float(s)
    if not math.isfinite(t) or not TYPED_T_MIN_C <= t <= TYPED_T_MAX_C:
        raise ValueError(f"temperature {t} °C outside {TYPED_T_MIN_C}..{TYPED_T_MAX_C} °C")
    return t


class InWaterGate:
    """In water = pressure depth >= depth_m. Settled = in water continuously for >= settle_s.

    The Keller temperature is the pressure chip's temperature inside the housing: at the surface it reads warm
    (housing in air / sun) and it follows the water only after minutes (Zermatt 2026-04-29), so only settled
    samples are used.
    """

    def __init__(self, depth_m: float, settle_s: float):
        self.depth_m = float(depth_m)
        self.settle_s = float(settle_s)
        self.depth: Optional[float] = None
        self.since: Optional[float] = None  # time the vehicle went below depth_m (None = not in water)

    def update(self, t: float, depth: float) -> None:
        self.depth = float(depth)
        if self.depth >= self.depth_m:
            if self.since is None:
                self.since = float(t)
        else:
            self.since = None

    def in_water(self) -> bool:
        return self.since is not None

    def settled_for(self, t: float) -> float:
        return 0.0 if self.since is None else max(0.0, float(t) - self.since)

    def settled(self, t: float) -> bool:
        return self.since is not None and self.settled_for(t) >= self.settle_s


class MovingMean:
    """Mean over the samples of the last window_s seconds (by sample time)."""

    def __init__(self, window_s: float):
        self.window_s = float(window_s)
        self.buf: Deque[Tuple[float, float]] = deque()

    def add(self, t: float, v: float) -> None:
        self.buf.append((float(t), float(v)))
        while self.buf and self.buf[0][0] < float(t) - self.window_s:
            self.buf.popleft()

    def mean(self) -> Optional[float]:
        if not self.buf:
            return None
        return sum(v for _, v in self.buf) / len(self.buf)


class DepthProfile:
    """Temperature-vs-depth table (last filtered value per bin) — logged for later analysis, NOT used for c."""

    def __init__(self, bin_m: float = 0.25):
        self.bin_m = float(bin_m)
        self.bins: Dict[int, Tuple[float, int]] = {}

    def add(self, depth: float, temp_c: float) -> None:
        k = int(math.floor(float(depth) / self.bin_m))
        _, n = self.bins.get(k, (0.0, 0))
        self.bins[k] = (float(temp_c), n + 1)

    def table(self) -> List[List[float]]:
        return [[round((k + 0.5) * self.bin_m, 3), round(t, 3), n] for k, (t, n) in sorted(self.bins.items())]


def parse_dvl_sound_speed(get_config_message: str) -> Optional[float]:
    """speed_of_sound from the driver's get_config reply (JSON in Trigger.message)."""
    try:
        cfg = json.loads(get_config_message)
    except (TypeError, ValueError):
        return None
    if not isinstance(cfg, dict):
        return None
    v = cfg.get("speed_of_sound")
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def dvl_needs_write(dvl_c: Optional[float], c: Optional[float], tolerance: float) -> bool:
    """Write when we have a value and the DVL's (read back by get_config) differs by more than the tolerance.

    Unknown DVL value (driver not active / no reply) -> no write: it could not be verified anyway.
    """
    if c is None or dvl_c is None:
        return False
    return abs(float(dvl_c) - round(float(c))) > float(tolerance)
