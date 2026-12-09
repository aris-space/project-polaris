"""Detect MAVLink streams that arrive much slower than the bridge requested.

MAV_CMD_SET_MESSAGE_INTERVAL is volatile on the FC: a reboot, or ANOTHER ground station
on the same link (QGroundControl through mavlink-router) sending REQUEST_DATA_STREAM,
resets the intervals. QGC's defaults are 2 Hz for RAW_SENSORS and RC_CHANNELS, so on
2026-12-09 the Bar30 (SCALED_PRESSURE2) and SERVO_OUTPUT_RAW dropped from 50 / 10 Hz to
2 Hz for a whole afternoon while ATTITUDE_QUATERNION (in no stream group) stayed at 50 Hz,
so the bridge's attitude-stall check never fired. This monitor measures each requested
stream over a window and reports the ones below a fraction of the requested rate.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple


class StreamRateMonitor:
    """Count arrivals per message name; every ``window_s`` report the streams whose
    measured rate is below ``ratio`` x the requested rate."""

    def __init__(self, expected_hz: Dict[str, float], window_s: float = 5.0, ratio: float = 0.5):
        self.expected_hz = dict(expected_hz)
        self.window_s = float(window_s)
        self.ratio = float(ratio)
        self._counts: Dict[str, int] = {n: 0 for n in self.expected_hz}
        self._window_start: Optional[float] = None

    def note(self, name: str) -> None:
        if name in self._counts:
            self._counts[name] += 1

    def reset(self, now_s: float) -> None:
        """Start a new window (call after (re-)requesting the streams, so they get a full
        window to come back before being judged)."""
        self._counts = {n: 0 for n in self.expected_hz}
        self._window_start = now_s

    def check(self, now_s: float) -> List[Tuple[str, float, float]]:
        """Return [(name, measured_hz, expected_hz)] of slow streams once a full window has
        passed (then a new window starts); [] while the window is still running."""
        if self._window_start is None:
            self.reset(now_s)
            return []
        span = now_s - self._window_start
        if span < self.window_s:
            return []
        slow = []
        for name, want in self.expected_hz.items():
            got = self._counts[name] / span
            if got < self.ratio * want:
                slow.append((name, got, want))
        self.reset(now_s)
        return slow
