"""StreamRateMonitor: the 2026-12-09 case (Bar30 + servo outputs reset to 2 Hz by QGC)."""
from mavlink_bridge.stream_rate import StreamRateMonitor

EXPECTED = {"SCALED_PRESSURE2": 50.0, "ATTITUDE_QUATERNION": 50.0, "SERVO_OUTPUT_RAW": 10.0}
FULL = {"SCALED_PRESSURE2": 50, "ATTITUDE_QUATERNION": 50, "SERVO_OUTPUT_RAW": 10}
QGC_RESET = {"SCALED_PRESSURE2": 2, "ATTITUDE_QUATERNION": 50, "SERVO_OUTPUT_RAW": 2}


def _feed(mon, t0, seconds, rates):
    """Feed messages at the given Hz from t0 for `seconds`; return the end time."""
    for name, hz in rates.items():
        for _ in range(int(round(hz * seconds))):
            mon.note(name)
    return t0 + seconds


def test_nothing_reported_before_a_full_window():
    mon = StreamRateMonitor(EXPECTED, window_s=5.0)
    assert mon.check(0.0) == []          # starts the window
    _feed(mon, 0.0, 3.0, {"SCALED_PRESSURE2": 2.0})
    assert mon.check(3.0) == []


def test_all_streams_at_requested_rate_are_fine():
    mon = StreamRateMonitor(EXPECTED, window_s=5.0)
    mon.check(0.0)
    t = _feed(mon, 0.0, 5.0, FULL)
    assert mon.check(t) == []


def test_qgc_reset_case_is_detected():
    mon = StreamRateMonitor(EXPECTED, window_s=5.0)
    mon.check(0.0)
    t = _feed(mon, 0.0, 5.0, QGC_RESET)
    slow = {n: (got, want) for n, got, want in mon.check(t)}
    assert set(slow) == {"SCALED_PRESSURE2", "SERVO_OUTPUT_RAW"}
    assert abs(slow["SCALED_PRESSURE2"][0] - 2.0) < 0.01


def test_reset_gives_a_fresh_window():
    mon = StreamRateMonitor(EXPECTED, window_s=5.0)
    mon.check(0.0)
    _feed(mon, 0.0, 4.0, {"SCALED_PRESSURE2": 2})
    mon.reset(4.0)                        # streams just re-requested
    assert mon.check(8.0) == []           # window not complete yet
    t = _feed(mon, 4.0, 5.0, FULL)
    assert mon.check(t) == []


def test_unknown_names_are_ignored():
    mon = StreamRateMonitor(EXPECTED)
    mon.note("HEARTBEAT")
    mon.check(0.0)
