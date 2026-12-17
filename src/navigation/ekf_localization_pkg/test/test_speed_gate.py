"""SpeedGate: the 2026-12-16 runaway must trip, the short spikes of healthy runs must not."""
import math

from ekf_localization_pkg.speed_gate import SpeedGate

DT = 1.0 / 30.0


def _feed(g, speed, t, seconds):
    """Feed a constant forward speed at 30 Hz; return (end time, last update() result)."""
    ok = None
    for _ in range(int(round(seconds / DT))):
        ok = g.update((speed, 0.0, 0.0), t)
        t += DT
    return t, ok


def _healthy():
    g = SpeedGate()
    t, _ = _feed(g, 0.4, 100.0, 2.2)
    assert g.healthy
    return g, t


def test_startup_needs_two_good_seconds():
    g = SpeedGate()
    assert not g.healthy and g.reason
    t, ok = _feed(g, 0.0, 0.0, 1.5)
    assert ok and not g.healthy and not g.tripped
    _feed(g, 0.0, t, 0.7)
    assert g.healthy and g.reason == ""


def test_short_spike_drops_samples_but_does_not_trip():
    g, t = _healthy()
    t, ok = _feed(g, 3.67, t, 0.15)      # simulation_run_1_2026_10_21
    assert ok is False
    assert g.healthy and not g.tripped
    assert g.update((0.4, 0.0, 0.0), t)


def test_runaway_trips_once_and_recovers_after_two_seconds():
    g, t = _healthy()
    t, _ = _feed(g, 40.0, t, 10.0)
    assert g.tripped and not g.healthy and g.n_trips == 1
    assert "40.0 m/s" in g.reason
    t, ok = _feed(g, 0.4, t, 1.5)
    assert ok and g.tripped and not g.healthy
    _feed(g, 0.4, t, 0.7)
    assert g.healthy and not g.tripped


def test_flicker_around_the_limit_trips():
    g, t = _healthy()
    for i in range(40):
        g.update((40.0 if i % 2 else 0.4, 0.0, 0.0), t)
        t += DT
    assert g.tripped


def test_isolated_spikes_do_not_add_up():
    g, t = _healthy()
    for _ in range(10):
        t, _ = _feed(g, 5.0, t, 0.1)
        t, _ = _feed(g, 0.4, t, 0.8)
    assert g.healthy and g.n_trips == 0


def test_bad_from_the_first_sample():
    g = SpeedGate()                      # simulation_run_bag_02
    _feed(g, 1300.0, 0.0, 1.0)
    assert g.tripped and not g.healthy


def test_uses_all_axes_and_rejects_nan():
    g = SpeedGate()
    assert not g.update((2.0, 2.0, 2.0), 0.0)
    assert not g.update((math.nan, 0.0, 0.0), DT)
    assert not g.update((0.0, 0.0, math.inf), 2 * DT)


def test_gap_restarts_the_timers():
    g, t = _healthy()
    g.update((5.0, 0.0, 0.0), t)
    g.update((5.0, 0.0, 0.0), t + 10.0)
    assert not g.tripped


def test_reset_and_disabled():
    g, t = _healthy()
    g.reset()
    assert not g.healthy and g.speed is None
    g = SpeedGate(max_speed=0.0)
    assert g.update((1300.0, 0.0, 0.0), 0.0) and g.healthy
