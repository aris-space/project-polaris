import json

import pytest

from water_properties_pkg.water_math import (
    DepthProfile, InWaterGate, MovingMean, dvl_needs_write, parse_dvl_sound_speed, parse_mode,
    parse_typed_temperature, sound_speed_fresh_water,
)


@pytest.mark.parametrize("t, c", [(0.0, 1402.39), (4.0, 1421.62), (10.0, 1447.27), (20.0, 1482.34)])
def test_marczak_table_values(t, c):
    # pure-water reference values (Marczak 1997 / Del Grosso & Mader), within 0.1 m/s
    assert sound_speed_fresh_water(t) == pytest.approx(c, abs=0.1)


def test_parse_mode():
    assert parse_mode(" Keller ") == "keller"
    assert parse_mode("typed") == "typed"
    with pytest.raises(ValueError):
        parse_mode("auto")


def test_parse_typed_temperature():
    assert parse_typed_temperature("") is None
    assert parse_typed_temperature(None) is None
    assert parse_typed_temperature("3,4") == pytest.approx(3.4)
    assert parse_typed_temperature("4.0") == pytest.approx(4.0)
    for bad in ("abc", "45", "-5", "nan"):
        with pytest.raises(ValueError):
            parse_typed_temperature(bad)


def test_in_water_gate_settle_and_leave():
    g = InWaterGate(0.5, 60.0)
    g.update(0.0, 0.14)              # floating at the surface: not "in water" for the Keller
    assert not g.in_water()
    g.update(10.0, 0.8)
    assert g.in_water() and not g.settled(30.0)
    g.update(50.0, 1.0)
    assert g.settled_for(70.0) == pytest.approx(60.0) and g.settled(70.0)
    g.update(80.0, 0.2)              # back at the surface: gate resets
    assert not g.in_water() and not g.settled(200.0)
    g.update(90.0, 0.9)
    assert not g.settled(140.0) and g.settled(150.0)


def test_moving_mean_window():
    m = MovingMean(30.0)
    assert m.mean() is None
    m.add(0.0, 2.0)
    m.add(10.0, 4.0)
    assert m.mean() == pytest.approx(3.0)
    m.add(45.0, 6.0)                 # first two samples are older than 30 s
    assert m.mean() == pytest.approx(6.0)


def test_depth_profile_bins():
    p = DepthProfile(0.25)
    p.add(0.6, 2.2)
    p.add(0.7, 2.1)
    p.add(1.1, 1.8)
    assert p.table() == [[0.625, 2.1, 2], [1.125, 1.8, 1]]


def test_parse_dvl_sound_speed():
    msg = json.dumps({"speed_of_sound": 1475.0, "acoustic_enabled": True})
    assert parse_dvl_sound_speed(msg) == 1475.0
    assert parse_dvl_sound_speed("not json") is None
    assert parse_dvl_sound_speed(json.dumps({"x": 1})) is None


def test_dvl_needs_write():
    assert dvl_needs_write(1500.0, 1421.6, 1.0)        # driver default -> write
    assert not dvl_needs_write(1422.0, 1421.6, 1.0)    # round(1421.6) = 1422
    assert not dvl_needs_write(None, 1421.6, 1.0)      # unknown: cannot verify, no write
    assert not dvl_needs_write(1500.0, None, 1.0)      # no water value yet
