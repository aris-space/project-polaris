"""Datum-change logic of the mission manager (mission_model, pure functions, no ROS needed)."""

import math

import pytest

from autonomy_bringup_pkg.mission_model import datum_changed, datum_shift_m

# The two datums of the 2026-12-09 pool test (15:52 bags vs 16:35 bags).
OLD = (47.40494718, 8.63167619, 482.0)
NEW = (47.40496062, 8.63166130, 482.0)


def test_first_datum_always_transforms():
    assert datum_changed(None, NEW)


def test_same_datum_is_ignored():
    assert not datum_changed(NEW, NEW)
    assert not datum_changed(NEW, (NEW[0] + 1e-8, NEW[1], NEW[2] + 0.001))


def test_pool_relock_is_detected_with_the_right_size():
    h, v = datum_shift_m(*OLD, *NEW)
    assert h == pytest.approx(1.87, abs=0.03)  # 1.49 m N, 1.12 m W
    assert v == 0.0
    assert datum_changed(OLD, NEW)


def test_altitude_only_change_is_detected():
    assert datum_changed(NEW, (NEW[0], NEW[1], NEW[2] + 0.5))


def test_shift_is_symmetric():
    a = datum_shift_m(*OLD, *NEW)
    b = datum_shift_m(*NEW, *OLD)
    assert math.isclose(a[0], b[0]) and math.isclose(a[1], b[1])
