#!/usr/bin/env python3
"""
Tests for the decision logic of command_scripts/sysid_run.py (no ROS needed): heading wrap,
quaternion to heading, doublet sequencing, zigzag switching, steady detection, CSV and the
command line.

Run: python -m pytest scripts/sysid/tests/test_sysid_run.py
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "command_scripts"))

import sysid_run as sr  # noqa: E402

DEG = math.pi / 180


# -- heading --------------------------------------------------------------------------------------

@pytest.mark.parametrize("a, expected", [
    (0.0, 0.0), (math.pi / 2, math.pi / 2), (3 * math.pi / 2, -math.pi / 2),
    (-3 * math.pi / 2, math.pi / 2), (5 * math.pi, math.pi), (2 * math.pi + 0.1, 0.1),
])
def test_wrap_angle(a, expected):
    assert abs(abs(sr.wrap_angle(a)) - abs(expected)) < 1e-12
    assert math.isclose(math.cos(sr.wrap_angle(a)), math.cos(expected), abs_tol=1e-12)
    assert -math.pi <= sr.wrap_angle(a) <= math.pi


def test_offset_across_the_wrap():
    psi0, psi = 170 * DEG, -170 * DEG  # 20 deg further counter-clockwise
    assert math.isclose(sr.wrap_angle(psi - psi0), 20 * DEG, abs_tol=1e-12)
    assert math.isclose(sr.wrap_angle(psi0 - psi), -20 * DEG, abs_tol=1e-12)


@pytest.mark.parametrize("deg", [0, 30, 90, 179, -45, -120])
def test_yaw_from_quaternion(deg):
    h = deg * DEG / 2  # pure rotation about z
    assert math.isclose(sr.yaw_from_quaternion(0, 0, math.sin(h), math.cos(h)), deg * DEG,
                        abs_tol=1e-9)


def test_yaw_from_quaternion_ignores_small_roll_and_pitch():
    # 10 deg roll, then 40 deg heading: heading still 40 deg.
    r, y = 10 * DEG / 2, 40 * DEG / 2
    qr = (math.sin(r), 0, 0, math.cos(r))
    qy = (0, 0, math.sin(y), math.cos(y))
    # q = qy * qr (Hamilton product)
    x = qy[3] * qr[0] + qy[0] * qr[3] + qy[1] * qr[2] - qy[2] * qr[1]
    yy = qy[3] * qr[1] - qy[0] * qr[2] + qy[1] * qr[3] + qy[2] * qr[0]
    z = qy[3] * qr[2] + qy[0] * qr[1] - qy[1] * qr[0] + qy[2] * qr[3]
    w = qy[3] * qr[3] - qy[0] * qr[0] - qy[1] * qr[1] - qy[2] * qr[2]
    assert math.isclose(sr.yaw_from_quaternion(x, yy, z, w), 40 * DEG, abs_tol=1e-9)


# -- position relative to the command start -----------------------------------------------------

@pytest.mark.parametrize("dx, dy, psi_deg, axis, level, expected", [
    (2.0, 0.0, 0, 'surge', 175, 2.0),      # 2 m ahead, next segment forward: 2 m further out
    (2.0, 0.0, 0, 'surge', -175, -2.0),    # reverse goes back towards the start
    (0.0, 3.0, 90, 'surge', 225, 3.0),     # heading +y
    (0.0, -1.5, 0, 'sway', 225, 1.5),      # + sway = right = -y at heading 0
    (0.0, -1.5, 0, 'sway', -225, -1.5),
    (1.0, 0.0, 90, 'sway', 225, 1.0),      # heading +y: right is +x
])
def test_ahead_of_start(dx, dy, psi_deg, axis, level, expected):
    assert sr.ahead_of_start(dx, dy, psi_deg * DEG, axis, level) == pytest.approx(expected)


# -- doublet --------------------------------------------------------------------------------------

def test_doublet_steps_without_gap():
    assert sr.doublet_steps(225, 4.0, 0.0) == [
        (0.0, 225, 'thrust_on'), (4.0, -225, 'reverse_on'), (8.0, 0, 'thrust_cut')]


def test_doublet_steps_with_gap_and_negative_start():
    assert sr.doublet_steps(-200, 3.0, 1.5) == [
        (0.0, -200, 'thrust_on'), (3.0, 0, 'pulse_gap'), (4.5, 200, 'reverse_on'),
        (7.5, 0, 'thrust_cut')]


@pytest.mark.parametrize("t, index", [
    (-0.1, 0), (0.0, 0), (3.99, 0), (4.0, 1), (5.49, 1), (5.5, 2), (9.49, 2), (9.5, 3), (99, 3)])
def test_doublet_step_at(t, index):
    steps = sr.doublet_steps(225, 4.0, 1.5)
    assert sr.doublet_step_at(steps, t) == index


# -- zigzag ---------------------------------------------------------------------------------------

def test_turn_direction_matches_the_sign_convention():
    # manual_control yaw + = clockwise = decreasing psi in FLU.
    assert sr.turn_direction(200) == -1
    assert sr.turn_direction(-200) == 1


def test_zigzag_first_switch_is_on_the_side_of_the_turn():
    z = sr.ZigzagLogic(200, 20 * DEG, 4)       # clockwise first: psi decreases
    assert z.update(25 * DEG) is None          # wrong side: no switch
    assert z.update(-19.9 * DEG) is None
    assert z.update(-20 * DEG) == 'reverse'
    assert z.command == -200 and z.reversals == 1
    assert z.update(-27 * DEG) is None         # overshoot, still past -20: no new switch
    assert z.update(19 * DEG) is None
    assert z.update(20.5 * DEG) == 'reverse'
    assert z.command == 200
    assert math.isclose(z.peaks[0], 27 * DEG)


def test_zigzag_left_first():
    z = sr.ZigzagLogic(-150, 10 * DEG, 1)
    assert z.update(-15 * DEG) is None
    assert z.update(10 * DEG) == 'reverse' and z.command == 150
    assert z.update(-10 * DEG) == 'done'
    assert z.reversals == 1 and len(z.peaks) == 1


def simulate_zigzag(yaw, switch_deg, switches, psi0=0.0, dt=0.01, t_max=200.0):
    """Heading with a lagged yaw rate: r' = (K * turn_direction(cmd) - r) / T."""
    z = sr.ZigzagLogic(yaw, switch_deg * DEG, switches)
    psi, r, t = psi0, 0.0, 0.0
    commands = [z.command]
    while t < t_max:
        r += dt * (0.35 * sr.turn_direction(z.command) - r) / 1.5
        psi = sr.wrap_angle(psi + r * dt)
        action = z.update(sr.wrap_angle(psi - psi0))
        if action == 'reverse':
            commands.append(z.command)
        if action == 'done':
            return z, commands, t
        t += dt
    raise AssertionError('zigzag never finished')


@pytest.mark.parametrize("psi0_deg", [0.0, 175.0, -178.0])
def test_zigzag_runs_to_completion_with_lag_and_wrap(psi0_deg):
    z, commands, t = simulate_zigzag(200, 20, 4, psi0=psi0_deg * DEG)
    assert z.reversals == 4
    assert commands == [200, -200, 200, -200, 200]
    assert len(z.peaks) == 4
    assert all(p > 20 * DEG for p in z.peaks)          # the lag overshoots every switch
    assert t < 60


# -- steady detector ------------------------------------------------------------------------------

def feed(detector, speeds, rate=30.0):
    return [detector.update(i / rate, s) for i, s in enumerate(speeds)]


def test_steady_on_a_flat_speed():
    assert feed(sr.SteadyDetector(), [0.3] * 90)[-1]


def test_not_steady_while_accelerating():
    assert not any(feed(sr.SteadyDetector(), [0.3 * (1 - math.exp(-i / 30)) for i in range(90)]))


def test_not_steady_below_min_speed():
    assert not feed(sr.SteadyDetector(min_speed=0.04), [0.02] * 90)[-1]


def test_steady_also_for_negative_speeds():
    assert feed(sr.SteadyDetector(), [-0.25] * 90)[-1]


# -- CSV ------------------------------------------------------------------------------------------

def test_csv_header_and_append(tmp_path):
    path = tmp_path / 's.csv'
    assert sr.append_csv(path, {'maneuver': 'step_coast', 'u': 0.3}) == path
    assert sr.append_csv(path, {'maneuver': 'doublet', 'peak_1': 0.2}) == path
    rows = list(csv.DictReader(path.open()))
    assert list(rows[0]) == sr.CSV_FIELDS
    assert rows[0]['u'] == '0.3' and rows[0]['peak_1'] == ''
    assert rows[1]['maneuver'] == 'doublet' and rows[1]['peak_1'] == '0.2'


def test_csv_with_an_older_header_goes_to_a_new_file(tmp_path):
    path = tmp_path / 's.csv'
    path.write_text('time,axis,level\n1,surge,75\n')
    out = sr.append_csv(path, {'maneuver': 'zigzag'})
    assert out.name == 's_v2.csv'
    assert path.read_text() == 'time,axis,level\n1,surge,75\n'


def test_csv_rejects_unknown_columns(tmp_path):
    with pytest.raises(ValueError):
        sr.append_csv(tmp_path / 's.csv', {'nonsense': 1})


# -- command line ---------------------------------------------------------------------------------

def args(line):
    return sr.parse_args(line.split() + ['--csv', 'x.csv'])


def test_negative_levels_parse():
    a = args('surge -175')
    assert a.levels == [-175]
    a = args('surge 175 --add-yaw -200')
    assert a.levels == [175] and a.add_yaw == -200


def test_both_flips_only_the_main_axis():
    a = args('surge 175 --both --add-yaw -200')
    assert a.levels == [175, -175] and a.add_yaw == -200
    a = args('sway 225 --both --add-yaw 200')
    assert a.levels == [225, -225] and a.add_yaw == 200


def test_levels_in_order_with_both():
    assert args('surge 75 125 --both').levels == [75, -75, 125, -125]
    assert args('surge 275 225 --both --rep 2').levels == [275, -275, 225, -225]


@pytest.mark.parametrize("line", [
    'surge 0', 'surge 401', 'surge 175 --add-yaw 500', 'surge 175 --add-yaw 100 --add-sway 100',
    'doublet sway', 'doublet heave 200', 'doublet sway 0', 'doublet sway 225 --add-yaw 100',
    'doublet sway 225 --pulse 0', 'zigzag 175', 'zigzag 175 200 --both', 'zigzag 175 0',
    'zigzag 175 200 --switches 0', 'zigzag 175 200 --switch-deg 95', 'probe heave',
])
def test_bad_command_lines_are_refused(line):
    with pytest.raises(SystemExit):
        args(line)


def test_doublet_parse():
    a = args('doublet sway 225 --both --rep 2 --set holdout')
    assert a.axis == 'sway' and a.levels == [225, -225]
    assert a.pulse == 4.0 and a.gap == 0.0 and a.rep == 2 and a.set == 'holdout'
    a = args('doublet yaw -200 --pulse 3 --gap 1')
    assert a.axis == 'yaw' and a.levels == [-200] and a.pulse == 3.0 and a.gap == 1.0


def test_zigzag_parse():
    a = args('zigzag 175 200 --max-dist 16')
    assert (a.surge, a.yaw, a.max_dist) == (175, 200, 16.0)
    assert (a.switch_deg, a.switches, a.max_zigzag_s) == (20.0, 4, 60.0)
    assert args('zigzag 175 -200').yaw == -200


def test_existing_defaults_unchanged():
    a = args('surge 175')
    assert (a.plateau, a.window, a.max_hold, a.max_dist, a.min_speed) == (2.0, 2.0, 20.0, 8.0, 0.04)
    assert (a.min_coast, a.max_coast, a.add_s, a.rest) == (6.0, 15.0, 15.0, 20.0)
