#!/usr/bin/env python3
"""
End-to-end flow of the Runner in command_scripts/sysid_run.py against a fake node: no ROS, a
first-order vehicle in a thread, times shrunk to fractions of a second. Catches wrong marker
fields, broken sequencing and CSV errors in every mode before they reach the pool.

Run: python -m pytest scripts/sysid/tests/test_sysid_run_flow.py
"""
from __future__ import annotations

import csv
import json
import math
import sys
import threading
import time
from collections import deque
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "command_scripts"))

import sysid_run as sr  # noqa: E402

FAST = ['--auto', '--rest', '0.05', '--no-recorder-check', '--window', '0.4', '--plateau', '0.2',
        '--min-coast', '0.3', '--max-coast', '1.5', '--add-s', '0.6', '--max-hold', '5']


class FakeNode:
    """The attributes and methods of RunnerNode that Runner uses, with a simulated vehicle.

    Steady speeds: u = 0.002 * surge, v = -0.002 * sway, r = -0.002 * yaw (FLU, as the EKF).
    """

    def __init__(self, tau=0.15):
        self.lock = threading.Lock()
        self.command, self.t_command = sr.NEUTRAL, 0.0
        self.streaming, self.claimed = True, True
        self.pilot_mode, self.pilot_override = sr.PILOT_SILENT_MODE, None
        self.mode, self.armed, self.volts = sr.REQUIRED_MODE, True, 23.4
        self.foreign_commands = 0
        self.t_heartbeat = time.monotonic()
        self.odom, self.servo = deque(maxlen=6000), deque(maxlen=5000)
        self.events = []
        self.said = []  # published on /mode_control/current_mode
        self.tau = tau
        self.drift = 0.0  # m/s along x, like a current
        self.state = [0.0] * 6  # u, v, r, x, y, psi
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        time.sleep(0.1)

    def _run(self, dt=0.01):
        while not self._stop.is_set():
            u, v, r, x, y, psi = self.state
            c = self.command
            u += dt * (0.002 * c[0] - u) / self.tau
            v += dt * (-0.002 * c[1] - v) / self.tau
            r += dt * (-0.002 * c[3] - r) / self.tau
            psi = sr.wrap_angle(psi + r * dt)
            x += dt * (u * math.cos(psi) - v * math.sin(psi) + self.drift)
            y += dt * (u * math.sin(psi) + v * math.cos(psi))
            self.state = [u, v, r, x, y, psi]
            now = time.monotonic()
            self.t_heartbeat = now
            self.odom.append((now, u, v, r, x, y, psi))
            pwm = [1500 + 0.4 * c[0], 1500 + 0.4 * c[1], 1500, 1500, 1500, 1500 - 0.4 * c[1]]
            self.servo.append((now, pwm))
            time.sleep(dt)

    def stop(self):
        self._stop.set()
        self._thread.join()

    # Same signatures as RunnerNode.
    def set_command(self, command, event=None, **info):
        with self.lock:
            self.command = tuple(int(c) for c in command)
            self.t_command = time.monotonic()
            if event:
                self.mark(event, **info)

    def mark(self, event, **info):
        self.events.append(json.loads(json.dumps({'event': event, 't_ros': time.time(), **info})))

    def events_acked(self, seconds):
        return True

    def say_pilot_mode(self, mode):
        self.said.append(mode)

    def names(self):
        return [e['event'] for e in self.events]


@pytest.fixture
def node():
    n = FakeNode()
    yield n
    n.stop()


def runner(node, tmp_path, line):
    args = sr.parse_args(line.split() + FAST + ['--csv', str(tmp_path / 'seg.csv')])
    return sr.Runner(node, args), args


def rows(tmp_path):
    return list(csv.DictReader((tmp_path / 'seg.csv').open()))


def test_step_segments_with_both(node, tmp_path):
    r, a = runner(node, tmp_path, 'surge 175 --both')
    for i, level in enumerate(a.levels, 1):
        r.run_segment('surge', level, i, len(a.levels))
    assert node.names() == ['thrust_on', 'steady', 'thrust_cut', 'coast_end'] * 2
    assert [e['level'] for e in node.events if e['event'] == 'thrust_on'] == [175, -175]
    out = rows(tmp_path)
    assert [o['maneuver'] for o in out] == ['step_coast'] * 2
    assert float(out[0]['u']) == pytest.approx(0.35, abs=0.01)
    assert float(out[1]['u']) == pytest.approx(-0.35, abs=0.01)
    assert out[0]['warnings'] == ''


def test_turn_keeps_the_yaw_sign_with_both(node, tmp_path):
    r, a = runner(node, tmp_path, 'surge 175 --both --add-yaw -200')
    for i, level in enumerate(a.levels, 1):
        r.run_segment('surge', level, i, len(a.levels))
    seconds = [e['second'] for e in node.events if e['event'] == 'second_on']
    assert seconds == [['yaw', -200], ['yaw', -200]]
    out = rows(tmp_path)
    assert [o['maneuver'] for o in out] == ['combined'] * 2
    assert all(float(o['r']) > 0.3 for o in out)  # yaw -200 = counter-clockwise = r > 0


def test_sway_with_added_yaw(node, tmp_path):
    r, _ = runner(node, tmp_path, 'sway 225 --add-yaw 200')
    r.run_segment('sway', 225, 1, 1)
    assert node.names() == ['thrust_on', 'steady', 'second_on', 'thrust_cut', 'coast_end']
    out = rows(tmp_path)[0]
    assert float(out['v']) == pytest.approx(-0.45, abs=0.02)
    assert float(out['r']) < -0.3  # still spinning up in this shortened turn


@pytest.mark.parametrize("gap", [0.0, 0.2])
def test_doublet_sequence_and_row(node, tmp_path, gap):
    r, a = runner(node, tmp_path, f'doublet sway 225 --both --pulse 0.6 --gap {gap}')
    for i, level in enumerate(a.levels, 1):
        r.doublet(a.axis, level, i, len(a.levels))
    one = ['thrust_on'] + (['pulse_gap'] if gap else []) + ['reverse_on', 'thrust_cut',
                                                            'coast_end']
    assert node.names() == one * 2
    values = [e['value'] for e in node.events if 'value' in e]
    assert values == ([225] + ([0] if gap else []) + [-225]
                      + [-225] + ([0] if gap else []) + [225])
    cut = [e for e in node.events if e['event'] == 'thrust_cut']
    assert all(e['reason'] == 'done' and e['pulse_s'] == 0.6 for e in cut)
    out = rows(tmp_path)
    assert [o['maneuver'] for o in out] == ['doublet'] * 2
    # sway +225 first: v goes negative (right), then positive.
    assert float(out[0]['peak_1']) < -0.3 and float(out[0]['peak_2']) > 0.2
    assert float(out[1]['peak_1']) > 0.3 and float(out[1]['peak_2']) < -0.2
    assert out[0]['net_disp_m'] != '' and out[0]['net_heading_deg'] != ''


def test_doublet_yaw_has_no_distance_cut(node, tmp_path):
    node.drift = 0.3  # moves the vehicle: a surge or sway doublet would be cut at once
    r, _ = runner(node, tmp_path, 'doublet yaw 200 --pulse 0.5 --max-dist 0.05 --set holdout')
    r.doublet('yaw', 200, 1, 1)
    assert [e['reason'] for e in node.events if e['event'] == 'thrust_cut'] == ['done']
    out = rows(tmp_path)[0]
    assert out['set'] == 'holdout' and float(out['peak_1']) < -0.3


def test_doublet_surge_is_cut_at_max_dist(node, tmp_path):
    r, _ = runner(node, tmp_path, 'doublet surge 200 --pulse 2 --max-dist 0.1')
    r.doublet('surge', 200, 1, 1)
    assert node.names() == ['thrust_on', 'thrust_cut', 'coast_end']
    assert node.events[1]['reason'] == 'max_dist'
    assert 'cut early' in rows(tmp_path)[0]['warnings']


def test_zigzag_reverses_and_finishes(node, tmp_path):
    r, a = runner(node, tmp_path, 'zigzag 175 200 --switch-deg 10 --switches 3 --max-dist 50')
    r.zigzag(a.surge, a.yaw)
    names = node.names()
    assert names[:3] == ['thrust_on', 'steady', 'yaw_on']
    assert names.count('zigzag_reverse') == 3
    assert names[-2:] == ['thrust_cut', 'coast_end']
    rev = [e for e in node.events if e['event'] == 'zigzag_reverse']
    assert [e['yaw_command'] for e in rev] == [-200, 200, -200]
    # +200 turns clockwise: the first switch is at -10 deg.
    assert rev[0]['offset_deg'] <= -10 and rev[1]['offset_deg'] >= 10
    cut = node.events[-2]
    assert cut['reason'] == 'done' and cut['reversals'] == 3
    out = rows(tmp_path)[0]
    assert out['maneuver'] == 'zigzag' and out['reversals'] == '3'
    assert len(json.loads(out['overshoot_deg'])) == 3


def test_zigzag_cut_at_max_dist(node, tmp_path):
    r, a = runner(node, tmp_path, 'zigzag 175 200 --switch-deg 60 --max-dist 0.6')
    r.zigzag(a.surge, a.yaw)
    cut = [e for e in node.events if e['event'] == 'thrust_cut'][0]
    assert cut['reason'] == 'max_dist'
    assert node.command == sr.NEUTRAL


def test_operator_takeover_aborts(node, tmp_path):
    r, _ = runner(node, tmp_path, 'surge 175')
    node.pilot_override = 'MANUAL'
    with pytest.raises(sr.Abort, match='MANUAL'):
        r.run_segment('surge', 175, 1, 1)


def test_hover(node, tmp_path):
    r, _ = runner(node, tmp_path, 'hover 0.3')
    r.hover(0.3)
    assert node.names() == ['hover_start', 'hover_end']


def test_finish_hands_the_joystick_back(node, tmp_path):
    r, _ = runner(node, tmp_path, 'hover 0.1')
    r.finish()
    assert node.said == ['ALT_HOLD'] and node.command == sr.NEUTRAL
    assert not node.streaming and not node.claimed


def test_finish_after_a_takeover_keeps_the_operators_mode(node, tmp_path):
    r, _ = runner(node, tmp_path, 'hover 0.1')
    node.pilot_override = 'MANUAL'  # pilot_mode may be our own SYSID again (race)
    r.finish()
    assert node.said == [] and node.command == sr.NEUTRAL


def test_drift_note(node, tmp_path):
    r, _ = runner(node, tmp_path, 'surge 175')
    assert r.drift_note(1, 'surge', 175) == ''
    o = node.odom[-1]
    r.origin = (o[0], 0, 0, 0, o[4] - 3.0, o[5], 0.0)  # started 3 m behind, heading 0
    note = r.drift_note(2, 'surge', 175)
    assert '3.0 m from the start' in note and '+3.0 m towards' in note
    assert '-3.0 m towards' in r.drift_note(2, 'surge', -175)
    assert 'towards' not in r.drift_note(2, 'yaw', 200)
