#!/usr/bin/env python3
"""
Sysid runner for surge, sway and yaw: step -> wait for steady speed -> plateau -> coast-down.

The vehicle must already be ARMED and in ALT_HOLD, with AHLD_MANYW = 1 (open-loop yaw in depth
hold). The script never arms and never changes the flight mode. Plan for the pool session:
scripts/sysid/pool_plan_2026-12-18.md.

One segment:
    rest        neutral; the operator confirms with Enter
    thrust_on   constant command on one axis
    steady      the EKF speed has been flat over the last --window seconds
    (second_on  only with --add-yaw / --add-sway: second axis added, held --add-s seconds)
    thrust_cut  --plateau seconds after 'steady': all axes neutral, start of the coast-down
    coast_end   speed below 10 % of the plateau, at least --min-coast seconds after the cut

Every marker is JSON on /sysid/event; its t_ros field is the time it was sent. The topic is reliable
and transient local, so a recorder that discovers a new runner late still gets the first markers,
and 'mark' waits until the recorder has confirmed (about 3 s). Plateau averages are printed after
each segment and appended to one CSV for all maneuvers. If the speed never gets flat, thrust is cut after --max-hold seconds or
--max-dist metres and the segment is marked steady=false.

Doublet (doublet <axis> <level>): from rest, +level for --pulse s, neutral for --gap s, -level for
--pulse s, then the same coast-down as a segment. Markers: thrust_on, pulse_gap (only with
--gap > 0), reverse_on, thrust_cut, coast_end. --both runs a second doublet that starts with
-level. Surge and sway are cut early at --max-dist.

Zigzag (zigzag <surge_level> <yaw_level>): surge to steady speed as in a segment, then --plateau s,
then the heading psi0 is stored and yaw_level is added. Each time the heading is --switch-deg away
from psi0 in the direction of the current turn, the yaw command is reversed (marker
zigzag_reverse). After --switches reversals, thrust is cut when the heading next reaches the switch
angle, or earlier at --max-zigzag-s or --max-dist, then the coast-down. The zigzag covers about
10 m: start at one pool end, facing down the pool, with --max-dist 16.

Sharing /pixhawk/manual_control with the joystick: the joystick nodes publish neutral at 20 Hz
whenever the flight mode is theirs, which would alternate with the commands sent here. They only
listen to /mode_control/current_mode, so this script publishes 'SYSID' there to silence them, and
publishes the real mode again when it ends. The bridge follows the Pixhawk heartbeat and is not
affected.

The run aborts to neutral on: Ctrl-C, lost terminal, disarm, flight mode no longer ALT_HOLD, any
mode change from the joystick (including L3/R3 emergency disarm), no Pixhawk heartbeat for 4 s, or
EKF data older than 1 s. The sticks do nothing during a run: take over with a mode change. After
such a takeover the operator's mode stands; otherwise the real mode is handed back at the end.

Signs are those of manual_control: sway + = right, yaw + = clockwise. The EKF is FLU, so a positive
sway or yaw command gives a NEGATIVE v or r.

Examples:
    python3 sysid_run.py surge 75 125 175 225 275 --both    # +75, -75, +125, -125, ...
    python3 sysid_run.py yaw 125 175 225 300 --both
    python3 sysid_run.py surge 175 --add-yaw 200            # constant-speed turn
    python3 sysid_run.py probe sway                         # dead band: small steps from rest
    python3 sysid_run.py hover 60                           # neutral, depth hold only
    python3 sysid_run.py mark validation_start              # marker only, joystick stays active
    python3 sysid_run.py doublet sway 225 --both            # +225/-225, then -225/+225
    python3 sysid_run.py zigzag 175 200 --max-dist 16       # from one pool end
"""

import argparse
import csv
import json
import math
import signal
import statistics
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

NEUTRAL = (0, 0, 500, 0, 0, 0)
AXES = {'surge': 0, 'sway': 1, 'yaw': 3}  # index in manual_control
SPEED_KEY = {'surge': 'u', 'sway': 'v', 'yaw': 'r'}
COMMAND_CAP = 400
PUBLISH_HZ = 20.0
ODOM_STALE_S = 1.0
HEARTBEAT_STALE_S = 4.0
PILOT_SILENT_MODE = 'SYSID'
REQUIRED_MODE = 'ALT_HOLD'
# Plateau means above these are printed as warnings (m/s, m/s, rad/s).
OFF_AXIS_LIMIT = {'u': 0.05, 'v': 0.05, 'r': 0.05}
LATERAL_CHANNELS = (1, 5)  # MOT_2, MOT_6 in servo_output_raw
SPEED_COL = {'surge': 1, 'sway': 2, 'yaw': 3}  # column in the odometry buffer
# Sign of the EKF speed (FLU) for a positive manual_control command (sway + = right, yaw + = CW).
RESPONSE_SIGN = {'surge': 1, 'sway': -1, 'yaw': -1}
# One summary file for all maneuvers; columns a maneuver does not use stay empty.
CSV_FIELDS = ['time', 'maneuver', 'axis', 'level', 'second', 'rep', 'set', 'steady',
              'u', 'v', 'r', 'std_u', 'std_v', 'std_r', 'pwm', 'volts', 'hold_s', 'dist_m',
              'peak_1', 'peak_2', 'net_disp_m', 'net_heading_deg', 'reversals', 'overshoot_deg',
              'warnings']


class Abort(Exception):
    """Stop the run: neutral command, joystick handed back."""


class SteadyDetector:
    """Speed is steady when the means of the two halves of the last `window` seconds agree.

    The allowed difference is the larger of `abs_tol` and `rel_tol` times the mean. Speeds below
    `min_speed` never count, so a vehicle that has not started moving is not 'steady'.
    """

    def __init__(self, window=2.0, rel_tol=0.02, abs_tol=0.005, min_speed=0.05):
        self.window, self.rel_tol, self.abs_tol = window, rel_tol, abs_tol
        self.min_speed = min_speed
        self.buf = deque()
        self.t_first = None

    def update(self, t, speed):
        if self.t_first is None:
            self.t_first = t
        self.buf.append((t, speed))
        while self.buf and self.buf[0][0] < t - self.window:
            self.buf.popleft()
        if t - self.t_first < self.window:
            return False
        mid = t - self.window / 2
        old = [s for ti, s in self.buf if ti < mid]
        new = [s for ti, s in self.buf if ti >= mid]
        if len(old) < 5 or len(new) < 5:
            return False
        m_old, m_new = statistics.fmean(old), statistics.fmean(new)
        mean = abs(m_old + m_new) / 2
        return mean >= self.min_speed and \
            abs(m_new - m_old) <= max(self.abs_tol, self.rel_tol * mean)


# -- pure decision logic (tested in scripts/sysid/tests/test_sysid_run.py) ---------------------

def wrap_angle(a):
    """Angle in [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(x, y, z, w):
    """Heading psi about +z (FLU/ENU: counter-clockwise positive) from an orientation quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def ahead_of_start(dx, dy, psi, axis, level):
    """How far (dx, dy) lies in the direction a surge or sway command `level` will move the vehicle
    at heading psi (FLU/ENU). Positive: the vehicle is already that far out on that side."""
    if axis == 'surge':
        ex, ey = math.cos(psi), math.sin(psi)       # body +x
    else:
        ex, ey = math.sin(psi), -math.cos(psi)      # sway + = right = body -y
    return (1 if level > 0 else -1) * (dx * ex + dy * ey)


def doublet_steps(level, pulse, gap):
    """Command steps of one doublet: [(start time from thrust_on [s], command, event)].

    The last step is the cut. The gap step exists only for gap > 0.
    """
    steps = [(0.0, level, 'thrust_on')]
    t = pulse
    if gap > 0:
        steps.append((t, 0, 'pulse_gap'))
        t += gap
    steps.append((t, -level, 'reverse_on'))
    steps.append((t + pulse, 0, 'thrust_cut'))
    return steps


def doublet_step_at(steps, t):
    """Index of the step active t seconds after thrust_on."""
    return max(i for i, (t0, _, _) in enumerate(steps) if t >= t0 or i == 0)


def turn_direction(yaw_command):
    """Sign of the heading change a yaw command gives: + = clockwise in manual_control, which is
    a DECREASING psi in FLU."""
    return -1 if yaw_command > 0 else 1


class ZigzagLogic:
    """When to reverse the yaw command in a zigzag.

    update() takes the heading offset from psi0 (wrapped, rad). The command is reversed each time
    the offset reaches switch_rad in the direction of the current turn. After `switches` reversals
    the next such crossing ends the zigzag. For every reversal, the furthest the heading went past
    psi0 in the old direction is kept (overshoot = that peak minus the switch angle).
    """

    def __init__(self, yaw_command, switch_rad, switches):
        self.command, self.switch_rad, self.switches = yaw_command, switch_rad, switches
        self.reversals = 0
        self.peaks = []      # rad, one per reversal
        self._old_dir = None
        self._peak = 0.0

    def update(self, offset):
        """Returns 'reverse' (self.command is now reversed), 'done' or None."""
        if self._old_dir is not None:
            self._peak = max(self._peak, self._old_dir * offset)
        if turn_direction(self.command) * offset < self.switch_rad:
            return None
        if self._old_dir is not None:
            self.peaks.append(self._peak)
        if self.reversals >= self.switches:
            return 'done'
        self._old_dir = turn_direction(self.command)
        self._peak = self._old_dir * offset
        self.command = -self.command
        self.reversals += 1
        return 'reverse'


def csv_path_for(path):
    """`path`, or a sibling `<stem>_v2.csv` if `path` already has a different header."""
    if path.exists():
        with path.open() as fh:
            header = fh.readline().strip().split(',')
        if header != CSV_FIELDS:
            return path.with_name(f'{path.stem}_v2{path.suffix}')
    return path


def append_csv(path, row):
    """Append one summary row; unknown keys are an error, missing ones stay empty."""
    path = csv_path_for(path)
    new = not path.exists()
    with path.open('a', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_FIELDS, restval='')
        if new:
            w.writeheader()
        w.writerow(row)
    return path


def make_node():
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from mavros_msgs.msg import State
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    # Transient local: a recorder that matches this new node a moment late still gets the first
    # markers (a 'mark' sent right after start was lost otherwise). Also compatible with volatile
    # subscribers, and with the latched /mode_control/current_mode of newer mode_control_node.
    latched = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    from std_msgs.msg import Int16MultiArray, String

    class RunnerNode(Node):
        def __init__(self):
            super().__init__('sysid_run')
            self.lock = threading.Lock()
            self.command, self.t_command = NEUTRAL, 0.0
            self.streaming = False
            self.odom = deque(maxlen=6000)   # (t, u, v, r, x, y, psi)
            self.servo = deque(maxlen=5000)  # (t, [6 x pwm])
            self.foreign_commands = 0
            self.mode, self.armed, self.volts = None, None, None
            self.pilot_mode = None
            self.pilot_override = None  # first non-SYSID mode message while streaming
            self.t_heartbeat = 0.0
            self.claimed = False
            self.cmd_pub = self.create_publisher(Int16MultiArray, '/pixhawk/manual_control', 10)
            self.event_pub = self.create_publisher(String, '/sysid/event', latched)
            self.mode_pub = self.create_publisher(
                String, '/mode_control/current_mode',
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(Odometry, '/odometry/filtered/local', self._odom, 10)
            self.create_subscription(Int16MultiArray, '/pixhawk/servo_output_raw', self._servo, 50)
            self.create_subscription(State, '/pixhawk/heartbeat', self._heartbeat, 10)
            self.create_subscription(DiagnosticArray, '/diagnostics', self._diag, 10)
            self.create_subscription(Int16MultiArray, '/pixhawk/manual_control', self._foreign, 10)
            self.create_subscription(String, '/mode_control/current_mode', self._pilot_mode, 10)
            # Steady clock: a wall-clock step (time sync) must not stall the command stream.
            self.create_timer(1.0 / PUBLISH_HZ, self._tick,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.create_timer(0.5, self._keep_pilot_silent,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))

        def _odom(self, m):
            tw, p, q = m.twist.twist, m.pose.pose.position, m.pose.pose.orientation
            self.odom.append((time.monotonic(), tw.linear.x, tw.linear.y, tw.angular.z, p.x, p.y,
                              yaw_from_quaternion(q.x, q.y, q.z, q.w)))

        def _servo(self, m):
            self.servo.append((time.monotonic(), list(m.data)))

        def _heartbeat(self, m):
            self.mode, self.armed = m.mode, m.armed
            self.t_heartbeat = time.monotonic()

        def _diag(self, m):
            for s in m.status:
                if s.name == 'Battery: Voltage':
                    for kv in s.values:
                        if kv.key == 'voltage':
                            try:
                                self.volts = float(kv.value.strip().rstrip('Vv'))
                            except ValueError:
                                pass

        def _foreign(self, m):
            # This also receives our own messages. While streaming, anything that differs from the
            # current command (after a short grace for messages in flight) came from someone else.
            if not self.streaming or (tuple(m.data) != self.command and
                                      time.monotonic() - self.t_command > 0.3):
                self.foreign_commands += 1

        def _pilot_mode(self, m):
            self.pilot_mode = m.data
            # Latched: our own SYSID repeat can arrive right after a joystick mode message.
            if self.streaming and m.data != PILOT_SILENT_MODE and self.pilot_override is None:
                self.pilot_override = m.data

        def _publish(self):
            msg = Int16MultiArray()
            msg.data = list(self.command)
            self.cmd_pub.publish(msg)

        def _tick(self):
            with self.lock:
                if self.streaming:
                    self._publish()

        def set_command(self, command, event=None, **info):
            """Change the command, publish it at once, and publish the marker with it."""
            with self.lock:
                self.command = tuple(int(c) for c in command)
                self.t_command = time.monotonic()
                if self.streaming:
                    self._publish()
                if event:
                    self.mark(event, **info)

        def mark(self, event, **info):
            now = self.get_clock().now().nanoseconds * 1e-9
            self.event_pub.publish(String(data=json.dumps({'event': event, 't_ros': now, **info})))
            print(f'  [{event}]', flush=True)

        def _keep_pilot_silent(self):
            if self.claimed and self.pilot_mode == PILOT_SILENT_MODE:
                self.say_pilot_mode(PILOT_SILENT_MODE)

        def say_pilot_mode(self, mode):
            self.mode_pub.publish(String(data=mode))

        def events_acked(self, seconds):
            """True once every subscriber (the recorder) has confirmed all markers."""
            return self.event_pub.wait_for_all_acked(Duration(seconds=seconds))

    # No rclpy signal handlers: Ctrl-C must leave the context alive to send neutral.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    return rclpy, RunnerNode()


class Runner:
    def __init__(self, node, args):
        self.node, self.args = node, args
        self.segment = {}
        self.origin = None  # odometry row where this command line started

    # -- checks -------------------------------------------------------------------------------

    def check(self):
        n = self.node
        if not n.armed:
            raise Abort('vehicle is not armed')
        if n.mode != REQUIRED_MODE:
            raise Abort(f'flight mode is {n.mode}, not {REQUIRED_MODE}')
        if time.monotonic() - n.t_heartbeat > HEARTBEAT_STALE_S:
            raise Abort('no Pixhawk heartbeat')
        if n.claimed and (n.pilot_mode != PILOT_SILENT_MODE or n.pilot_override):
            raise Abort(f'joystick took over (mode {n.pilot_override or n.pilot_mode})')
        if n.streaming and n.foreign_commands >= 3:
            raise Abort('another node is publishing /pixhawk/manual_control')
        if not n.odom or time.monotonic() - n.odom[-1][0] > ODOM_STALE_S:
            raise Abort('EKF odometry is stale')

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check()
            time.sleep(0.02)

    def start(self):
        n = self.node
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not (n.mode and n.odom and n.servo and n.volts):
            time.sleep(0.05)
        for name, value in (('EKF odometry', n.odom), ('servo_output_raw', n.servo),
                            ('heartbeat', n.mode)):
            if not value:
                raise Abort(f'no {name} received')
        if not n.volts:
            print('WARNING: no battery voltage on /diagnostics; thrust cannot be reconstructed.')
        self.require_recorder()
        self.check()

        # Silence the joystick nodes: repeat the message until nobody has sent a command for 0.5 s.
        # A node that is not discovered yet misses the first ones. The gap without commands stays
        # well below ArduSub's 3 s pilot-input failsafe.
        deadline = time.monotonic() + 8.0
        quiet_since, seen = time.monotonic(), n.foreign_commands
        while time.monotonic() - quiet_since < 0.5 or n.pilot_mode != PILOT_SILENT_MODE:
            if time.monotonic() > deadline:
                raise Abort('another node keeps publishing /pixhawk/manual_control')
            n.claimed = True
            n.say_pilot_mode(PILOT_SILENT_MODE)
            time.sleep(0.1)
            if n.foreign_commands != seen:
                quiet_since, seen = time.monotonic(), n.foreign_commands
        n.foreign_commands = 0
        n.pilot_override = None
        self.origin = n.odom[-1]
        n.streaming = True
        self.wait(1.0)
        print(f'Ready. Battery {n.volts} V, servo rate {self.servo_rate():.0f} Hz.')

    def require_recorder(self):
        if self.args.no_recorder_check:
            return
        deadline = time.monotonic() + 3.0
        while self.node.event_pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise Abort('nobody subscribes to /sysid/event: is the recording running?')
            time.sleep(0.1)

    def servo_rate(self):
        s = list(self.node.servo)
        return (len(s) - 1) / (s[-1][0] - s[0][0]) if len(s) > 2 else 0.0

    def finish(self):
        """Neutral, then hand the stick back. Safe to call at any time."""
        n = self.node
        n.set_command(NEUTRAL)
        time.sleep(0.3)
        # After a joystick mode change, the mode the operator chose stands.
        if n.claimed and n.pilot_mode == PILOT_SILENT_MODE and not n.pilot_override:
            n.say_pilot_mode(n.mode or REQUIRED_MODE)
            time.sleep(0.3)
        n.streaming = False
        n.claimed = False
        time.sleep(0.2)

    # -- pieces of a segment ------------------------------------------------------------------

    def ask(self, text):
        """Wait for Enter while the checks keep running (neutral is streamed in the background)."""
        if self.args.auto:
            self.wait(self.args.rest)
            return True
        answer = []
        reader = threading.Thread(target=lambda: answer.append(sys.stdin.readline()), daemon=True)
        print(f'{text}  [Enter = go, s = skip, q = quit] ', end='', flush=True)
        reader.start()
        while reader.is_alive():
            self.check()
            time.sleep(0.05)
        key = answer[0].strip().lower() if answer and answer[0] else 'q'
        if key == 'q':
            raise Abort('stopped by the operator')
        return key != 's'

    def mean_odom(self, t0, t1):
        rows = [o for o in list(self.node.odom) if t0 <= o[0] <= t1]
        if not rows:
            return {k: float('nan') for k in ('u', 'v', 'r')}, {}
        cols = {k: [o[i] for o in rows] for k, i in (('u', 1), ('v', 2), ('r', 3))}
        return ({k: statistics.fmean(c) for k, c in cols.items()},
                {k: statistics.pstdev(c) for k, c in cols.items()})

    def mean_servo(self, t0, t1):
        rows = [p for t, p in list(self.node.servo) if t0 <= t <= t1]
        return [round(statistics.fmean(c), 1) for c in zip(*rows)] if rows else []

    def hold_until_steady(self, axis, min_speed):
        """Returns (time of steady or None, reason)."""
        n, a = self.node, self.args
        col = {'surge': 1, 'sway': 2, 'yaw': 3}[axis]
        detector = SteadyDetector(window=a.window, min_speed=min_speed)
        t0, x0, y0 = time.monotonic(), n.odom[-1][4], n.odom[-1][5]
        last = None
        while True:
            self.check()
            o = n.odom[-1]
            if o[0] != last:
                last = o[0]
                # Skip the first second: thrusters spin up, speed is still near zero.
                if o[0] - t0 > 1.0 and detector.update(o[0], o[col]):
                    return time.monotonic(), 'steady'
            if time.monotonic() - t0 > a.max_hold:
                return None, 'max_hold'
            if axis != 'yaw' and math.hypot(o[4] - x0, o[5] - y0) > a.max_dist:
                return None, 'max_dist'
            time.sleep(0.005)

    def coast(self, axis, plateau_speed):
        col = {'surge': 1, 'sway': 2, 'yaw': 3}[axis]
        t0 = time.monotonic()
        while True:
            self.check()
            t = time.monotonic() - t0
            if t > self.args.max_coast:
                break
            if t > self.args.min_coast and \
                    abs(self.node.odom[-1][col]) < 0.1 * abs(plateau_speed):
                break
            time.sleep(0.02)
        self.node.mark('coast_end', **self.segment)
        return t0, time.monotonic()

    # -- runs ---------------------------------------------------------------------------------

    def run_segment(self, axis, level, index, total):
        n, a = self.node, self.args
        second = next(((ax, c) for ax, c in (('yaw', a.add_yaw), ('sway', a.add_sway)) if c), None)
        self.segment = {'maneuver': 'combined' if second else 'step_coast', 'axis': axis,
                        'level': level, 'second': second, 'rep': a.rep, 'set': a.set}
        label = f'{axis} {level:+d}' + (f' + {second[0]} {second[1]:+d}' if second else '')
        if not self.ask(f'\n({index}/{total}) {label}: at rest, clear, tether slack?'
                        f'{self.drift_note(index, axis, level)}'):
            return
        self.require_recorder()
        command = list(NEUTRAL)
        command[AXES[axis]] = level
        start = n.odom[-1]
        n.set_command(command, 'thrust_on', **self.segment)
        t_on = time.monotonic()
        t_steady, reason = self.hold_until_steady(axis, a.min_speed)
        if t_steady:
            n.mark('steady', **self.segment)
        else:
            print(f'  speed never got flat: cut on {reason}')

        if t_steady and second:
            self.wait(a.plateau)
            command[AXES[second[0]]] = second[1]
            n.set_command(command, 'second_on', **self.segment)
            self.hold_with_distance(a.add_s, start)
            t_from = time.monotonic() - min(5.0, a.add_s / 2)  # average the end of the turn
        else:
            if t_steady:
                self.hold_with_distance(a.plateau, start)
            t_from = (t_steady or time.monotonic()) - a.window

        t_cut = time.monotonic()
        mean, std = self.mean_odom(t_from, t_cut)
        pwm = self.mean_servo(t_from, t_cut)
        travelled = math.hypot(n.odom[-1][4] - start[4], n.odom[-1][5] - start[5])
        n.set_command(NEUTRAL, 'thrust_cut', steady=bool(t_steady), reason=reason,
                      hold_s=round(t_cut - t_on, 2), **self.segment)
        key = SPEED_KEY[axis]
        c0, c1 = self.coast(axis, mean[key])
        self.report(label, axis, second, mean, std, pwm, bool(t_steady), t_cut - t_on, travelled,
                    c0, c1)

    def hold_with_distance(self, seconds, start):
        """Hold the current command; True if --max-dist was reached (cut early)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check()
            if self.distance_from(start) > self.args.max_dist:
                print('  --max-dist reached: cutting early')
                return True
            time.sleep(0.02)
        return False

    def drift_note(self, index, axis, level):
        """From the 2nd segment on: where the vehicle is relative to where the command started."""
        if index < 2 or self.origin is None:
            return ''
        o = self.node.odom[-1]
        note = f' ({self.distance_from(self.origin):.1f} m from the start of this command'
        if axis != 'yaw':
            ahead = ahead_of_start(o[4] - self.origin[4], o[5] - self.origin[5], o[6], axis, level)
            note += f', {ahead:+.1f} m towards where this segment goes'
        return note + ')'

    def distance_from(self, start):
        o = self.node.odom[-1]
        return math.hypot(o[4] - start[4], o[5] - start[5])

    def coast_warnings(self, c0, c1):
        coast_pwm = [p for t, p in list(self.node.servo) if c0 + 0.5 <= t <= c1]
        if any(abs(p[c] - 1500) > 5 for p in coast_pwm for c in (0,) + LATERAL_CHANNELS):
            return ['surge/lateral thrusters ran during the coast: is AHLD_MANYW = 1?']
        return []

    def write_row(self, warnings, **fields):
        for w in warnings:
            print(f'  WARNING: {w}')
        row = {'time': datetime.now().isoformat(timespec='seconds'),
               'maneuver': self.segment.get('maneuver'), 'rep': self.args.rep,
               'set': self.args.set, 'volts': self.node.volts, **fields,
               'warnings': '; '.join(warnings)}
        path = append_csv(self.args.csv, row)
        if path != self.args.csv:
            print(f'  ({self.args.csv.name} has an older header: rows go to {path.name})')

    def report(self, label, axis, second, mean, std, pwm, steady, hold, dist, c0, c1):
        key = SPEED_KEY[axis]
        print(f'  {label}: {key} = {mean[key]:+.3f} (std {std.get(key, float("nan")):.3f}), '
              f'others ' + ', '.join(f'{k} {mean[k]:+.3f}' for k in mean if k != key) +
              f' | PWM {pwm} | {self.node.volts} V | hold {hold:.1f} s, {dist:.1f} m, '
              f'coast {c1 - c0:.1f} s')
        warnings = [] if steady else ['NOT STEADY']
        if not second:
            warnings += [f'off-axis {k} = {mean[k]:+.3f}' for k in mean
                         if k != key and abs(mean[k]) > OFF_AXIS_LIMIT[k]]
        warnings += self.coast_warnings(c0, c1)
        self.write_row(warnings, axis=axis, level=self.segment['level'], second=second,
                       steady=steady, **{k: round(v, 4) for k, v in mean.items()},
                       **{f'std_{k}': round(v, 4) for k, v in std.items()}, pwm=pwm,
                       hold_s=round(hold, 2), dist_m=round(dist, 2))

    def odom_rows(self, t0, t1):
        return [o for o in list(self.node.odom) if t0 <= o[0] <= t1]

    def doublet(self, axis, level, index, total):
        """+level, (gap), -level, coast. See the module docstring."""
        n, a = self.node, self.args
        self.segment = {'maneuver': 'doublet', 'axis': axis, 'level': level, 'pulse_s': a.pulse,
                        'gap_s': a.gap, 'rep': a.rep, 'set': a.set}
        label = f'doublet {axis} {level:+d}/{-level:+d}'
        if not self.ask(f'\n({index}/{total}) {label}: at rest, clear, tether slack?'
                        f'{self.drift_note(index, axis, level)}'):
            return
        self.require_recorder()
        col = SPEED_COL[axis]
        steps = doublet_steps(level, a.pulse, a.gap)
        command = list(NEUTRAL)
        start = n.odom[-1]
        t_on = time.monotonic()
        t_step = {}  # event -> monotonic time it was sent
        active, reason = None, 'done'
        while True:
            self.check()
            k = doublet_step_at(steps, time.monotonic() - t_on)
            if k == len(steps) - 1:
                break
            if k != active:
                active = k
                _, value, event = steps[k]
                command[AXES[axis]] = value
                n.set_command(command, event, value=value, **self.segment)
                t_step[event] = time.monotonic()
            if axis != 'yaw' and self.distance_from(start) > a.max_dist:
                print('  --max-dist reached: cutting early')
                reason = 'max_dist'
                break
            time.sleep(0.005)

        t_cut = time.monotonic()
        t_rev = t_step.get('reverse_on')
        pulse2 = self.odom_rows(t_rev, t_cut) if t_rev else []
        ref = max((abs(o[col]) for o in pulse2), default=0.0)
        n.set_command(NEUTRAL, 'thrust_cut', reason=reason, hold_s=round(t_cut - t_on, 2),
                      **self.segment)
        c0, c1 = self.coast(axis, ref)
        end = n.odom[-1]

        def peak(rows, sign):
            vals = [sign * o[col] for o in rows]
            return round(sign * max(vals), 4) if vals else float('nan')

        sign = RESPONSE_SIGN[axis] * (1 if level > 0 else -1)  # of the speed in pulse 1
        p1 = peak(self.odom_rows(t_on, t_rev or t_cut), sign)
        p2 = peak(self.odom_rows(t_rev, c1) if t_rev else [], -sign)
        disp = self.distance_from(start)
        heading = math.degrees(wrap_angle(end[6] - start[6]))
        key = SPEED_KEY[axis]
        print(f'  {label}: peak {key} {p1:+.3f} / {p2:+.3f} | net {disp:.2f} m, heading '
              f'{heading:+.1f} deg | {n.volts} V | {t_cut - t_on:.1f} s thrust, '
              f'coast {c1 - c0:.1f} s')
        warnings = [] if reason == 'done' else [f'cut early ({reason})']
        warnings += self.coast_warnings(c0, c1)
        self.write_row(warnings, axis=axis, level=level, hold_s=round(t_cut - t_on, 2),
                       peak_1=p1, peak_2=p2, net_disp_m=round(disp, 2),
                       net_heading_deg=round(heading, 1))

    def zigzag(self, surge, yaw):
        """Steady surge, then yaw reversed at +-switch_deg. See the module docstring."""
        n, a = self.node, self.args
        self.segment = {'maneuver': 'zigzag', 'axis': 'surge', 'level': surge,
                        'second': ['yaw', yaw], 'switch_deg': a.switch_deg,
                        'switches': a.switches, 'rep': a.rep, 'set': a.set}
        label = f'zigzag surge {surge:+d}, yaw {yaw:+d}, +-{a.switch_deg:g} deg'
        if not self.ask(f'\n{label}: at the pool end, facing down the pool, at rest, clear?'):
            return
        self.require_recorder()
        command = list(NEUTRAL)
        command[AXES['surge']] = surge
        start = n.odom[-1]
        n.set_command(command, 'thrust_on', **self.segment)
        t_on = time.monotonic()
        t_steady, reason = self.hold_until_steady('surge', a.min_speed)
        if t_steady:
            n.mark('steady', **self.segment)
        else:
            print(f'  surge never got flat ({reason})')
        if reason != 'max_dist' and self.hold_with_distance(a.plateau, start):
            reason = 'max_dist'
        mean, std = self.mean_odom((t_steady or time.monotonic()) - a.window, time.monotonic())

        logic = ZigzagLogic(yaw, math.radians(a.switch_deg), a.switches)
        t_yaw = None
        if reason == 'max_dist':
            print('  zigzag not started: --max-dist reached during the surge step')
        else:
            psi0 = n.odom[-1][6]
            command[AXES['yaw']] = yaw
            n.set_command(command, 'yaw_on', heading_deg=round(math.degrees(psi0), 1),
                          **self.segment)
            t_yaw = time.monotonic()
            reason = 'done'
            while True:
                self.check()
                if self.distance_from(start) > a.max_dist:
                    reason = 'max_dist'
                    break
                if time.monotonic() - t_yaw > a.max_zigzag_s:
                    reason = 'max_zigzag_s'
                    break
                offset = wrap_angle(n.odom[-1][6] - psi0)
                action = logic.update(offset)
                if action == 'done':
                    break
                if action == 'reverse':
                    command[AXES['yaw']] = logic.command
                    n.set_command(command, 'zigzag_reverse', reversal=logic.reversals,
                                  yaw_command=logic.command,
                                  offset_deg=round(math.degrees(offset), 1), **self.segment)
                time.sleep(0.005)

        t_cut = time.monotonic()
        n.set_command(NEUTRAL, 'thrust_cut', steady=bool(t_steady), reason=reason,
                      reversals=logic.reversals, hold_s=round(t_cut - t_on, 2), **self.segment)
        c0, c1 = self.coast('surge', mean['u'])
        overshoot = [round(math.degrees(p) - a.switch_deg, 1) for p in logic.peaks]
        disp = self.distance_from(start)
        print(f'  {label}: u before yaw {mean["u"]:+.3f} | {logic.reversals} reversals, '
              f'overshoot {overshoot} deg | {disp:.1f} m from the start | {n.volts} V | '
              f'{t_cut - (t_yaw or t_cut):.1f} s zigzag, coast {c1 - c0:.1f} s')
        warnings = [] if t_steady else ['NOT STEADY']
        if reason != 'done':
            warnings.append(f'zigzag cut early ({reason})')
        warnings += self.coast_warnings(c0, c1)
        self.write_row(warnings, axis='surge', level=surge, second=('yaw', yaw),
                       steady=bool(t_steady), **{k: round(v, 4) for k, v in mean.items()},
                       **{f'std_{k}': round(v, 4) for k, v in std.items()},
                       hold_s=round(t_cut - t_on, 2), dist_m=round(disp, 2),
                       net_disp_m=round(disp, 2), reversals=logic.reversals,
                       overshoot_deg=overshoot)

    def probe(self, axis):
        """Small steps from rest, both directions, to find where each axis starts to move."""
        self.segment = {'maneuver': 'probe', 'axis': axis}
        if not self.ask(f'\nprobe {axis}: at rest, clear?'):
            return
        col = {'surge': 1, 'sway': 2, 'yaw': 3}[axis]
        for level in (50, 75, 100, 125, 150):
            for sign in (1, -1):
                command = list(NEUTRAL)
                command[AXES[axis]] = sign * level
                self.node.set_command(command, 'thrust_on', level=sign * level, **self.segment)
                self.wait(4.0)
                speed = self.node.odom[-1][col]
                pwm = self.node.servo[-1][1]
                self.node.set_command(NEUTRAL, 'thrust_cut', level=sign * level, **self.segment)
                print(f'  {sign * level:+4d}: {SPEED_KEY[axis]} = {speed:+.3f} after 4 s, PWM {pwm}')
                self.wait(6.0)

    def hover(self, seconds):
        self.segment = {'maneuver': 'hover'}
        if not self.ask(f'\nhover {seconds:g} s: at rest, tether slack?'):
            return
        self.node.mark('hover_start', **self.segment)
        t0 = time.monotonic()
        self.wait(seconds)
        t1 = time.monotonic()
        mean, _ = self.mean_odom(t0, t1)
        self.node.mark('hover_end', **self.segment)
        print(f'  drift u {mean["u"]:+.3f}, v {mean["v"]:+.3f}, r {mean["r"]:+.3f} | '
              f'PWM {self.mean_servo(t0, t1)} | {self.node.volts} V')


def parse_args(argv):
    default_dir = Path('/ros2_ws/recordings')
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('what', choices=[*AXES, 'probe', 'hover', 'mark', 'doublet', 'zigzag'])
    p.add_argument('values', nargs='+', help='levels | axis to probe | seconds | marker name | '
                                             'doublet: axis level | zigzag: surge yaw')
    p.add_argument('--both', action='store_true', help='run +L then -L for every level')
    p.add_argument('--add-yaw', type=int, default=0, help='add this yaw command once steady')
    p.add_argument('--add-sway', type=int, default=0, help='add this sway command once steady')
    p.add_argument('--add-s', type=float, default=15.0, help='how long to hold both axes')
    p.add_argument('--plateau', type=float, default=2.0, help='extra hold after steady [s]')
    p.add_argument('--window', type=float, default=2.0, help='flat for this long = steady [s]')
    p.add_argument('--max-hold', type=float, default=20.0)
    p.add_argument('--max-dist', type=float, default=8.0, help='cut thrust after this [m]')
    p.add_argument('--min-speed', type=float, default=0.04, help='m/s or rad/s')
    p.add_argument('--min-coast', type=float, default=6.0)
    p.add_argument('--max-coast', type=float, default=15.0)
    p.add_argument('--rep', type=int, default=1, help='repeat number, stored in the markers')
    p.add_argument('--set', choices=['fit', 'holdout'], default='fit')
    p.add_argument('--auto', action='store_true', help='no Enter: wait --rest between segments')
    p.add_argument('--rest', type=float, default=20.0)
    p.add_argument('--csv', type=Path, help='summary file')
    p.add_argument('--no-recorder-check', action='store_true')
    p.add_argument('--pulse', type=float, default=4.0, help='doublet: length of each pulse [s]')
    p.add_argument('--gap', type=float, default=0.0, help='doublet: neutral between pulses [s]')
    p.add_argument('--switch-deg', type=float, default=20.0,
                   help='zigzag: reverse yaw at this heading offset [deg]')
    p.add_argument('--switches', type=int, default=4, help='zigzag: number of yaw reversals')
    p.add_argument('--max-zigzag-s', type=float, default=60.0,
                   help='zigzag: cut after this long with yaw [s]')
    a = p.parse_args(argv)
    if a.csv is None:
        a.csv = (default_dir if default_dir.is_dir() else Path.cwd()) / \
            f'sysid_segments_{datetime.now():%Y-%m-%d}.csv'
    if a.add_yaw and a.add_sway:
        p.error('use only one of --add-yaw and --add-sway')

    def levels_of(values, what):
        try:
            levels = [int(v) for v in values]
        except ValueError:
            p.error(f'{what} must be integers')
        if any(abs(c) > COMMAND_CAP for c in levels) or 0 in levels:
            p.error(f'{what} must be non-zero and within +-{COMMAND_CAP}')
        return levels

    if a.what in ('doublet', 'zigzag') and (a.add_yaw or a.add_sway):
        p.error(f'{a.what} does not take --add-yaw / --add-sway')
    if a.what in AXES:
        levels = levels_of(a.values, 'levels')
        levels_of([c for c in (a.add_yaw, a.add_sway) if c], '--add-yaw / --add-sway')
        a.levels = [s * c for c in levels for s in ((1, -1) if a.both else (1,))]
    elif a.what == 'doublet':
        if len(a.values) != 2 or a.values[0] not in AXES:
            p.error(f'doublet needs an axis {list(AXES)} and one level, e.g. doublet sway 225')
        if a.pulse <= 0 or a.gap < 0:
            p.error('--pulse must be > 0 and --gap >= 0')
        a.axis = a.values[0]
        level, = levels_of(a.values[1:], 'the doublet level')
        a.levels = [level, -level] if a.both else [level]
    elif a.what == 'zigzag':
        if len(a.values) != 2:
            p.error('zigzag needs a surge and a yaw level, e.g. zigzag 175 200')
        if a.both:
            p.error('zigzag does not take --both: give a negative yaw level to turn left first')
        if a.switches < 1 or not 0 < a.switch_deg < 90:
            p.error('--switches must be >= 1 and --switch-deg between 0 and 90')
        a.surge, a.yaw = levels_of(a.values, 'zigzag levels')
    elif a.what == 'probe' and a.values[0] not in AXES:
        p.error(f'probe needs one of {list(AXES)}')
    elif a.what == 'hover':
        try:
            a.seconds = float(a.values[0])
        except ValueError:
            p.error('hover needs a duration in seconds')
    return a


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)

    def interrupt(signum, _frame):
        raise KeyboardInterrupt(signal.Signals(signum).name)

    rclpy, node = make_node()
    # SIGHUP = lost ssh connection.
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    runner = Runner(node, args)
    code = 0
    try:
        if args.what == 'mark':
            runner.require_recorder()
            node.mark(args.values[0], maneuver='mark')
            # Fast DDS acknowledges on its 3 s heartbeat; the marker itself is there at once.
            if not args.no_recorder_check and not node.events_acked(5.0):
                print('WARNING: the recorder did not confirm the marker: run mark again')
        else:
            runner.start()
            if args.what == 'probe':
                runner.probe(args.values[0])
            elif args.what == 'hover':
                runner.hover(args.seconds)
            elif args.what == 'doublet':
                for i, level in enumerate(args.levels, start=1):
                    runner.doublet(args.axis, level, i, len(args.levels))
            elif args.what == 'zigzag':
                runner.zigzag(args.surge, args.yaw)
            else:
                for i, level in enumerate(args.levels, start=1):
                    runner.run_segment(args.what, level, i, len(args.levels))
    except (Abort, KeyboardInterrupt) as exc:
        code = 1
        node.set_command(NEUTRAL, 'abort', reason=str(exc) or 'Ctrl-C', **runner.segment)
        print(f'\nABORT: {exc or "Ctrl-C"}')
    except Exception as exc:  # a bug: still neutral, marked, joystick back (finally)
        node.set_command(NEUTRAL, 'abort', reason=f'error: {exc!r}', **runner.segment)
        raise
    finally:
        runner.finish()
        rclpy.shutdown()
        spinner.join(timeout=2.0)
    print('Done; joystick is active again.' if args.what != 'mark' else '')
    return code


if __name__ == '__main__':
    sys.exit(main())
