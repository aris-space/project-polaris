#!/usr/bin/env python3
"""
mission_control: the one place that starts, stops and reports mission runs.

Used by the Mission Manager Foxglove panel and by the start-up UI (step 11 / 12), so both show
and control the same run.

Runs the field-tested scripts as child processes (own process group, output kept):
  ~/activate_nav2 (std_srvs/Trigger)          -> nav2_activate
  ~/run           (std_srvs/Trigger)          -> wgs84_mission_starter      (all waypoints)
  ~/go_to         (custom_msgs/GoToWaypoint)  -> go_to_waypoint --index N   (then holds there)
  ~/stop_hold     (std_srvs/Trigger)  stop, stay armed + GUIDED: the bridge holds position + depth
  ~/abort         (std_srvs/Trigger)  stop, MANUAL + disarm
Stop and Abort first publish /mission/abort_task, which ends the executor's waypoint task at once
(an ice hold would otherwise run to its end), then signal the script: SIGUSR1 = stop and hold
(cancel the goal, keep GUIDED), SIGINT = the scripts' abort path (cancel, MANUAL, disarm). Abort
also publishes MANUAL + disarm itself, so it works when no script runs (e.g. holding after a
go-to). A FollowWaypoints goal not started here (e.g. from a terminal) is canceled directly.

Start is refused while a run is in progress or any FollowWaypoints goal is active, while Nav2 is
not active, or while the mission is not transformed (no GNSS datum yet).

Publishes custom_msgs/MissionProgress (latched) on /mission/progress at 2 Hz: state, current
waypoint, executor phase, distance, reached / missed, and a one-line text built by
mission_progress.compute().
"""

from __future__ import annotations

import collections
import os
import signal
import subprocess
import threading
import time
from datetime import datetime
from typing import Optional

import rclpy
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_prefix
from custom_msgs.msg import Mission, MissionProgress, WaypointTaskState
from custom_msgs.srv import GoToWaypoint
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from mavros_msgs.msg import State as PixhawkHeartbeat
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from autonomy_bringup_pkg import mission_progress as mp
from autonomy_bringup_pkg.pixhawk_ready_wait import mode_matches

_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
_TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
PKG = 'autonomy_bringup_pkg'


def _latched() -> QoSProfile:
    return QoSProfile(
        depth=1,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        reliability=QoSReliabilityPolicy.RELIABLE,
    )


class ChildProcess:
    """A script run in its own process group with its output tail (cf. config_pkg ProcessRun)."""

    def __init__(self, argv: list, log_path: str):
        self.argv = argv
        self.lines = collections.deque(maxlen=40)
        self.lock = threading.Lock()
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log_file = open(log_path, 'a', encoding='utf-8')
        self.log_file.write(
            f"\n=== {datetime.now().isoformat(timespec='seconds')} $ {' '.join(argv)}\n"
        )
        env = dict(os.environ, PYTHONUNBUFFERED='1')
        self.proc = subprocess.Popen(  # noqa: S603 (argv list, no shell)
            argv,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
            bufsize=1,
            env=env,
        )
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in self.proc.stdout:
            line = line.rstrip('\n')
            with self.lock:
                self.lines.append(line[-300:])
            self.log_file.write(line + '\n')
            self.log_file.flush()
        self.log_file.close()

    def running(self) -> bool:
        return self.proc.poll() is None

    def tail(self, n: int = 40) -> list:
        with self.lock:
            return list(self.lines)[-n:]

    def signal(self, sig: int) -> bool:
        try:
            os.killpg(os.getpgid(self.proc.pid), sig)
            return True
        except ProcessLookupError:
            return False

    def stop_escalating(self, first: int, timeout: float = 20.0) -> None:
        """first, then SIGTERM, then SIGKILL, each after `timeout` (in a thread)."""

        def run():
            for sig in (first, signal.SIGTERM, signal.SIGKILL):
                if not self.signal(sig):
                    return
                try:
                    self.proc.wait(timeout=timeout)
                    return
                except subprocess.TimeoutExpired:
                    continue

        threading.Thread(target=run, daemon=True).start()


class MissionControl(Node):

    def __init__(self) -> None:
        super().__init__('mission_control')
        self.declare_parameter('log_dir', '~/.ros/log/mission_control')
        self.declare_parameter('heartbeat_topic', '/pixhawk/heartbeat')
        self._log_dir = os.path.expanduser(str(self.get_parameter('log_dir').value))
        self._bin = os.path.join(get_package_prefix(PKG), 'lib', PKG)

        self._lock = threading.RLock()
        self._run: Optional[mp.Run] = None
        self._proc: Optional[ChildProcess] = None
        self._nav2_proc: Optional[ChildProcess] = None
        self._reached: list = []
        self._missed: list = []
        self._goals: dict = {}  # goal id bytes -> status
        self._follower_index: Optional[int] = None
        self._distance: Optional[float] = None
        self._distance_t = 0.0
        self._task: Optional[WaypointTaskState] = None
        self._task_t = 0.0
        self._mission: Optional[Mission] = None
        self._hb: Optional[PixhawkHeartbeat] = None
        self._hb_t = 0.0
        self._nav2_active: Optional[bool] = None

        cb = MutuallyExclusiveCallbackGroup()
        self._pub_progress = self.create_publisher(
            MissionProgress, '/mission/progress', _latched()
        )
        self._pub_abort = self.create_publisher(Empty, '/mission/abort_task', 10)
        self._pub_mode = self.create_publisher(String, '/pixhawk/mode_cmd', 10)
        self._pub_arm = self.create_publisher(Bool, '/pixhawk/arm_cmd', 10)

        sub = self.create_subscription
        sub(
            GoalStatusArray,
            '/follow_waypoints/_action/status',
            self._on_status,
            _latched(),
            callback_group=cb,
        )
        sub(
            FollowWaypoints.Impl.FeedbackMessage,
            '/follow_waypoints/_action/feedback',
            self._on_follow_feedback,
            10,
            callback_group=cb,
        )
        sub(
            NavigateToPose.Impl.FeedbackMessage,
            '/navigate_to_pose/_action/feedback',
            self._on_nav_feedback,
            10,
            callback_group=cb,
        )
        sub(WaypointTaskState, '/mission/task_state', self._on_task, 10, callback_group=cb)
        sub(Mission, '/mission/active', self._on_mission, _latched(), callback_group=cb)
        sub(
            PixhawkHeartbeat,
            str(self.get_parameter('heartbeat_topic').value),
            self._on_hb,
            10,
            callback_group=cb,
        )

        self._get_state = self.create_client(
            GetState, '/waypoint_follower/get_state', callback_group=cb
        )
        self._get_result = self.create_client(
            FollowWaypoints.Impl.GetResultService,
            '/follow_waypoints/_action/get_result',
            callback_group=cb,
        )
        self._cancel = self.create_client(
            CancelGoal, '/follow_waypoints/_action/cancel_goal', callback_group=cb
        )

        self.create_service(Trigger, '~/activate_nav2', self._srv_activate, callback_group=cb)
        self.create_service(Trigger, '~/run', self._srv_run, callback_group=cb)
        self.create_service(GoToWaypoint, '~/go_to', self._srv_go_to, callback_group=cb)
        self.create_service(Trigger, '~/stop_hold', self._srv_stop_hold, callback_group=cb)
        self.create_service(Trigger, '~/abort', self._srv_abort, callback_group=cb)

        self.create_timer(0.5, self._tick, callback_group=cb)
        self.create_timer(1.0, self._poll_nav2, callback_group=cb)
        self.get_logger().info(
            'mission_control ready: ~/activate_nav2, ~/run, ~/go_to, ~/stop_hold, ~/abort; '
            'publishes /mission/progress'
        )

    # ------------------------------------------------------------------ inputs

    def _on_status(self, msg: GoalStatusArray) -> None:
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid)
            prev = self._goals.get(gid)
            self._goals[gid] = st.status
            if prev in _ACTIVE and st.status in _TERMINAL:
                self._fetch_missed(st.goal_info)
            if st.status in _ACTIVE and self._run is not None and self._run.running:
                self._run.goal_seen = True
        if len(self._goals) > 50:  # keep the newest statuses only
            self._goals = {bytes(s.goal_info.goal_id.uuid): s.status for s in msg.status_list}

    def _goal_active(self) -> bool:
        return any(s in _ACTIVE for s in self._goals.values())

    def _fetch_missed(self, info: GoalInfo) -> None:
        """Ask the action server which waypoints this goal missed (for any client's goal)."""
        if not self._get_result.service_is_ready():
            return
        req = FollowWaypoints.Impl.GetResultService.Request()
        req.goal_id = info.goal_id
        fut = self._get_result.call_async(req)

        def done(f):
            try:
                res = f.result()
            except Exception:  # noqa: BLE001
                return
            if res is None:
                return
            idx = [int(getattr(m, 'index', m)) for m in res.result.missed_waypoints]
            with self._lock:
                if self._run is not None and self._run.mode == 'go_to':
                    self._missed = [self._run.index] if idx else []
                else:
                    self._missed = [i + 1 for i in idx]
                    self._reached = [n for n in self._reached if n not in self._missed]

        fut.add_done_callback(done)

    def _on_follow_feedback(self, msg) -> None:
        self._follower_index = int(msg.feedback.current_waypoint)

    def _on_nav_feedback(self, msg) -> None:
        self._distance = float(msg.feedback.distance_remaining)
        self._distance_t = time.monotonic()

    def _on_task(self, msg: WaypointTaskState) -> None:
        self._task, self._task_t = msg, time.monotonic()
        if msg.phase in (mp.PHASE_DONE, mp.PHASE_FAILED) and msg.mission_index >= 0:
            n = msg.mission_index + 1
            aborted = msg.phase == mp.PHASE_FAILED and 'abort' in msg.detail
            with self._lock:
                if not aborted and n not in self._reached:
                    self._reached.append(n)

    def _on_mission(self, msg: Mission) -> None:
        with self._lock:
            if self._mission is not None and self._mission.name != msg.name:
                self._reached, self._missed = [], []
            self._mission = msg

    def _on_hb(self, msg: PixhawkHeartbeat) -> None:
        self._hb, self._hb_t = msg, time.monotonic()

    def _poll_nav2(self) -> None:
        if not self._get_state.service_is_ready():
            self._nav2_active = False  # no waypoint_follower: Nav2 not launched
            return
        fut = self._get_state.call_async(GetState.Request())

        def done(f):
            try:
                self._nav2_active = (
                    f.result().current_state.id == LifecycleState.PRIMARY_STATE_ACTIVE
                )
            except Exception:  # noqa: BLE001
                self._nav2_active = None

        fut.add_done_callback(done)

    # ------------------------------------------------------------------ commands

    def _busy(self) -> str:
        if self._proc is not None and self._proc.running():
            return (
                f'a {self._run.mode if self._run else "run"} is in progress (Stop / Abort first)'
            )
        if self._goal_active():
            return 'a FollowWaypoints goal is active (started elsewhere?)'
        if self._nav2_proc is not None and self._nav2_proc.running():
            return 'Nav2 is being activated'
        return ''

    def _start(self, mode: str, argv: list, index: int = 0) -> tuple:
        with self._lock:
            busy = self._busy()
            if busy:
                return False, f'refused: {busy}'
            if self._nav2_active is False:
                return False, 'refused: Nav2 is not active (Activate Nav2 first)'
            m = self._mission
            if m is None:
                return False, 'refused: no mission loaded (mission_manager running?)'
            if not m.transformed:
                return False, f'refused: mission {m.name} waits for the GNSS datum'
            if mode == 'go_to' and not 1 <= index <= len(m.waypoints):
                return False, f'refused: waypoint {index} out of range (1..{len(m.waypoints)})'
            try:
                self._proc = ChildProcess(argv, os.path.join(self._log_dir, f'{mode}.log'))
            except OSError as exc:
                return False, f'cannot start {argv[0]}: {exc}'
            self._run = mp.Run(mode=mode, index=index)
            self._reached, self._missed = [], []
            self._follower_index, self._task = None, None
        what = (
            f'go to waypoint {index}'
            if mode == 'go_to'
            else f'mission {m.name} ({len(m.waypoints)} wp)'
        )
        self.get_logger().info(f'started: {what}')
        self._tick()
        return True, f'started: {what}'

    def _srv_run(self, _req, res):
        res.success, res.message = self._start(
            'run', [os.path.join(self._bin, 'wgs84_mission_starter')]
        )
        return res

    def _srv_go_to(self, req, res):
        n = int(req.index)
        res.success, res.message = self._start(
            'go_to', [os.path.join(self._bin, 'go_to_waypoint'), '--index', str(n)], index=n
        )
        return res

    def _srv_activate(self, _req, res):
        with self._lock:
            busy = self._busy()
            if busy:
                res.success, res.message = False, f'refused: {busy}'
                return res
            if self._nav2_active:
                res.success, res.message = True, 'Nav2 is already active'
                return res
            try:
                self._nav2_proc = ChildProcess(
                    [os.path.join(self._bin, 'nav2_activate')],
                    os.path.join(self._log_dir, 'activate_nav2.log'),
                )
            except OSError as exc:
                res.success, res.message = False, f'cannot start nav2_activate: {exc}'
                return res
        res.success, res.message = True, 'activating Nav2…'
        return res

    def _cancel_external_goals(self) -> None:
        """Cancel every FollowWaypoints goal (stamp 0 + zero id = all goals)."""
        if self._cancel.service_is_ready():
            self._cancel.call_async(CancelGoal.Request())

    def _srv_stop_hold(self, _req, res):
        self._pub_abort.publish(Empty())
        with self._lock:
            proc, run = self._proc, self._run
            if proc is not None and proc.running():
                run.stop = 'hold'
                proc.stop_escalating(signal.SIGUSR1)
                res.success, res.message = (
                    True,
                    'stopping: canceling the goal, then holding position',
                )
            elif self._goal_active():
                self._cancel_external_goals()
                res.success, res.message = True, 'canceled the active goal; holding position'
            else:
                res.success, res.message = True, 'nothing running' + (
                    ' (vehicle holding; Abort to end)'
                    if run is not None and run.outcome in ('holding', 'stopped')
                    else ''
                )
        self.get_logger().info(f'stop_hold: {res.message}')
        self._tick()
        return res

    def _srv_abort(self, _req, res):
        self._pub_abort.publish(Empty())
        with self._lock:
            proc, run = self._proc, self._run
            if proc is not None and proc.running():
                run.stop = 'abort'
                proc.stop_escalating(signal.SIGINT)
            elif self._goal_active():
                self._cancel_external_goals()
            if run is not None and not (proc is not None and proc.running()):
                run.outcome, run.stop = 'aborted', 'abort'
            elif run is None:
                self._run = mp.Run(mode='', running=False, stop='abort', outcome='aborted')
        # Belt and braces: MANUAL + disarm now (the script repeats it on its way out).
        self._pub_mode.publish(String(data='MANUAL'))
        self._pub_arm.publish(Bool(data=False))
        res.success, res.message = True, 'aborting: MANUAL + disarm'
        self.get_logger().warn('abort: MANUAL + disarm')
        self._tick()
        return res

    # ------------------------------------------------------------------ progress

    def _snapshot(self) -> mp.Snapshot:
        now = time.monotonic()
        with self._lock:
            run = self._run
            if (
                run is not None
                and run.running
                and self._proc is not None
                and not self._proc.running()
            ):
                run.running = False
                run.outcome, run.message = mp.classify_exit(
                    run.mode, run.stop, self._proc.proc.returncode, self._proc.tail()
                )
                self.get_logger().info(f'{run.mode} ended: {run.outcome} {run.message}')
            task = None
            if self._task is not None:
                t = self._task
                task = mp.Task(
                    phase=t.phase,
                    mission_index=t.mission_index,
                    follower_index=t.follower_index,
                    elapsed_s=t.elapsed_s,
                    duration_s=t.duration_s,
                    detail=t.detail,
                    mission_id=t.mission_id,
                    age_s=now - self._task_t,
                )
            m = self._mission
            hb_fresh = self._hb is not None and now - self._hb_t < 3.0
            px_mode = ''
            if hb_fresh:
                px_mode = 'GUIDED' if mode_matches(self._hb.mode, 'GUIDED') else self._hb.mode
            return mp.Snapshot(
                run=run,
                goal_active=self._goal_active(),
                follower_index=self._follower_index,
                distance_m=self._distance,
                distance_age_s=now - self._distance_t,
                task=task,
                mission_id=m.id if m else '',
                mission_name=m.name if m else '',
                total=len(m.waypoints) if m else 0,
                transformed=bool(m and m.transformed),
                nav2_active=self._nav2_active,
                armed=bool(hb_fresh and self._hb.armed),
                px_mode=px_mode,
                reached=sorted(self._reached),
                missed=sorted(self._missed),
            )

    def _tick(self) -> None:
        s = self._snapshot()
        p = mp.compute(s)
        msg = MissionProgress()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = p.state
        msg.mode = (
            s.run.mode if s.run is not None and (s.run.running or p.state != mp.IDLE) else ''
        )
        msg.mission_id, msg.mission_name, msg.total = s.mission_id, s.mission_name, s.total
        msg.current = p.current
        msg.reached, msg.missed = s.reached, s.missed
        msg.distance_m = float(p.distance_m)
        msg.phase = p.phase
        msg.phase_elapsed_s, msg.phase_duration_s = float(p.phase_elapsed_s), float(
            p.phase_duration_s
        )
        msg.text = p.text
        # Output of what runs now: Nav2 activation, else the (last) mission run.
        nav2 = self._nav2_proc
        proc = nav2 if nav2 is not None and (nav2.running() or self._proc is None) else self._proc
        msg.log = proc.tail(15) if proc is not None else []
        msg.nav2_active = bool(s.nav2_active)
        msg.armed = s.armed
        msg.px_mode = s.px_mode
        if self._nav2_proc is not None and self._nav2_proc.running() and p.state == mp.IDLE:
            msg.text = 'Activating Nav2…'
        self._pub_progress.publish(msg)


def main() -> None:
    rclpy.init()
    node = MissionControl()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for p in (node._proc, node._nav2_proc):
            if p is not None and p.running():
                p.signal(signal.SIGINT)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
