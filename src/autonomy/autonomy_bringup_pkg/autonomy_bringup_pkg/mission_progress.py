"""
Mission progress: what the operator sees ("Going to waypoint 2 of 8 · 12.4 m").

Pure Python (no ROS imports) so it can be unit-tested. mission_control fills a `Snapshot` from
its subscriptions (Nav2 FollowWaypoints status / feedback, NavigateToPose feedback, the
executor's /mission/task_state, /mission/active, the Pixhawk heartbeat, Nav2's lifecycle) and
its own run bookkeeping, and publishes `compute(snapshot)` as custom_msgs/MissionProgress.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

# custom_msgs/MissionProgress STATE_*
IDLE, STARTING, NAVIGATING, AT_WAYPOINT, HOLDING, STOPPING, FINISHED, STOPPED, ABORTED, FAILED = (
    range(10)
)
STATE_NAMES = (
    'idle',
    'starting',
    'navigating',
    'at_waypoint',
    'holding',
    'stopping',
    'finished',
    'stopped',
    'aborted',
    'failed',
)

# custom_msgs/WaypointTaskState PHASE_*
(
    PHASE_IDLE,
    PHASE_PAUSE,
    PHASE_WAIT,
    PHASE_RISE,
    PHASE_HOLD,
    PHASE_REAPPROACH,
    PHASE_DESCEND,
    PHASE_DONE,
    PHASE_FAILED,
) = range(9)
ACTIVE_PHASES = (PHASE_PAUSE, PHASE_WAIT, PHASE_RISE, PHASE_HOLD, PHASE_REAPPROACH, PHASE_DESCEND)

# A task state / distance older than this is ignored (the executor reports at 2 Hz).
TASK_FRESH_S = 2.0
DISTANCE_FRESH_S = 3.0


@dataclass
class Task:
    """Latest custom_msgs/WaypointTaskState."""

    phase: int
    mission_index: int  # 0-based, -1 = no match
    follower_index: int
    elapsed_s: float
    duration_s: float
    detail: str
    mission_id: str
    age_s: float  # since it was received


@dataclass
class Run:
    """The run mission_control started (or the last one), see mission_control.RunTracker."""

    mode: str  # 'run' | 'go_to'
    index: int = 0  # go_to: requested 1-based waypoint
    running: bool = True  # its process is alive
    stop: str = ''  # '' | 'hold' | 'abort': operator request in progress / done
    outcome: str = (
        ''  # after the process ended: 'finished' | 'holding' | 'stopped' | 'aborted' | 'failed'
    )
    message: str = ''  # failure reason (last output line)
    goal_seen: bool = False  # a FollowWaypoints goal of this run was active at some point


@dataclass
class Snapshot:
    run: Optional[Run] = None
    goal_active: bool = False  # any FollowWaypoints goal ACCEPTED / EXECUTING / CANCELING
    follower_index: Optional[int] = None  # FollowWaypoints feedback current_waypoint
    distance_m: Optional[float] = None
    distance_age_s: float = math.inf
    task: Optional[Task] = None
    mission_id: str = ''
    mission_name: str = ''
    total: int = 0
    transformed: bool = False
    nav2_active: Optional[bool] = None  # None = unknown
    armed: bool = False
    px_mode: str = ''  # '' = no heartbeat
    reached: list = field(default_factory=list)  # 1-based
    missed: list = field(default_factory=list)  # 1-based


@dataclass
class Progress:
    state: int
    text: str
    current: int = 0  # 1-based, 0 = none
    phase: int = PHASE_IDLE
    phase_elapsed_s: float = 0.0
    phase_duration_s: float = 0.0
    distance_m: float = math.nan


def guided(s: Snapshot) -> bool:
    return s.armed and s.px_mode.upper() == 'GUIDED'


def _fresh_task(s: Snapshot) -> Optional[Task]:
    t = s.task
    if t is None or t.age_s > TASK_FRESH_S or t.phase not in ACTIVE_PHASES:
        return None
    return t


def waypoint_number(s: Snapshot) -> int:
    """1-based mission waypoint the vehicle is at / going to (0 = unknown)."""
    t = _fresh_task(s)
    if (
        t is not None
        and t.mission_index >= 0
        and (not s.mission_id or t.mission_id == s.mission_id)
    ):
        return t.mission_index + 1
    if s.run is not None and s.run.mode == 'go_to' and s.run.index > 0:
        return s.run.index
    if s.follower_index is not None and s.follower_index >= 0:
        return s.follower_index + 1
    return 0


def _secs(v: float) -> str:
    return f'{v:.0f}' if v >= 10 or v == 0 else f'{v:.1f}'


def _phase_text(n: int, t: Task) -> str:
    wp = f'waypoint {n}' if n else 'the waypoint'
    if t.phase == PHASE_PAUSE:
        return f'Reached {wp}, passing'
    if t.phase == PHASE_WAIT:
        return f'At {wp}: waiting {_secs(t.elapsed_s)} / {_secs(t.duration_s)} s'
    if t.phase == PHASE_RISE:
        cap = f' ({t.detail})' if t.detail else ''
        return f'Reached {wp}, surfacing{cap}'
    if t.phase == PHASE_HOLD:
        return f'At {wp}: holding at the ice {_secs(t.elapsed_s)} / {_secs(t.duration_s)} s'
    if t.phase == PHASE_REAPPROACH:
        return f'At {wp}: contact lost, re-approaching'
    if t.phase == PHASE_DESCEND:
        return f'At {wp}: descending back to travel depth'
    return f'At {wp}'


def _idle_text(s: Snapshot) -> str:
    if s.nav2_active is False:
        return 'Nav2 inactive: activate it first'
    if not s.mission_name:
        return 'No mission loaded'
    if not s.transformed:
        return f'Mission {s.mission_name} loaded, waiting for the GNSS datum'
    return f'Ready: mission {s.mission_name} ({s.total} waypoints)'


def _outcome(s: Snapshot, r: Run) -> Optional[Progress]:
    """State after the run's process ended (or None -> idle)."""
    n = r.index if r.mode == 'go_to' else 0
    if r.outcome == 'finished':
        if r.mode == 'go_to':
            return None
        done = len(s.reached) if s.reached else s.total - len(s.missed)
        text = f'Mission finished: {done}/{s.total} waypoints reached'
        if s.missed:
            text += ' (missed: ' + ', '.join(str(i) for i in s.missed) + ')'
        return Progress(FINISHED, text)
    if r.outcome == 'holding':
        if not guided(s):
            return None  # pilot took over
        if r.index in s.missed:
            text = f'Go to: did NOT reach waypoint {n}, holding where it is (armed + GUIDED)'
        else:
            text = f'Holding at waypoint {n} (armed + GUIDED). Abort to end.'
        return Progress(HOLDING, text, current=n)
    if r.outcome == 'stopped':
        if not guided(s):
            return None
        return Progress(STOPPED, 'Stopped: holding position (armed + GUIDED). Abort to end.')
    if r.outcome == 'aborted':
        return Progress(ABORTED, 'Aborted: MANUAL, disarmed')
    if r.outcome == 'failed':
        return Progress(FAILED, 'Run failed' + (f': {r.message}' if r.message else ''))
    return None


def compute(s: Snapshot) -> Progress:
    r = s.run
    running = (r is not None and r.running) or s.goal_active
    if not running:
        p = _outcome(s, r) if r is not None else None
        return p if p is not None else Progress(IDLE, _idle_text(s))

    if r is not None and r.running and r.stop:
        return Progress(
            STOPPING,
            (
                'Stopping: canceling, then holding position…'
                if r.stop == 'hold'
                else 'Aborting: canceling, MANUAL + disarm…'
            ),
            current=waypoint_number(s),
        )

    n = waypoint_number(s)
    t = _fresh_task(s)
    if t is not None:
        return Progress(
            AT_WAYPOINT,
            _phase_text(n, t),
            current=n,
            phase=t.phase,
            phase_elapsed_s=t.elapsed_s,
            phase_duration_s=t.duration_s,
        )

    if s.goal_active:
        dist = (
            s.distance_m
            if s.distance_m is not None and s.distance_age_s <= DISTANCE_FRESH_S
            else None
        )
        go_to = r is not None and r.mode == 'go_to'
        target = f'waypoint {n}' if n else 'the next waypoint'
        if n and s.total and not go_to:
            target += f' of {s.total}'
        text = f'Going to {target}' + (' (go to)' if go_to else '')
        if dist is not None:
            text += f' · {dist:.1f} m'
        return Progress(
            NAVIGATING, text, current=n, distance_m=dist if dist is not None else math.nan
        )

    # Process running, no goal (yet / any more).
    if r is not None and r.goal_seen:
        return Progress(STARTING, 'Finishing the run…', current=n)
    if not guided(s):
        return Progress(STARTING, 'Arming + switching to GUIDED…', current=n)
    return Progress(STARTING, 'Sending the goal to Nav2…', current=n)


def classify_exit(mode: str, stop: str, exit_code: Optional[int], log: list) -> tuple:
    """
    (outcome, message) for a finished run process.

    The scripts print their result; exit code 0 alone can't tell "complete" from "stopped".
    """
    text = '\n'.join(log or [])
    if stop == 'abort':
        return 'aborted', ''
    if 'Local EKF speed implausible' in text:
        return 'aborted', 'local EKF speed implausible: MANUAL, still armed'
    if stop == 'hold' or 'stopped by the operator' in text.lower() or 'Stopped before' in text:
        return 'stopped', ''
    if 'Pilot intervention' in text or 'Canceled (pilot intervention)' in text:
        return 'aborted', 'pilot intervention'
    if exit_code not in (0, None):
        last = next((ln.strip() for ln in reversed(log or []) if ln.strip()), '')
        return 'failed', last[:200] or f'exit code {exit_code}'
    if 'Goal failed' in text or 'Mission aborted' in text:
        return 'failed', 'Nav2 failed (see log)'
    if mode == 'go_to':
        return 'holding', ''
    return 'finished', ''
