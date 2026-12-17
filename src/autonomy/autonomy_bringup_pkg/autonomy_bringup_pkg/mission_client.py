"""Read the active mission (custom_msgs/Mission on /mission/active) in mission starters.

mission_manager publishes the active mission latched (TRANSIENT_LOCAL), so a starter that
subscribes any time after bringup receives it immediately - on the surface, underwater, hours
later.
"""

from __future__ import annotations

import time
from typing import List, Optional

import rclpy
from custom_msgs.msg import Mission
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

MISSION_TOPIC = '/mission/active'

_ACTION_NAMES = {0: 'pass', 1: 'wait', 2: 'surface'}


def wait_for_active_mission(executor, node, *, timeout_sec: float = 120.0) -> Optional[Mission]:
    """Return the latched active mission, or None after timeout_sec (message printed)."""
    state = {'msg': None}

    def _cb(msg: Mission) -> None:
        if state['msg'] is None:
            state['msg'] = msg

    qos = QoSProfile(
        depth=1,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        reliability=QoSReliabilityPolicy.RELIABLE,
    )
    sub = node.create_subscription(Mission, MISSION_TOPIC, _cb, qos)
    print(f'Waiting for the active mission on {MISSION_TOPIC} (up to {timeout_sec:.0f}s)...')
    deadline = time.time() + timeout_sec
    while rclpy.ok() and time.time() < deadline and state['msg'] is None:
        executor.spin_once(timeout_sec=0.1)
    node.destroy_subscription(sub)
    if state['msg'] is None:
        print(
            f'No mission on {MISSION_TOPIC} after {timeout_sec:.0f}s. Is mission_manager running '
            f'(ros2 topic echo --once {MISSION_TOPIC})?'
        )
    return state['msg']


def describe(mission: Mission) -> str:
    counts = {}
    for w in mission.waypoints:
        name = _ACTION_NAMES.get(w.action, '?')
        counts[name] = counts.get(name, 0) + 1
    actions = ', '.join(f'{n} {a}' for a, n in counts.items())
    return (
        f'mission "{mission.name}" (id {mission.id}, {len(mission.waypoints)} waypoints: '
        f'{actions}) from {mission.source}'
    )


def mission_poses(mission: Mission) -> List[PoseStamped]:
    """Nav2 goal poses (map frame) of the mission's waypoints, in order.

    The stamps are left at 0 (= use the latest transform): the mission's stamp is when the datum
    locked, often minutes before the run, and Nav2 cannot transform such old goals.
    """
    poses = []
    for w in mission.waypoints:
        ps = PoseStamped()
        ps.header.frame_id = mission.header.frame_id or 'map'
        ps.pose.position = w.position
        ps.pose.orientation.w = 1.0
        poses.append(ps)
    return poses


def wait_for_mission_poses(executor, node, *, timeout_sec: float = 120.0):
    """(poses, mission) of the active mission, or (None, mission_or_None) if it cannot be run."""
    mission = wait_for_active_mission(executor, node, timeout_sec=timeout_sec)
    if mission is None:
        return None, None
    print(f'Active {describe(mission)}')
    if not mission.transformed:
        print(
            'The mission is not transformed to the map frame yet: the GNSS datum has not locked '
            '(gnss_datum_watchdog waits for an RTK fix on the surface). Not starting.'
        )
        return None, mission
    return mission_poses(mission), mission
