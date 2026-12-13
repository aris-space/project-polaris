#!/usr/bin/env python3
"""Mission CSV -> ``map`` ENU ``PoseStamped`` list (thin ROS wrapper over ``mission_model``).

The file format, parsing, the WGS84 -> ENU transform and the datum rules live in ``mission_model``
(no ROS imports, unit-tested). This module keeps the original API for the mission starter's manual
``--origin/--file`` override and for older callers.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import List, Tuple

from geometry_msgs.msg import Point, Pose, PoseStamped
from std_msgs.msg import Header

from autonomy_bringup_pkg.mission_model import (  # noqa: F401  (re-exported for older imports)
    ACTION_SURFACE,
    DEFAULT_DELTA_Z_M,
    DEFAULT_HOLD_S,
    degrees_to_radians,
    diff_ecef_to_enu,
    read_mission_file,
    waypoints_to_enu,
    wgs84_to_ecef,
)


@dataclass(frozen=True)
class WaypointMeta:
    """Legacy per-row metadata, index-aligned with the poses.

    New code uses custom_msgs/Mission.
    """

    up_down: bool = False
    delta_z_m: float = DEFAULT_DELTA_Z_M
    hold_s: float = DEFAULT_HOLD_S


def make_pose(x: float, y: float, z: float) -> PoseStamped:
    return PoseStamped(header=Header(frame_id='map'), pose=Pose(position=Point(x=x, y=y, z=z)))


def process_mission(
    csv_filepath: str | Path, lat0: float, lon0: float, alt0: float
) -> Tuple[List[PoseStamped], List[WaypointMeta]]:
    """Read a mission CSV into map poses and parallel ``WaypointMeta`` rows.

    Origin = lat0/lon0/alt0.

    See ``mission_model`` for the CSV columns. Raises ValueError (MissionFormatError) on bad files.
    """
    mission = read_mission_file(csv_filepath)
    enu = waypoints_to_enu(mission.waypoints, (lat0, lon0, alt0))
    poses = [make_pose(e, n, u) for e, n, u in enu]
    meta = [
        WaypointMeta(
            up_down=wp.action == ACTION_SURFACE,
            delta_z_m=wp.rise_cap_m if wp.action == ACTION_SURFACE else DEFAULT_DELTA_Z_M,
            hold_s=wp.hold_s if wp.hold_s > 0.0 else DEFAULT_HOLD_S,
        )
        for wp in mission.waypoints
    ]
    return poses, meta


def process_coordinates(
    csv_filepath: str | Path, lat0: float, lon0: float, alt0: float
) -> List[PoseStamped]:
    """Same as ``process_mission`` but returns only the pose list (backward compatible)."""
    poses, _ = process_mission(csv_filepath, lat0, lon0, alt0)
    return poses
