#!/usr/bin/env python3
"""Single owner of the active mission.

Replaces mission_waypoint_loader + mission_waypoints_publisher.

What it does
------------
- Holds ONE active mission, read from a mission file (CSV, or a capture_waypoint .json).
  Parsing and the WGS84 -> map transform live in ``mission_model`` (pure Python,
  unit-tested).
- Transforms it to the map frame as soon as the GNSS datum locks (/gnss_datum, latched,
  published once by gnss_datum_watchdog), and again whenever the datum moves (EKF /
  watchdog restarted): the map frame is always anchored at the CURRENT datum (2026-12-09
  pool test: a 1.9 m datum shift put the old waypoints 1.9 m off).
- Switches missions LIVE, no node restarts:

  * parameter ``mission_file`` (``ros2 param set``, start-up UI step 12 "Load mission"),
  * service ``/mission_manager/load`` (custom_msgs/srv/LoadMission),
  * service ``/mission_manager/upload`` (custom_msgs/srv/UploadMission, used by the
    Foxglove Mission Planner): the CSV text is validated, written to ``upload_dir`` and
    loaded.

  A new mission is validated BEFORE switching; on any error the current mission stays
  active. Switching is refused while a FollowWaypoints goal is active (a running mission
  keeps its waypoints).

Publishes (all latched: RELIABLE + TRANSIENT_LOCAL, depth 1)
------------------------------------------------------------
- ``/mission/active`` (custom_msgs/Mission): typed waypoints with action, hold time,
  depth and map position. Mission starters and IceApproachTaskExecutor read this.
- ``/mission_waypoints`` (foxglove_msgs/GeoJSON): waypoints for the Foxglove Map panel.
- ``/mission_waypoints_enu`` (PoseArray) and ``/mission_waypoints_meta``
  (Float32MultiArray): legacy, index-aligned, derived from the same mission.
  TODO: remove once nothing reads them.
"""

from __future__ import annotations

import json
import math
import os
import uuid
from pathlib import Path
from typing import Optional

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from custom_msgs.msg import Mission, MissionCatalog, MissionCatalogEntry, MissionWaypoint
from custom_msgs.srv import LoadMission, UploadMission
from geometry_msgs.msg import Point, Pose, PoseArray
from rcl_interfaces.msg import SetParametersResult
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter

try:  # not in the :sim image; there the mission runs, only the Foxglove map layer is missing
    from foxglove_msgs.msg import GeoJSON
except ImportError:  # pragma: no cover
    GeoJSON = None
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from std_srvs.srv import Trigger

from autonomy_bringup_pkg.mission_model import (
    ACTION_NAMES,
    ACTION_SURFACE,
    DEFAULT_DELTA_Z_M,
    DEFAULT_HOLD_S,
    Datum,
    MissionDef,
    MissionFormatError,
    catalog_signature,
    datum_changed,
    datum_shift_m,
    parse_mission_csv,
    read_mission_file,
    resolve_mission_path,
    sanitize_name,
    scan_missions,
    waypoints_to_enu,
    write_atomic,
)

# FollowWaypoints goal states during which the waypoints must not change.
_ACTIVE_GOAL_STATES = (
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING,
)

DEFAULT_MISSION_FILE = 'goldbach_straightline_wgs84_mission.csv'


def _latched(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        reliability=QoSReliabilityPolicy.RELIABLE,
    )


def _waypoint_msgs(mission: MissionDef, enu) -> list:
    """Build the MissionWaypoint messages; position only when transformed (enu: [(x, y, z)])."""
    out = []
    for i, wp in enumerate(mission.waypoints):
        w = MissionWaypoint()
        w.latitude, w.longitude = wp.lat, wp.lon
        w.depth_m = wp.depth if wp.depth is not None else math.nan
        if enu is not None:
            w.position = Point(x=enu[i][0], y=enu[i][1], z=enu[i][2])
        w.action = wp.action
        w.hold_s = float(wp.hold_s)
        w.rise_cap_m = float(wp.rise_cap_m)
        out.append(w)
    return out


class MissionManager(Node):

    def __init__(self) -> None:
        super().__init__('mission_manager')

        self.declare_parameter('mission_file', DEFAULT_MISSION_FILE)
        self.declare_parameter('upload_dir', '~/.ros/polaris_missions')
        self.declare_parameter('datum_topic', '/gnss_datum')
        self.declare_parameter('follow_waypoints_status_topic', '/follow_waypoints/_action/status')

        self._missions_dir = Path(get_package_share_directory('autonomy_bringup_pkg')) / 'missions'
        self._upload_dir = Path(os.path.expanduser(str(self.get_parameter('upload_dir').value)))

        self._mission: Optional[MissionDef] = None
        self._datum: Optional[Datum] = None
        self._mission_id = ''
        self._active_goals: set = set()
        self._internal_param_set = False  # our own set_parameters() call: do not load twice

        cb = MutuallyExclusiveCallbackGroup()  # all callbacks serialised: no races on the mission
        self._pub_active = self.create_publisher(Mission, '/mission/active', _latched())
        self._pub_geojson = (
            self.create_publisher(GeoJSON, '/mission_waypoints', _latched())
            if GeoJSON is not None
            else None
        )
        self._pub_enu = self.create_publisher(PoseArray, '/mission_waypoints_enu', _latched())
        self._pub_meta = self.create_publisher(
            Float32MultiArray, '/mission_waypoints_meta', _latched()
        )

        self.create_subscription(
            NavSatFix,
            str(self.get_parameter('datum_topic').value),
            self._on_datum,
            _latched(),
            callback_group=cb,
        )
        # Action status topics are latched (TRANSIENT_LOCAL) by rclcpp_action.
        self.create_subscription(
            GoalStatusArray,
            str(self.get_parameter('follow_waypoints_status_topic').value),
            self._on_goal_status,
            _latched(),
            callback_group=cb,
        )

        self.create_service(LoadMission, '~/load', self._srv_load, callback_group=cb)
        self.create_service(UploadMission, '~/upload', self._srv_upload, callback_group=cb)

        # Catalog of every mission file (with waypoints), so UIs can list and preview them.
        self._pub_catalog = self.create_publisher(MissionCatalog, '~/catalog', _latched())
        self._catalog_sig: tuple = ()
        self.create_service(Trigger, '~/refresh', self._srv_refresh, callback_group=cb)
        self.create_timer(5.0, self._poll_catalog, callback_group=cb)
        self._publish_catalog()

        # Initial mission (from the launch file). A bad file is logged; the node keeps
        # running so a good
        # mission can be loaded or uploaded without a restart.
        initial = str(self.get_parameter('mission_file').value)
        ok, msg = self._load_path(initial, check_running=False)
        self._log(ok, f'Initial mission: {msg}')

        self.add_on_set_parameters_callback(self._on_set_params)
        self.get_logger().info(
            f"mission_manager ready: missions in {self._missions_dir} and {self._upload_dir}; "
            "services ~/load, ~/upload; publishes /mission/active (+ map, legacy topics)"
        )

    def _log(self, ok: bool, msg: str) -> None:
        # Two separate call sites on purpose: rclpy caches the severity per call site and raises
        # "Logger severity cannot be changed between calls" if one line logs at info and later
        # at error (that crashed the node on the first rejected mission).
        if ok:
            self.get_logger().info(msg)
        else:
            self.get_logger().error(msg)

    # ------------------------------------------------------------------ switching

    def _mission_running(self) -> bool:
        return bool(self._active_goals)

    def _load_path(
        self, path: str, *, check_running: bool = True, sync_param: bool = True
    ) -> tuple:
        """Validate and activate a mission file. Returns (ok, message)."""
        if check_running and self._mission_running():
            return False, 'refused: a mission is running (FollowWaypoints goal active)'
        try:
            p = resolve_mission_path(path, [self._missions_dir, self._upload_dir])
            mission = read_mission_file(p)
        except MissionFormatError as exc:
            return False, f'{path}: {exc}'
        self._activate(mission, sync_param=sync_param)
        return True, f'loaded {mission.name} ({len(mission.waypoints)} waypoints) from {p}'

    def _activate(self, mission: MissionDef, *, sync_param: bool = True) -> None:
        self._mission = mission
        if sync_param:
            self._sync_param(mission.source)
        self.get_logger().info(
            f'Active mission: {mission.name} ({len(mission.waypoints)} waypoints) '
            f'from {mission.source}'
        )
        self._publish()

    def _sync_param(self, path: str) -> None:
        """Keep the mission_file parameter showing the active file (without re-loading it)."""
        if str(self.get_parameter('mission_file').value) == path:
            return
        self._internal_param_set = True
        try:
            self.set_parameters([Parameter('mission_file', Parameter.Type.STRING, path)])
        finally:
            self._internal_param_set = False

    def _on_set_params(self, params) -> SetParametersResult:
        for p in params:
            if p.name != 'mission_file' or self._internal_param_set:
                continue
            if p.type_ != Parameter.Type.STRING:
                return SetParametersResult(
                    successful=False, reason='mission_file must be a string'
                )
            # sync_param=False: this parameter set is already in progress (it stores p.value).
            ok, msg = self._load_path(str(p.value), sync_param=False)
            self._log(ok, f'mission_file: {msg}')
            if not ok:
                return SetParametersResult(successful=False, reason=msg)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ services

    def _srv_load(
        self, req: LoadMission.Request, res: LoadMission.Response
    ) -> LoadMission.Response:
        ok, msg = self._load_path(req.path)
        self._log(ok, f'load: {msg}')
        res.success, res.message, res.mission_id = ok, msg, self._mission_id if ok else ''
        return res

    def _srv_upload(
        self, req: UploadMission.Request, res: UploadMission.Response
    ) -> UploadMission.Response:
        name = sanitize_name(req.name)
        path = self._upload_dir / f'{name}.csv'
        if self._mission_running():
            res.success, res.message = (
                False,
                'refused: a mission is running (FollowWaypoints goal active)',
            )
        else:
            try:
                mission = parse_mission_csv(req.csv, name=name, source=str(path))
                write_atomic(path, req.csv)
            except MissionFormatError as exc:
                res.success, res.message = False, f'invalid mission: {exc}'
            except OSError as exc:
                res.success, res.message = False, f'cannot write {path}: {exc.strerror or exc}'
            else:
                self._activate(mission)
                self._publish_catalog()
                res.success, res.mission_id, res.path = True, self._mission_id, str(path)
                res.message = f'uploaded and loaded {name} ({len(mission.waypoints)} waypoints)'
        self._log(res.success, f'upload: {res.message}')
        return res

    # ------------------------------------------------------------------ catalog

    def _catalog_dirs(self) -> list:
        return [(self._missions_dir, 'builtin'), (self._upload_dir, 'uploaded')]

    def _publish_catalog(self) -> int:
        dirs = self._catalog_dirs()
        self._catalog_sig = catalog_signature(dirs)
        msg = MissionCatalog()
        msg.header.stamp = self.get_clock().now().to_msg()
        for e in scan_missions(dirs):
            entry = MissionCatalogEntry(
                name=e.name, file=e.file, path=e.path, source=e.source,
                valid=e.mission is not None, error=e.error,
            )
            if e.mission is not None:
                entry.waypoints = _waypoint_msgs(e.mission, None)
            msg.entries.append(entry)
        self._pub_catalog.publish(msg)
        return len(msg.entries)

    def _poll_catalog(self) -> None:
        if catalog_signature(self._catalog_dirs()) != self._catalog_sig:
            n = self._publish_catalog()
            self.get_logger().info(f'mission files changed: catalog has {n} missions')

    def _srv_refresh(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        n = self._publish_catalog()
        res.success, res.message = True, f'{n} missions'
        return res

    # ------------------------------------------------------------------ inputs

    def _on_goal_status(self, msg: GoalStatusArray) -> None:
        self._active_goals = {
            bytes(s.goal_info.goal_id.uuid)
            for s in msg.status_list
            if s.status in _ACTIVE_GOAL_STATES
        }

    def _on_datum(self, msg: NavSatFix) -> None:
        new = (float(msg.latitude), float(msg.longitude), float(msg.altitude))
        if not datum_changed(self._datum, new):
            return
        if self._datum is None:
            self.get_logger().info(
                f'Datum locked: lat={new[0]:.7f} lon={new[1]:.7f} alt={new[2]:.2f} m'
            )
        else:
            h, v = datum_shift_m(*self._datum, *new)
            self.get_logger().warn(
                f'Datum CHANGED by {h:.2f} m horizontally / {v:.2f} m vertically '
                '(EKF / datum watchdog restarted?): re-transforming the mission. '
                'Missions started from now on use the new '
                'waypoints; a mission already running keeps the old ones.'
            )
        self._datum = new
        self._publish()

    # ------------------------------------------------------------------ output

    def _publish(self) -> None:
        mission = self._mission
        if mission is None:
            return
        self._mission_id = uuid.uuid4().hex[:12]
        now = self.get_clock().now().to_msg()
        enu = waypoints_to_enu(mission.waypoints, self._datum) if self._datum else None

        msg = Mission()
        msg.header.stamp = now
        msg.header.frame_id = 'map'
        msg.id = self._mission_id
        msg.name = mission.name
        msg.source = mission.source
        msg.transformed = enu is not None
        msg.datum_lat, msg.datum_lon, msg.datum_alt = self._datum or (math.nan, math.nan, math.nan)
        msg.waypoints = _waypoint_msgs(mission, enu)
        self._pub_active.publish(msg)

        if self._pub_geojson is not None:
            self._pub_geojson.publish(
                GeoJSON(
                    geojson=json.dumps(
                        {
                            'type': 'FeatureCollection',
                            'properties': {'name': mission.name, 'id': self._mission_id},
                            'features': [
                                {
                                    'type': 'Feature',
                                    'geometry': {'type': 'Point', 'coordinates': [wp.lon, wp.lat]},
                                    'properties': {
                                        'id': i,
                                        'name': f'{mission.name} #{i + 1}',
                                        'action': ACTION_NAMES[wp.action],
                                        'depth_m': wp.depth,
                                    },
                                }
                                for i, wp in enumerate(mission.waypoints)
                            ],
                        }
                    )
                )
            )

        if enu is not None:
            # Legacy, index-aligned with each other (same as the old mission_waypoint_loader).
            arr = PoseArray()
            arr.header.stamp = now
            arr.header.frame_id = 'map'
            arr.poses = [Pose(position=Point(x=e, y=n, z=u)) for e, n, u in enu]
            self._pub_enu.publish(arr)
            meta = Float32MultiArray()
            meta.layout.dim = [MultiArrayDimension(label='waypoint', size=len(enu), stride=3)]
            for wp in mission.waypoints:
                surface = wp.action == ACTION_SURFACE
                meta.data.extend(
                    [
                        1.0 if surface else 0.0,
                        float(wp.rise_cap_m if surface else DEFAULT_DELTA_Z_M),
                        float(wp.hold_s if wp.hold_s > 0.0 else DEFAULT_HOLD_S),
                    ]
                )
            self._pub_meta.publish(meta)

        self.get_logger().info(
            f'Published mission {mission.name} id={self._mission_id}: '
            f'{len(mission.waypoints)} waypoints, '
            + (
                'transformed to map'
                if enu is not None
                else 'waiting for the GNSS datum to transform'
            )
        )


def main() -> None:
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
