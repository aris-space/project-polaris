# autonomy_bringup_pkg

Nav2 bringup for the vehicle: `launch/autonomy.launch.py`, the Nav2 params and behaviour tree,
the mission CSVs and the operator tools (`nav2_activate`, `wgs84_mission_starter`, …).
The start-up mission is the launch argument `mission_file` (see Missions below); switch it live
without a restart.

## On the vehicle

```bash
# Nav2 stack (not activated yet) + mission_manager, as part of the whole system:
ros2 launch config_pkg start_system.launch.py autonomy:=true mission_file:=sbl_line_goldbach.csv

# Activate / deactivate Nav2
ros2 run autonomy_bringup_pkg nav2_activate
ros2 run autonomy_bringup_pkg nav2_deactivate

# Switch the active mission (no restart; refused while a mission runs)
ros2 param set /mission_manager mission_file ice_measurement_goldbach_short.csv

# Whole active mission
ros2 run autonomy_bringup_pkg wgs84_mission_starter

# One waypoint, then hold on station (armed + GUIDED)
ros2 run autonomy_bringup_pkg go_to_waypoint --index 1

# Capture the current position as a waypoint (surface, RTK)
ros2 run autonomy_bringup_pkg capture_waypoint --out <file>.json
```

Both mission tools report when Nav2 gave up on a waypoint ("NOT reached"): the
waypoint follower runs with `stop_on_failure: False`, so the action itself still ends
as "succeeded" in that case.

## Missions (`mission_manager`)

`mission_manager` is the single owner of the **active mission**. It replaces the old
`mission_waypoint_loader` and `mission_waypoints_publisher`.

- **Loading.** It reads a mission file, from `missions/` in this package or from the
  upload folder (`~/.ros/polaris_missions`). As soon as the GNSS datum locks
  (`/gnss_datum`), it transforms the waypoints into the map frame, and does so again
  whenever the datum moves.
- **Publishing.** It publishes everything latched:
  - `/mission/active` (`custom_msgs/Mission`): the typed waypoints with action, hold
    time, depth and map position, plus a mission id.
  - `/mission_waypoints` (GeoJSON): for the Foxglove map.
  - `/mission_waypoints_enu` and `/mission_waypoints_meta`: legacy, index-aligned.
    To be removed once nothing reads them.
- **Switching without a restart.** A new mission is validated first; on any error the
  current one stays active. Switching is refused while a FollowWaypoints goal runs.
  Three ways to switch:

  | How | Command |
  |---|---|
  | Parameter | `ros2 param set /mission_manager mission_file <file>`, or start-up UI step 12 "Load mission" |
  | Service | `ros2 service call /mission_manager/load custom_msgs/srv/LoadMission "{path: pool_mission.csv}"` |
  | Upload | `/mission_manager/upload` (`custom_msgs/srv/UploadMission`, used by the Foxglove Mission Planner's **Send to vehicle**). The CSV text is validated, saved as `~/.ros/polaris_missions/<name>.csv` and loaded. |

- **Who reads it.** `wgs84_mission_starter`, `go_to_waypoint` and the Nav2 waypoint
  task executor `orca_nav2/IceApproachTaskExecutor` all read `/mission/active`. The
  executor finds each waypoint by matching the Nav2 goal's map position (within
  `match_tolerance_m`), not by list index, so `go_to_waypoint --index N` gets
  waypoint N's action.
- **Catalog.** `/mission_manager/catalog` (`custom_msgs/MissionCatalog`, latched) lists
  every mission file on the vehicle, built-in (`missions/`) and uploaded, with its
  waypoints. Invalid files are listed with their error. The catalog is rescanned at
  start-up, after a load or upload, every 5 s, and on `/mission_manager/refresh`
  (Trigger). The Mission Manager panel and start-up step 12 take their mission list from it.

## Mission control (`mission_control`)

`mission_control` runs, stops and reports missions for the Foxglove **Mission Manager**
panel and start-up steps 11/12. Both use the same services, so a run started in one
panel shows, and can be stopped, in the other. It runs the same scripts as the terminal
commands above, as child processes. Their output goes to
`~/.ros/log/mission_control/<mode>.log`.

| Service | Type | Does |
|---|---|---|
| `/mission_control/activate_nav2` | Trigger | `nav2_activate` |
| `/mission_control/run` | Trigger | `wgs84_mission_starter` (all waypoints) |
| `/mission_control/go_to` | `custom_msgs/srv/GoToWaypoint` (`index`, 1-based) | `go_to_waypoint --index N`, then holds there |
| `/mission_control/stop_hold` | Trigger | **Stop → hold**: cancel; stay armed + GUIDED, the bridge holds position and depth |
| `/mission_control/abort` | Trigger | **Abort → MANUAL**: cancel, MANUAL + disarm |

- **Refusals.** A start is refused while:
  - a run is going, or any FollowWaypoints goal is active (also one started from a terminal);
  - Nav2 is inactive;
  - the mission waits for the GNSS datum;
  - the waypoint number is out of range.
- **Stop and Abort** first publish `/mission/abort_task` (`std_msgs/Empty`). This makes
  the waypoint task executor end the current wait, ice hold or rise at once; otherwise
  Nav2 would only cancel after the hold.
  - **Stop** then sends the script SIGUSR1: it cancels the goal and exits without
    touching the Pixhawk. Stopped mid-rise, the vehicle holds the depth it has reached.
    A goal started elsewhere is canceled directly.
  - **Abort** sends SIGINT (the scripts' Ctrl-C path: cancel, MANUAL, disarm). It also
    publishes MANUAL + disarm itself, so it also ends the hold after a go-to.
- **Speed trip.** If the bridge reports an implausible local EKF speed (see the `mavlink_bridge`
  README), the run ends in MANUAL but **stays armed** for the pilot, unlike Abort or a pilot
  intervention.
- **Progress.** `/mission/progress` (`custom_msgs/MissionProgress`, latched, 2 Hz) carries:
  - state, current waypoint, reached / missed;
  - the distance to the waypoint, and the executor's phase (from `/mission/task_state`)
    with its timer;
  - Nav2 and Pixhawk state, and the script output;
  - one text line, e.g. "Going to waypoint 2 of 8 · 12.4 m", "Reached waypoint 3,
    surfacing (rise cap 3.0 m)", "At waypoint 3: holding at the ice 12 / 20 s",
    "Mission finished: 7/8 waypoints reached (missed: 3)".

  The texts come from the pure `mission_progress.py` (tested in
  `test/test_mission_progress.py`).

```bash
ros2 service call /mission_control/go_to custom_msgs/srv/GoToWaypoint "{index: 3}"
ros2 service call /mission_control/stop_hold std_srvs/srv/Trigger
ros2 topic echo /mission/progress --field text
```

### Mission CSV

Header row, then one row per waypoint. Rows whose `lat` starts with `#` are comments.
Parsing is in `autonomy_bringup_pkg/mission_model.py`, with unit tests in
`test/test_mission_model.py`.

| Column | Meaning |
|---|---|
| `lat`, `lon` | WGS84 degrees (required) |
| `depth` | metres below the surface, positive down. z = -depth, independent of the datum altitude. Preferred. |
| `alt` | WGS-84 ellipsoidal height (HAE, not MSL). Used for z only where `depth` is empty. |
| `action` | `pass` (default), `wait` (hold position + depth for `hold_s`), `surface` (rise until the top sensor touches the surface / ice, at most `delta_z_m`, hold contact for `hold_s`, descend back) |
| `hold_s` | seconds; required for `wait` |
| `delta_z_m` | `surface`: maximum rise before aborting. Default: the row's depth. |
| `up_down` | legacy, used only without `action`: 1 = surface. With `hold_s` set and `up_down` 0 or empty, the row is a wait. |

Example, as written by the Mission Planner:

```csv
lat,lon,depth,action,hold_s,delta_z_m
# Mission: Goldbach test · standard depth 1.5 m
47.3288941,8.5727030,1.5,pass,,
47.3288889,8.5726639,2.0,wait,30,
47.3288838,8.5726249,1.5,surface,20,1.5
```

A capture_waypoint `.json` also loads, as a one-waypoint mission.

## Simulation

Simulation, running a mission in the sim, and recording/exporting the PurePursuit tracking errors
(`export_tracking_bag_csv`) are documented in the
[simulation README](../../simulation/README.md#32-run-a-mission-csv).
