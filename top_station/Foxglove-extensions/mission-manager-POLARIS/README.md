# Mission Manager (POLARIS)

A Foxglove panel for running autonomy missions on the vehicle:

- activate Nav2;
- see every mission file on the vehicle with its waypoints, and load one;
- run the mission, or go to one waypoint and hold there;
- stop or abort;
- follow the run on one progress line.

Use the **Mission Planner** panel to draw missions and send them to the vehicle. They then show up here as *uploaded*.

The start-up panel's steps 11 (Nav2) and 12 (Mission) call the **same backend**. A run started in either panel shows, and can be stopped, in both.

## What it shows

| Area | Content |
|---|---|
| Header | **Nav2** active/inactive, with an **Activate Nav2** button while inactive. **Pixhawk** mode and armed state from the heartbeat. |
| Progress | State (Idle, Starting, Navigating, At waypoint, Holding, Stopping, Finished, Stopped, Aborted, Failed), with a coloured edge: cyan = running, amber = holding/stopped, green = finished, red = aborted/failed. Below it, the **progress line**, for example: "Going to waypoint 2 of 8 · 12.4 m", "Reached waypoint 3, surfacing (rise cap 3.0 m)", "At waypoint 3: holding at the ice 12 / 20 s", "At waypoint 5: waiting 4.0 / 30 s", "Holding at waypoint 4 (armed + GUIDED). Abort to end.", "Mission finished: 7/8 waypoints reached (missed: 3)". It also shows a bar for waypoints done and a bar for the current wait/hold, plus the script output under **Output**. |
| Controls | **▶ Run mission**: arm + GUIDED, run all waypoints, then disarm + MANUAL (asks for confirmation). **■ Stop → hold**: cancel the run, stay **armed + GUIDED**; the vehicle holds position and depth. **✕ Abort → MANUAL**: cancel, MANUAL + disarm (asks for confirmation; always enabled while connected). The vehicle's answer to each button is shown under the buttons, including a refusal and its reason. |
| Loaded mission | The waypoints of the active mission: action (pass / wait / surface + hold and rise cap), depth and position. During a run each row shows its status: ✓ reached, ▶ the current waypoint and its phase, ✗ missed. **Go here** drives to that waypoint and holds there (asks for confirmation). |
| Missions on the vehicle | Every `.csv` in the package's `missions/` folder (*built-in*) and in the upload folder (*uploaded*), plus waypoint captures (`.json`). Click a mission to expand its waypoint table. **Load** makes it the active mission without a restart. An invalid file is listed in red with its error. **↻ Refresh** rescans the folders; they are also rescanned every 5 s. |

The vehicle refuses to start a run when:

- a run is already going (including a FollowWaypoints goal started from a terminal);
- Nav2 is inactive;
- the mission still waits for the GNSS datum;
- the waypoint number is out of range.

The panel shows why a button is disabled when you hover over it.

## Stop vs Abort

- **Stop → hold** first ends the current waypoint task immediately (an ice hold or a wait doesn't run to its end). It then cancels the Nav2 goal. The vehicle stays armed in GUIDED and the bridge holds position and depth. If it is stopped while surfacing, it holds at the depth it has reached. Press **Abort** to end the hold.
- **Abort → MANUAL** does the same, then switches the Pixhawk to MANUAL and disarms. The pilot takes over.
- **After Go here**, the vehicle stays armed + GUIDED holding at the waypoint until you press **Abort** (or **Run mission** / **Go here** again).

## Topics and services

| Name | Type | Used for |
|---|---|---|
| `/mission/progress` | `custom_msgs/MissionProgress` (latched, 2 Hz) | progress card, status per waypoint, Nav2 and Pixhawk chips |
| `/mission/active` | `custom_msgs/Mission` (latched) | loaded mission and its waypoints |
| `/mission_manager/catalog` | `custom_msgs/MissionCatalog` (latched) | missions on the vehicle |
| `/mission_manager/load` | `custom_msgs/srv/LoadMission` | **Load** |
| `/mission_manager/refresh` | `std_srvs/srv/Trigger` | **↻ Refresh** |
| `/mission_control/activate_nav2` | `std_srvs/srv/Trigger` | **Activate Nav2** |
| `/mission_control/run` | `std_srvs/srv/Trigger` | **Run mission** |
| `/mission_control/go_to` | `custom_msgs/srv/GoToWaypoint` | **Go here** |
| `/mission_control/stop_hold` | `std_srvs/srv/Trigger` | **Stop → hold** |
| `/mission_control/abort` | `std_srvs/srv/Trigger` | **Abort → MANUAL** |

The backend is `autonomy_bringup_pkg/mission_control.py`, launched with the autonomy stack. It runs the same scripts as the terminal workflow (`nav2_activate`, `wgs84_mission_starter`, `go_to_waypoint --index N`). See `autonomy_bringup_pkg/README.md` → Mission control.

Without services (a recording, or a connection without foxglove_bridge) the panel is read-only. It still shows everything from the latched topics.

## Build and install

```bash
npm install
npm run local-install   # into the local Foxglove app
npm run package         # -> polaris.ros-mission-manager-polaris-<version>.foxe
```

The packaged `.foxe` is kept in `../Exported-Extensions/`.
