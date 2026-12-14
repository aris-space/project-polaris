# config_pkg

## RecorderControllerNode

A ROS2 node that acts as a remote-controlled wrapper around `ros2 bag record`. Send it JSON commands over a topic to start/stop bag recordings and log timestamped events alongside them.

### Topics

| Topic | Direction | Description |
|---|---|---|
| `/polaris/recorder/command` | Subscribed | JSON command payloads |
| `/polaris/recorder/status` | Published (1 Hz) | Current recorder state |

Both topics are configurable via node parameters (`command_topic`, `status_topic`).

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `command_topic` | `/polaris/recorder/command` | Topic to receive commands on |
| `status_topic` | `/polaris/recorder/status` | Topic to publish status on |
| `base_output_dir` | `/ros2_ws/recordings/` | Root directory for bag output (mounted outside Docker) |
| `storage_id` | `mcap` | Bag storage format |

### Commands

Send a JSON payload to the command topic with a `"command"` field:

| Command | Description |
|---|---|
| `start_recording` | Spawns `ros2 bag record` as a subprocess; creates a timestamped output folder |
| `stop_recording` | Gracefully shuts down the bag process (SIGINT → SIGTERM → SIGKILL) |
| `add_instant_event` | Appends a one-shot timestamped entry to `events.jsonl` |
| `start_event` | Marks the start of a named event span in `events.jsonl` (one active at a time) |
| `stop_event` | Marks the end of the active event span |
| `set_metadata` | Updates the `name`, `testname`, and `location` fields used in the folder name |

Example payload:

```json
{
  "command": "start_recording",
  "metadata": {
    "name": "flight_test",
    "testname": "hover_stability",
    "location": "teststand_1"
  },
  "recording_options": {
    "mode": "all"
  }
}
```

### Recording Modes

Controlled via `recording_options.mode` in the command payload:

| Mode | Description |
|---|---|
| `all` (default) | Records every topic (`ros2 bag record -a`) |
| `selection` | Records only the topics listed in `include_topics` |
| `exclude_selection` | Records all topics except those in `exclude_topics` |

### Output Structure

The default output directory is `/ros2_ws/recordings/`, which is mounted as a volume outside the Docker container so recordings persist after the container stops.

Each recording produces a folder named `<name>__<location>__<timestamp>`; the bag inside it
is named `<name>__<location>__<testname>__<timestamp>`:

```
/ros2_ws/recordings/
└── flight_test__teststand_1__20260424_120000/
    ├── flight_test__teststand_1__hover_stability__20260424_120000/   # rosbag files
    ├── recording_metadata.json   # name, testname, location, created_at
    └── events.jsonl              # append-only log of events
```

`events.jsonl` entries look like:

```json
{"type": "instant", "timestamp": "2026-04-24T12:00:05+00:00", "Event": "liftoff"}
{"type": "start",   "timestamp": "2026-04-24T12:00:10+00:00", "Event": "hover_phase"}
{"type": "stop",    "timestamp": "2026-04-24T12:00:30+00:00", "Event": "hover_phase"}
```


### copy-paste autonomy TRUE
So in the autonomy.launch.py file we also start automatically the local ekf (for testing)
```bash
ros2 launch config_pkg start_system.launch.py autonomy:=true odom_local_start:=true
```

That starts the autonomy process but nav2 is not active yet. When ready, activate it:

```bash
ros2 run autonomy_bringup_pkg nav2_activate
```
or manually

```bash
ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}"
```
run actually the mission:
```bash
ros2 run autonomy_bringup_pkg wgs84_mission_starter
```
We need both!
```bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map odom &
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 odom base_link &
ros2 topic pub -r 30 /odom nav_msgs/msg/Odometry "{header: {frame_id: 'odom'}, child_frame_id: 'base_link'}" &
```

# How to start docker (on PC at least)

```bash
docker compose up -d
```
```bash
docker logs jetson-container
```
```bash
docker ps
```
```bash
docker exec -it jetson-container bash
```

When launch terminal not stopping in a other terminal:
```bash
pkill -KILL -f "ros2 launch"
pkill -f ros2
```

Then using colcon build and etc.

```bash
rosdep install --from-paths src/autonomy --ignore-src -r -y
colcon build --packages-up-to autonomy_bringup_pkg orca_nav2 --symlink-install
source install/setup.bash
```
## Start-up from Foxglove (`base.launch.py` + `startup_manager`)

The container starts the **base** by itself after its build (`docker-compose.yaml` command; `START_BASE=0` turns it off):
`foxglove_bridge` + `startup_manager`. Everything else is started from the Foxglove panel **"Start-up (POLARIS)"**
(`top_station/Foxglove-extensions/Startup-POLARIS`, build with `npm install && npm run package`, drag the `.foxe`
onto Foxglove).

- The steps, buttons, hints and their commands are in `config/startup_steps.yaml`: bag, start system (+ health check),
  gyro bias, RTK, SBL topside position, DVL in water, heading calibration, SBL topside heading, SBL go/no-go, EKF,
  heading check + external nav, Nav2, mission. Change order and texts there; the panel needs no rebuild.
- `startup_manager` runs each button's command in its own process group (Stop = SIGINT → SIGTERM → SIGKILL), logs to
  `recordings/startup_logs/<date>/`, and publishes `/startup/state` (JSON, latched, 1 Hz) with a readiness light per
  check. Button presses arrive on `/startup/command` (JSON).
- A step whose prerequisites are not ready shows "waiting for …"; its buttons still run after a confirmation.
- **Missions without restarts.** Step 1 picks the start-up mission (`mission_file`).
  Steps 11 and 12 use the same backend as the **Mission Manager** panel
  (`autonomy_bringup_pkg/mission_control`), so a run started in either panel shows and stops in both:
  - **Activate Nav2** → `/mission_control/activate_nav2`.
  - **Load mission** sets the `mission_file` parameter of `/mission_manager` (switches live). Its list is
    every valid mission file on the vehicle (`/mission_manager/catalog`), default the loaded one.
  - **Run mission (all waypoints)** → `/mission_control/run`.
  - **Go to waypoint N** → `/mission_control/go_to` (N from 1 to the loaded mission's waypoint count).
  - **Stop → hold** cancels the run and keeps the vehicle armed + GUIDED holding position.
  - **Abort → MANUAL** cancels the run, switches to MANUAL and disarms.

  The step shows the loaded mission and the run's progress line from `/mission/progress` (e.g. "Going
  to waypoint 2 of 8 · 12.4 m", "At waypoint 3: holding at the ice 12 / 20 s"). Missions sent from the
  Foxglove Mission Planner (**Send to vehicle**) become the loaded mission the same way.
  See `autonomy_bringup_pkg/README.md` → Missions.
- `start_system.launch.py start_foxglove:=false` is what the panel starts, because the bridge already runs from the base.
  Started by hand without the base, the default `start_foxglove:=true` keeps today's behaviour.

```bash
ros2 launch config_pkg base.launch.py                       # by hand (normally the container does it)
ros2 topic echo /startup/state --once                       # what the panel shows
ros2 topic pub --once /startup/command std_msgs/msg/String '{data: "{\"step\":\"bag\",\"action\":\"start\",\"args\":{\"bag_name\":\"test_01\"}}"}'
```
