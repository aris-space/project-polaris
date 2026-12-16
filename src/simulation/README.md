# Simulation

Gazebo Harmonic + ArduSub SITL (the Polaris fork) + the **real** autonomy stack. Nav2, the
behaviour tree, `mavlink_bridge` and the Nav2 params are the same files the vehicle runs.
The only thing the sim changes about them is `use_sim_time` and the MAVLink connection URLs.

Runs only in the `:sim` Docker image (`POLARIS_SIM=1`), never on the Jetson (`COLCON_IGNORE` is
committed in this directory).

> **No PSC, ATC or PID value may be transferred from this sim to the real vehicle.**
> Thruster geometry, mass and inertia are Polaris values from CAD (`orca_description/scripts/generate_model.py`),
> but they are not yet independently verified, and drag and added mass are hand estimates.
> See `docs/SIM_MERGE_PLAN.md` Phase 4.

- [What runs](#what-runs)
- [1. Get started](#1-get-started)
- [2. Launch the sim](#2-launch-the-sim)
- [3. Using the running sim](#3-using-the-running-sim)
- [Ports](#ports)
- [What is not simulated yet](#what-is-not-simulated-yet)
- [Troubleshooting](#troubleshooting)

---

## What runs

`ros2 launch orca_sim_bringup sim_launch.py` starts:

```
 Gazebo (sand.world, orca4 model w/ Polaris thrusters)
   │  ▲  JSON physics link, UDP 9002
   ▼  │
 ArduSub SITL (FRAME_CONFIG 7, cfg/sub.parm)
   ├─ TCP 5760 ── mavlink_publisher  ─┐
   ├─ TCP 5762 ── ros2_receiver       ├─ mavlink_bridge (unmodified vehicle code)
   ├─ TCP 5763 ── ros2_receiver (GCS heartbeat)
   └─ UDP →14550 ─ free for you: MAVProxy / QGroundControl

 ros_gz_bridge:  /clock, /odom (Gazebo ground truth), /ocean_current, /sim/xsens/imu_raw
 orca_sim_sensors: synthetic DVL, IMU, GNSS, SBL on the vehicle's raw topics + sensor TFs
 vehicle converters: odometry_covariance_node, imu_yaw_correction, pressure_z_ned_to_pose,
                   SBL translator + selector                            (always)
 odom_to_tf:     /odom → TF odom→base_link + /odometry/filtered/local   (ground_truth:=True)
 static TF:      map→odom                                                (ground_truth:=True)
 ekf_localization.launch.py: ekf_local, gnss_datum_watchdog → navsat + ekf_global,
                 ekf_truth_error                                         (ground_truth:=False)
 autonomy.launch.py (after 5 s): Nav2, BT navigator, mission loader, arm watchdog
 foxglove_bridge on ws://localhost:8765
```

With `ground_truth:=True` (the current default), Gazebo's true pose stands in for the EKF.
It is published on the same topic the vehicle's EKF uses, so `ros2_receiver` forwards it to
ArduSub as external navigation exactly as on the boat.

With `ground_truth:=False`, the vehicle's real localization stack runs on the synthetic sensors
(DVL with dropouts and outliers, spiky IMU, noisy Bar30, GNSS that only fixes at the surface, and
range-scaled SBL). See **[`orca_sim_sensors/README.md`](orca_sim_sensors/README.md)** for what
each sensor models, and [`orca_sim_sensors/STATUS.md`](orca_sim_sensors/STATUS.md) for the
decisions and test results.

---

## 1. Get started

The image `ghcr.io/aris-space/project-polaris-docker:sim` (~8 GB, **x86_64 only**) contains Gazebo
Harmonic, ArduSub SITL and the external sim dependencies. It is built from `Dockerfile.sim` in
[aris-space/project-polaris-docker](https://github.com/aris-space/project-polaris-docker); see
that repo to build or publish it. This repo is not copied into the image; it is mounted at
`/ros2_ws`, so your edits never require a new image.

**1. Open the container.** In VS Code: *Dev Containers: Reopen in Container → Polaris SIM*. It pulls
the latest image every time it creates the container, then `entrypoint.sh` installs the workspace
dependencies and builds the workspace.

<details>
<summary>Without VS Code (plain docker)</summary>

```bash
docker run -it --rm --network=host --privileged \
  -e ROS_DOMAIN_ID=38 \
  -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$XAUTHORITY":/tmp/.Xauthority:ro -e XAUTHORITY=/tmp/.Xauthority -e QT_X11_NO_MITSHM=1 \
  --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v "$PWD":/ros2_ws ghcr.io/aris-space/project-polaris-docker:sim \
  bash -lc './entrypoint.sh bash'
```

- Without an NVIDIA GPU and the NVIDIA container toolkit, drop `--gpus all` and
  `NVIDIA_DRIVER_CAPABILITIES`. Gazebo then renders on the CPU, slowly.
- The container user is `polaris` (UID 1000, password-less `sudo`). If your host UID is not 1000,
  add `--user "$(id -u):$(id -g)"` so files written to the workspace stay yours. The devcontainer
  does this for you.
- Don't add `--ipc=host`. Stale Fast DDS shared-memory files in the host's `/dev/shm` can make new
  nodes hang, e.g. `ros2 topic list` stuck in the ros2 daemon.

</details>

**2. Rebuild after changes** inside the container, from `/ros2_ws`:

```bash
colcon build --symlink-install
source install/setup.bash
```

A plain `colcon build` includes the sim packages because the image points `COLCON_DEFAULTS_FILE` at
[`colcon_sim_defaults.yaml`](colcon_sim_defaults.yaml). Add new sim packages there. It skips only
`foxglove_bridge`: the submodule needs a newer Humble, so the sim uses the apt package. With
`--symlink-install`, edits to Python nodes, launch files and `cfg/sub.parm` take effect on the next
launch; C++ (`orca_nav2`) and `package.xml` changes need a rebuild.

**Things to know:**

- **The ROS graph stays on your machine.** The image sets `ROS_LOCALHOST_ONLY=1`, so with
  `--network=host` the sim's `/pixhawk/cmd_vel`, `/pixhawk/arm_cmd` etc. never reach the vehicle or a
  colleague's sim on the same network. Foxglove and MAVLink (QGC) still work from your machine. Set
  `ROS_LOCALHOST_ONLY=0` only if you really need DDS from another machine, and then never use
  `ROS_DOMAIN_ID=37` (the vehicle's).
- **Gazebo GUI** works on native Linux only. It needs `DISPLAY`, the X socket and the X auth cookie
  (`$XAUTHORITY`); the cookie changes at every desktop login, so restart the container after logging
  in again. On macOS/Windows, stay headless and use Foxglove.
- **Apple Silicon** runs the x86_64 image under emulation. It works, but Gazebo is slow.
- The MAVLink URLs (`MAVLINK_*_URL`) don't need to be set; `sim_launch.py` supplies the SITL defaults.

## 2. Launch the sim

```bash
ros2 launch orca_sim_bringup sim_launch.py                  # headless (default)
ros2 launch orca_sim_bringup sim_launch.py gzclient:=True   # with Gazebo GUI (native Linux only)
ros2 launch orca_sim_bringup sim_launch.py ground_truth:=False   # real EKF on the synthetic sensors
```

| Arg | Default | Meaning |
|---|---|---|
| `gzclient` | `False` | Gazebo GUI. Native Linux only; needs X11 (see section 1). |
| `ardusub` | `True` | Start ArduSub SITL. |
| `nav` | `True` | Start Nav2 via the vehicle's `autonomy.launch.py` (unconfigured, like on the boat). |
| `ground_truth` | `True` | `True`: Gazebo pose stands in for the EKF. `False`: the real EKF on the synthetic sensors. |
| `world` | `sand.world` | World in `orca_description/worlds`. `ice.world` adds a physical ice layer, see [3.8](#38-ice-layer-iceworld). |
| `ice_layer` | `False` | GNSS under ice: each surfacing randomly gets late RTK, float only, or nothing. `False`: RTK within a few seconds of every surfacing. |
| `sensor_seed` | `-1` | Random seed for the synthetic sensors (`-1` = different every run). |
| `gcs_url` | `udpclient:127.0.0.1:14550` | ArduSub SERIAL5 device for a human GCS. |
| `foxglove` | `True` | `foxglove_bridge` on port 8765. |

Startup takes about 10 s. It is ready when `ros2 topic echo --once /pixhawk/heartbeat` returns.
Every launch wipes ArduSub's saved parameters (`-w`) and reloads them from `cfg/sub.parm`.

---

## 3. Using the running sim

Open a second shell in the same container (VS Code: new terminal, or
`docker exec -it <container> bash`), then `source /ros2_ws/install/setup.bash`.

### 3.1 Drive it: a Nav2 goal, the same way as on the vehicle

```bash
# 1. GUIDED + arm (via mavlink_bridge, exactly like the operator does on the boat)
ros2 topic pub --once /pixhawk/mode_cmd std_msgs/msg/String "{data: GUIDED}"
ros2 topic pub --once /pixhawk/arm_cmd  std_msgs/msg/Bool   "{data: true}"
ros2 topic echo --once /pixhawk/heartbeat        # armed: true, mode: GUIDED

# 2. bring Nav2 up (it starts unconfigured)
ros2 run autonomy_bringup_pkg nav2_activate      # "Nav2 is active - safe to send missions."

# 3. send a goal in the map frame: x 2 m, y 8 m, 5 m deep
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 8.0, z: -5.0}, orientation: {w: 1.0}}}}"
```

- **Disarm:** `ros2 topic pub --once /pixhawk/arm_cmd std_msgs/msg/Bool "{data: false}"`.
  `nav2_arm_watchdog` then deactivates Nav2 by itself, as on the vehicle.
- **Deactivate Nav2 by hand:** `ros2 run autonomy_bringup_pkg nav2_deactivate`.
- **Mode names** for `/pixhawk/mode_cmd`: `MANUAL`, `STABILIZE`, `ALT_HOLD`, `GUIDED`, `POSHOLD`, `SURFACE`, …
- **To fly a whole mission CSV** instead of a single goal, see [3.2](#32-run-a-mission-csv).
- **Depth is controlled.** The bridge forwards `cmd_vel.linear.z` as heave, so a goal's `z` (map
  frame, negative = below the surface) is reached within the goal checker's `z_goal_tolerance`
  (0.4 m). Use `z: 0.0` to stay at the surface.

### 3.2 Run a mission CSV

The same flow the operator uses on the vehicle: `mission_manager` turns a WGS84 mission CSV into
map-frame waypoints once the GNSS datum locks (`/mission/active`), and `wgs84_mission_starter` sends
them to Nav2 as one `FollowWaypoints` goal. The Foxglove **Mission Manager** panel (or start-up
step 12) does the same through `mission_control`.

**Launch with the real EKF.** `mission_manager` waits for `/gnss_datum`, which only `gnss_datum_watchdog`
(part of the real EKF stack) publishes, so `ground_truth:=True` never gets a mission:

```bash
ros2 launch orca_sim_bringup sim_launch.py ground_truth:=False
```

The synthetic GNSS guarantees an RTK fix at startup, so the datum locks about 30 s after launch,
once the selector's IMU heading gate opens.

**Pick the mission** with the launch argument `mission_file` (a file name from
`autonomy_bringup_pkg/missions/`, or a path), e.g.
`ros2 launch orca_sim_bringup sim_launch.py ground_truth:=False mission_file:=sim_ice_square.csv`.
Switch it while running, without a relaunch:
`ros2 param set /mission_manager mission_file <file>.csv` (or **Load** in the Mission Manager
panel). A bad file is refused and the current mission stays active.

The CSV must lie near the sim origin, the lat/lon/alt in
[`missions/default_mission_origin.json`](../autonomy/autonomy_bringup_pkg/missions/default_mission_origin.json)
(ArduSub `--home` and the synthetic GNSS both use it). `smaller_square.csv` and
`default_wgs84_mission.csv` are written for it; the Goldbach and pool missions are kilometres away.
`alt` is HAE, so `alt` = origin alt (1822.0) is the surface and 1817.0 is 5 m deep.

**Under the ice** (`world:=ice.world`) use `sim_ice_square.csv`: it dives to 2 m inside the hole,
flies a 15 m square west and north of it (on Lake St. Moritz: the origin is 9 m from its east
shore, so the square goes into the lake), runs an ice approach (`up_down`) at its three far
corners, returns under the hole and surfaces. Missions at `alt` 1822.0 can't be flown under
the ice: the vehicle stops about 0.55 m below the surface, outside Nav2's depth tolerance.

`up_down`, `delta_z_m` and `hold_s` drive `orca_nav2/IceApproachTaskExecutor` at each waypoint
(rise until `/ice_touch_detection/touching`, hold, descend). `sim_launch.py` starts its inputs
as on the vehicle: `mode_control_node` (`/mode_control/current_mode`, mirrored from the Pixhawk
heartbeat) and ice touch detection, which in the sim only has its geometric check (top
ultrasonic + attitude): the Keller sensor and `/imu/acceleration` are not simulated.

**Run it** in a second shell:

```bash
# 1. wait for the waypoints (loader logs "Published N ENU waypoints on /mission_waypoints_enu")
ros2 topic echo --once /mission_waypoints_enu

# 2. bring Nav2 up (needs map→odom, i.e. the datum from step 1)
ros2 run autonomy_bringup_pkg nav2_activate        # "Nav2 is active - safe to send missions."

# 3. start the mission: arms + sets GUIDED by itself, then sends the goal
ros2 run autonomy_bringup_pkg wgs84_mission_starter
```

- **Progress:** the starter prints `Heading to WP n/N`; `/mission_status` carries the same `n/N`.
  On success it disarms and sets `MANUAL`.
- **Abort:** Ctrl+C in the starter sets `MANUAL`, cancels the goal and disarms. Disarming or leaving
  GUIDED from elsewhere also cancels it, and `nav2_arm_watchdog` then deactivates Nav2. Run
  `nav2_activate` again before the next mission.
- **Dry run with another origin:** `wgs84_mission_starter --origin lat,lon,alt --file <path.csv>`
  transforms the CSV itself and skips the loader. Both flags are required together, and the origin
  must match the EKF's datum, or every waypoint is shifted by the difference.

#### Record and export tracking errors

`orca_nav2/PurePursuitController3D` publishes six diagnostics while it follows a path
(`publish_tracking_error: true` under each controller in
[`nav2_params.yaml`](../autonomy/autonomy_bringup_pkg/params/nav2_params.yaml), on by default):

| Topic | Type | Meaning |
|---|---|---|
| `/pure_pursuit_cross_track_xy` | `std_msgs/Float64` | horizontal distance to the path polyline (m) |
| `/pure_pursuit_vertical_error` | `std_msgs/Float64` | `robot_z - path_z` at the closest XY point (m) |
| `/pure_pursuit_yaw_error` | `std_msgs/Float64` | shortest angle from path heading to robot yaw (rad, `[-π, π]`) |
| `/pure_pursuit_closest_point_map` | `geometry_msgs/PointStamped` | closest point on the path, map frame |
| `/pure_pursuit_robot_pose_map` | `geometry_msgs/PoseStamped` | robot pose, map frame |
| `/pure_pursuit_robot_twist` | `geometry_msgs/TwistStamped` | twist Nav2 passes to the controller (from odometry) |

`sim_launch.py` does not record anything, so start the bag yourself before the mission. Write it
under `/ros2_ws/recordings/`: that directory is git-ignored and, because the workspace is mounted,
it appears on the host with no `docker cp`.

```bash
ros2 bag record -o /ros2_ws/recordings/sim_$(date +%Y%m%d_%H%M%S) \
  /pure_pursuit_cross_track_xy /pure_pursuit_vertical_error /pure_pursuit_yaw_error \
  /pure_pursuit_closest_point_map /pure_pursuit_robot_pose_map /pure_pursuit_robot_twist \
  /ocean_current /gps/filtered/global
```

`/ocean_current` and `/gps/filtered/global` are optional; the exporter adds them as columns of the
wide CSV (empty if not recorded). Stop the recording with Ctrl+C after the mission, then export:

```bash
ros2 run autonomy_bringup_pkg export_tracking_bag_csv /ros2_ws/recordings/sim_YYYYMMDD_HHMMSS
#   -o <dir>   output directory (default: <bag>/csv_export)
#   --plot     plot the three error scalars (needs matplotlib)
```

| Output file | Content |
|---|---|
| `tracking_errors_long.csv` | every message, one row each: `msg_type` (`float64`, `point`, `pose`, `twist`, `vector3`) and the values in `v0`…`v12` |
| `tracking_errors_wide.csv` | one row per cross-track sample: the three errors, closest point, robot pose, twist, ocean current and GPS, joined as-of on time |
| `gps_filtered_global.csv` | `/gps/filtered/global` lat/lon/alt (header only if not recorded) |
| `tracking_export_README.txt` | column reference |

The CSVs need no ROS, e.g. `pd.read_csv("tracking_errors_wide.csv").describe()`. If the error
topics have 0 messages in `ros2 bag info`, the controller never followed a path while you recorded.

### 3.3 Drive it: raw velocity commands (bypassing Nav2)

`ros2_receiver` turns `/pixhawk/cmd_vel` (`geometry_msgs/Twist`, body frame) into GUIDED
velocity setpoints. It needs GUIDED + armed, and it sends zero if no message arrives for 0.8 s,
so publish at a rate:

```bash
ros2 topic pub -r 10 /pixhawk/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"      # surge
ros2 topic pub -r 10 /pixhawk/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.2}}"     # yaw
```

Don't run this while Nav2 is driving: both publish on `/pixhawk/cmd_vel`. For ramped
tests, there is `scripts/cmd_vel_ramp.py` at the repo root.

### 3.4 Talk to ArduSub directly (MAVProxy, QGroundControl, pymavlink)

The bridge holds all three SITL TCP ports. The free link for you is **SERIAL5, which sends
MAVLink to UDP 14550**, the port every GCS listens on by default.

```bash
# MAVProxy, inside the container
mavproxy.py --master=udpin:0.0.0.0:14550
#   param show FRAME_CONFIG      → 7
#   param set  PSC_POSXY_P 1.0   (lost on next launch: -w reloads sub.parm)
#   mode MANUAL / arm throttle / disarm / status / watch SERVO_OUTPUT_RAW
```

- **QGroundControl** on the same Linux host connects to UDP 14550 automatically when the container
  runs with `--network=host`. (Tested so far with MAVProxy/pymavlink inside the container only.)
- Only one program can listen on 14550. To use QGC and MAVProxy together, start MAVProxy with
  `--out=udp:127.0.0.1:14551` and point the second tool at 14551.
- **Persistent parameter changes** go in `orca_sim_bringup/cfg/sub.parm`, not via the GCS.
- **Scripting:**
  ```python
  from pymavlink import mavutil
  m = mavutil.mavlink_connection("udpin:0.0.0.0:14550"); m.wait_heartbeat()
  ```
- **SITL files:** `eeprom.bin` and dataflash logs (`logs/*.BIN`) are written to `~/.ros/ardusub_sitl/`
  in the container, which is not in the workspace. Copy them out if you want to keep a log.
- Arming or changing mode from the GCS works, but it bypasses what the vehicle operator does.
  Prefer the ROS topics in 3.1 when testing autonomy.

### 3.5 ROS topics worth watching

| Topic | Type | What |
|---|---|---|
| `/pixhawk/heartbeat` | `mavros_msgs/State` | armed / mode / connected, from ArduSub |
| `/pixhawk/cmd_vel` | `geometry_msgs/Twist` | velocity Nav2 (or you) sends to ArduSub |
| `/pixhawk/servo_output_raw` | `std_msgs/Int16MultiArray` | 6 thruster PWMs (1500 = stop) |
| `/pixhawk/attitude_quaternion` | `geometry_msgs/Quaternion` | ArduSub's attitude |
| `/pixhawk/scaled_pressure` | `sensor_msgs/FluidPressure` | SITL barometer |
| `/pixhawk/DEPTH_TARGET`, `DEPTH_ACHIEVED`, `DEPTH_VELOCITY`, `PID_ACCZ` | `Float32` / array | depth controller telemetry |
| `/odom` | `nav_msgs/Odometry` | Gazebo **ground truth** |
| `/odometry/filtered/local` | `nav_msgs/Odometry` | what Nav2 and ArduSub use as the vehicle pose (= `/odom` while `ground_truth:=True`) |
| `/tf`, `/tf_static` | | `map → odom → base_link` |
| `/clock` | `rosgraph_msgs/Clock` | sim time; every node runs with `use_sim_time: True` |
| `/ocean_current` | `geometry_msgs/Vector3` | current applied in Gazebo (you can publish to it, see [3.8](#38-ocean-current)) |
| `/imu/data`, `/sensors/dvl/velocity`, `/fix`, `/waterlinked_ugps/navsatfix`, `/gps/selected` | | synthetic sensors and the vehicle's selector (see `orca_sim_sensors/README.md`) |
| `/sim/ekf_error/{local,global}/horizontal` | `std_msgs/Float64` | EKF error against ground truth (`ground_truth:=False`) |

Useful checks:

```bash
ros2 topic hz /odometry/filtered/local                        # ~50 Hz
ros2 topic echo /pixhawk/servo_output_raw --field data
ros2 param get /controller_server use_sim_time                # True
ros2 run tf2_tools view_frames                                # writes frames.pdf
ros2 bag record -o sim_run /odom /odometry/filtered/local /pixhawk/cmd_vel /pixhawk/servo_output_raw /tf
```

### 3.6 Gazebo side

```bash
gz topic -l                                                       # all gz topics
gz topic -e -t /model/orca4/joint/thruster1_joint/cmd_thrust      # thrust ArduSub commands (N)
gz topic -e -t /model/orca4/pose
```

Thrusters are `thruster1..6`, matching `MOT_1..MOT_6` (see `orca_description/scripts/generate_model.py`).
For the GUI, relaunch with `gzclient:=True` (native Linux only, see section 1).

### 3.7 Foxglove

Open Foxglove → *Open connection* → `ws://localhost:8765`. The bridge runs inside the sim and
uses sim time. Add a 3D panel with the `map` fixed frame to see TF and the Nav2 path.

### 3.8 Ocean current

```
you / current_vector_node.py ─ROS /ocean_current─▶ ros_gz_bridge ─gz /ocean_current─▶ Hydrodynamics plugin (orca4)
```

- **What it does:** the Gazebo Hydrodynamics plugin (`model.sdf.in`) computes drag and added mass
  from the vehicle's velocity **relative to the water**. A current therefore pushes the vehicle
  along with it, by an amount set by the drag coefficients in `generate_model.py`. Buoyancy and
  thrust are unaffected.
- **Message:** the vector is a water velocity in **m/s, world frame** (Gazebo ENU: x east,
  y north, z up), not body frame.
- **Direction:** the bridge is ROS → Gazebo only. Nothing publishes on `/ocean_current`; you do.
- **The last value sticks.** The plugin keeps applying the last current it received. Stopping
  the publisher does not stop the current, so publish zeros to clear it.
- **QoS:** the bridge subscribes with `transient_local` durability. A default (volatile)
  publisher won't connect, so pass `--qos-durability transient_local`.

Constant current, set by hand:

```bash
ros2 topic pub --once --qos-durability transient_local /ocean_current geometry_msgs/msg/Vector3 "{x: 0.3, y: 0.0, z: 0.0}"
ros2 topic pub --once --qos-durability transient_local /ocean_current geometry_msgs/msg/Vector3 "{}"   # clear
```

Time-varying current: `current_vector_node.py` publishes at 20 Hz. `sim_launch.py` does **not**
start it, so run it yourself:

```bash
ros2 run orca_sim_bringup current_vector_node.py --ros-args \
  -p direction:=con_x -p amplitude:=0.3 -p noise_stddev:=0.05
ros2 param set /current_vector amplitude 0.5                       # change while running
```

| `direction` | Profile on the named axes |
|---|---|
| `con_x` `con_y` `con_z` `con_xy` `con_xz` `con_yz` `con_xyz` | constant `amplitude` |
| `dir_x` `dir_y` `dir_z` `xy` `xz` `yz` `xyz` | sine: `amplitude · sin(2π t / period)` |
| `ramp_x` … `ramp_xyz` | ramp: `amplitude/10 · t` (unbounded, keeps growing) |
| `''` (default) | zero |

| Param | Default | Meaning |
|---|---|---|
| `amplitude` | `0.0` | m/s |
| `period` | `0.0` | s, sine profiles only (`0` → no oscillation) |
| `noise_stddev` | `0.08` | m/s, first-order Gauss-Markov noise; only on axes whose letter appears in `direction`. `0` disables it |
| `noise_time_constant` | `1.5` | s, noise correlation time (`0` → white noise) |

When you stop the node, the last value it sent stays in effect, so clear it with the zero
publish above. Use the current for qualitative robustness tests, e.g. holding a line against a
cross-current. Compare `/odom` with the Nav2 path and watch `/pixhawk/servo_output_raw`. Drag is
hand-estimated, so the drift it produces is not a real disturbance-rejection number.

---

### 3.8 Ice layer (`ice.world`)

```bash
ros2 launch orca_sim_bringup sim_launch.py world:=ice.world ice_layer:=True gzclient:=True ground_truth:=False
```
- **Mission:** pass `mission_file:=sim_ice_square.csv` (or load it live, see 3.2).
- **Ice:** static model `ice_layer`, z = −0.3 … +0.1 m over the whole 200 × 200 m scene, with a
  **3 × 3 m hole centred on the origin**, where the vehicle spawns. It is a collision barrier: the
  vehicle cannot pass through it, only surface in the hole. `world:=ice.world` only adds the
  physical ice; `ice_layer:=True` is the separate GNSS behaviour at surfacing.
- **Vehicle hitbox:** the buoyancy box plus two upright tower cylinders (Ø 160 mm, at x = ±0.25 m,
  an estimate) up to the tower top, 0.2535 m above `base_link` (Keller sensor + 0.136 m). Under the
  ice the vehicle stops at `base_link` z = −0.5535 with both towers touching. Hull, thrusters and propellers have no collision, so near
  the hole edge they can visually overlap the ice.
- **Top ultrasonic:** `/top/ultrasonic/distance` from `orca_sim_sensors`, a perfect upward ray
  that reads 0.148 m when the towers touch level ice and 0.0 beyond its 2.5 m range. See
  `orca_sim_sensors/README.md`.

To change the ice, edit `worlds/ice.world`. Keep the ice as axis-aligned `<box>` collisions of the
`ice_layer` model: the ultrasonic ray-casts against exactly those.

**Run the mission**, as on the vehicle (with `sim_ice_square.csv` loaded, see 3.2):

```bash
ros2 topic echo --once /mission_waypoints_enu   # wait until the datum locks (about 30 s)
ros2 run autonomy_bringup_pkg nav2_activate
ros2 run autonomy_bringup_pkg wgs84_mission_starter
```

## Ports

| Port | Proto | Used by |
|---|---|---|
| 5760 | TCP | SITL SERIAL0 ↔ `mavlink_publisher` (`MAVLINK_PUBLISHER_URL`) |
| 5762 | TCP | SITL SERIAL1 ↔ `ros2_receiver` (`MAVLINK_RECEIVER_URL`) |
| 5763 | TCP | SITL SERIAL2 ↔ `ros2_receiver` GCS heartbeat (`MAVLINK_GCS_URL`) |
| 14550 | UDP | SITL SERIAL5 → your GCS (`gcs_url` launch arg) |
| 9002 | UDP | ArduSub ↔ Gazebo `ArduPilotPlugin` (JSON physics) |
| 8765 | TCP | Foxglove bridge |

SITL serves **one client per TCP port**. If you point a GCS at 5760/5762/5763, you knock the bridge off.

## What is not simulated yet

| Missing | Consequence | Tracked in |
|---|---|---|
| DVL dead reckoning, seafloor shape | the DVL assumes a flat bottom at z = −10 m | `orca_sim_sensors/STATUS.md` |
| `thruster_velocity_estimator` | not started in the sim (no `use_sim_time`, being retired) | `orca_sim_sensors/STATUS.md` D9 |
| Verified dynamics | don't transfer tuning (see top of this file) | Phase 4 |
| Polaris hull mesh | the model still *looks* like a BlueROV2 | T4.4 |

## Troubleshooting

- **`ros2_receiver` keeps retrying the connection.** ArduSub isn't up yet (it gets 90 × 1 s). If it
  never connects, look for an `ardusub` error in the launch output, or check whether something
  else holds 5760/5762/5763: `ss -ltnp | grep 576`.
- **Everything seems frozen / timestamps are 0.** Nothing is publishing `/clock`. Gazebo didn't start,
  or ros_gz_bridge died. Check `ros2 topic hz /clock`.
- **Two sims on one machine.** With `--network=host`, they share ports and, even with
  `ROS_LOCALHOST_ONLY=1`, the ROS graph. Run one sim at a time, or give the second container its own
  network (drop `--network=host`) and its own `ROS_DOMAIN_ID`.
- **Wrong vehicle behaviour after bumping ArduSub.** Only the `polaris-pressure-filter` /
  `polaris-custom-frame` branches have the Polaris mixer. `master` flies a 3-thruster SIMPLEROV.
  Quick check: a pure surge command should move only servo 1 in `/pixhawk/servo_output_raw`.
- **`POLARIS_USE_SIM_TIME=1 outside the simulation image`.** You launched `autonomy.launch.py`
  with sim time outside the `:sim` image. This is intentional: sim time on hardware freezes every node.

## Layout

| Package | What |
|---|---|
| `orca_description/` | Gazebo model (`models/orca4`, generated from `model.sdf.in` by `scripts/generate_model.py`) and `worlds/sand.world` |
| `orca_sim_bringup/` | `launch/sim_launch.py`, `cfg/sub.parm` (ArduSub SITL params), `odom_to_tf.py`, `current_vector_node.py` |
| `orca_sim_sensors/` | synthetic DVL, IMU, GNSS, SBL + `ekf_truth_error`; see its `README.md` and `STATUS.md` |
| `simulation.repos` | external sim deps baked into the image (`bluerov2_gz`, `ros2_shared`, `ardupilot_gazebo`); project-polaris-docker keeps a copy, so change both |
| `colcon_sim_defaults.yaml` | makes a plain `colcon build` in the `:sim` image include the sim packages |

`model.sdf` is generated. Edit `model.sdf.in` / `generate_model.py`, then run
`python3 scripts/generate_model.py models/orca4/model.sdf.in models/orca4/model.sdf 0`.

## Attribution

`orca_description` and parts of `orca_sim_bringup` are derived from
[orca4](https://github.com/clydemcqueen/orca4) by Clyde McQueen, MIT licensed — see `LICENSE`
in this directory. Adapted for Polaris via Paul Zambelli's `project-polaris-simulation-personal`.
