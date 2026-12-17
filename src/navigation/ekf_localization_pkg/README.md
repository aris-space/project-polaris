# ekf_localization_pkg

ROS 2 localization stack for the AUV using `robot_localization`. Provides a
two-tier EKF pipeline (local dead-reckoning + GPS-anchored global), a set of
supporting nodes, and a thruster-based DVL fallback for extended DVL outages.

---

## Architecture

```
IMU ──[imu_yaw_correction]──┐
DVL ──────────────────────────┤──> ekf_local (30 Hz) ──> /odometry/filtered/local
Pressure ─────────────────────┘         │
                                 [odometry_validator] ──> datum watchdog (odom anchor)

GPS ──[datum_watchdog]──> /gps/validated ──[gps_to_map_position]──┐
IMU (corrected), DVL, pressure (map frame) ───────────────────────┤
                                                                   └──> ekf_global (20 Hz) ──> /odometry/filtered/global

TF:  map → odom → base_link

Servo PWM ──[thruster_velocity_estimator]  (silent when DVL present,
                │                           activates on DVL dropout)
                └──────────────────────────> /sensors/thruster/odometry_cov
                                                  └──> fused into ekf_local
```

### Local EKF — always running, 30 Hz

Fuses IMU + DVL + pressure. Produces the `odom → base_link` TF and
`/odometry/filtered/local`. Runs from boot with no GPS dependency.

| Sensor | Topic | States fused |
|--------|-------|--------------|
| IMU (XSens MTi 600) | `/imu/data_corrected` (from `imu_yaw_correction`) | Orientation (roll, pitch, yaw), angular velocity |
| DVL (WaterLinked A50) | `/sensors/dvl/odometry_cov` | Linear velocity (vx, vy, vz) |
| Pressure sensor | `/sensors/pressure/pose_enu` | Z-position (depth) |
| Thruster fallback *(optional)* | `/sensors/thruster/odometry_cov` | vx, vy — only when DVL absent (its vz is not fused) |

### Global EKF — spawned on first quality GNSS fix, 20 Hz

Fuses the same raw sensors as the local EKF plus the GNSS position; the local EKF's output
is not fed into it. Produces the `map → odom` TF and `/odometry/filtered/global`. Started by
`gnss_datum_watchdog` once h_acc ≤ 0.5 m.

| Sensor | Topic | States fused |
|--------|-------|--------------|
| IMU | `/imu/data_corrected` | Orientation, angular velocity |
| DVL | `/sensors/dvl/odometry_cov` | Linear velocity (vx, vy, vz) |
| Pressure (map frame, via `pressure_pose_frame_fix`) | `/sensors/pressure/pose_enu_map` | Z-position (depth) |
| GNSS via `gps_to_map_position` | `/odometry/gps_map` | X, Y position (true ENU, map frame) |

Z-position is deliberately excluded from GPS fusion; pressure handles depth.
`navsat_transform_node` is still launched, but the global EKF does not fuse its output
(`/odometry/gps`); see the comments in `config/ekf_global.yaml`.

---

## Nodes

### `ekf_local_node` / `ekf_global_node`

Standard `robot_localization::ekf_node` instances. Config files:
`config/ekf_local.yaml`, `config/ekf_global.yaml`.

Timing: both configs use `sensor_timeout: 0.05` together with
`predict_to_current_time: true`, so on every timer tick (`frequency`: 30 Hz local,
20 Hz global) the filter predicts to the current time and publishes. An earlier
setting, `sensor_timeout: 999999`, kept the filter from predicting between
measurements; the comments in `config/ekf_global.yaml` give the history.

---

### `gnss_datum_watchdog`

Blocks `navsat_transform_node` and `ekf_global_node` from starting until a
quality GNSS fix is confirmed, preventing null-island (0°, 0°) from corrupting
the map frame. After the datum is set, validates every incoming fix by
coordinate range and haversine distance before forwarding it to
`navsat_transform` on `/gps/validated`.

**Quality gate:** `status >= 0`, `|lat| > 0.1°`, `h_acc ≤ h_acc_max_m` (requires
UBX-NAV-HPPOSLLH).

| Parameter | Default | Description |
|-----------|---------|-------------|
| `fix_topic` | `/fix` | Raw NavSatFix input |
| `h_acc_topic` | `/ubx_nav_hp_pos_llh` | UBX accuracy source (empty = disable gate) |
| `h_acc_max_m` | `0.50` | Maximum acceptable horizontal accuracy |
| `max_fix_distance_m` | `100000` | Reject fixes > this distance from datum |
| `use_global_ekf` | `true` | Also launch `ekf_global_node` |
| `local_max_speed_mps` | `3.0` | Local EKF speed above this is implausible (`<= 0` disables the check) |
| `local_speed_trip_after_s` | `0.5` | Above the limit for this long = trip; shorter spikes are ignored |
| `local_speed_recover_after_s` | `2.0` | Time within the limit before the local EKF is trusted (also at start-up) |

**Speed gate** (`speed_gate.py`, shared with `mavlink_bridge` and `ekf_ready`): the datum is
anchored to the local EKF position, so it does not lock until the local EKF speed has been
plausible for 2 s ("Datum lock waits: …"). If the gate trips between the lock and the global EKF
start, the global EKF starts at the GNSS position instead of the local displacement. While it is
tripped, GNSS fixes are not compared with the local EKF. False speeds below the limit are not
detected.

---

### `odometry_validator`

Forwards `/odometry/filtered/local` → `/odometry/filtered/local_validated`
while dropping messages whose `header.stamp` jumps forward by more than
`max_forward_jump_s`. Guards its consumers (the datum watchdog and
`navsat_transform`) against wall-clock stamp glitches
that occur during offline rosbag replay when `/clock` is briefly unavailable,
which would otherwise produce `dt ≈ 3 days` and blow up the predict step.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `max_forward_jump_s` | `60.0` | Reject forward stamp jumps beyond this |
| `max_backward_jump_s` | `1.0` | Reject backward stamp jumps beyond this |

---

### `imu_yaw_correction`

Pre-EKF heading correction. Rotates `/imu/data` orientation about +Z by
`yaw_offset_deg` and republishes on `/imu/data_corrected`, which both EKFs
fuse. On the vehicle it is started by `config_pkg`'s `sensors.launch.py`, not by
`ekf_localization.launch.py`; `ekf_anchored.launch.py` and the offline replay
launches start their own instance. The heading is calibrated by hand (service /
start-up panel step 6), against one of two references:
- **dual antenna** (default when available): the vehicle heading from the two GNSS
  antennas (`/gnss/heading`, see `dual_gnss_heading`), with the vehicle still at the surface;
- **course**: the previous method, a straight forward drive (GNSS course over ground minus
  the crab angle).

The offset is not stored: after a restart of the node it is 0 again.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `yaw_offset_deg` | `0.0` | CCW yaw correction in degrees |
| `input_topic` | `/imu/data` | Raw IMU input |
| `output_topic` | `/imu/data_corrected` | Corrected IMU output |
| `heading_source` | `auto` | `auto` = dual antenna if `/gnss/heading` is valid and fresh at the press, else course; `dual_antenna`; `course` |
| `dual_heading_sigma_max_deg` | `3.0` | Max 1-sigma of one dual-antenna epoch |
| `dual_heading_min_samples` | `10` | Min accepted epochs in the 10 s window (2 Hz) |

**Service:** `~/calibrate_yaw_offset` (`std_srvs/Trigger`) — samples IMU yaw
and the reference over 10 s; offset = reference − circular mean of the raw IMU yaw
(same formula for both references). `~/calibration_result` says which reference was
used (`heading_source`) and, for `auto`, why the dual antenna was not
(`dual_unavailable_reason`).

---

### `dual_gnss_heading`

Vehicle heading from the two GNSS receivers: rear antenna = receiver 1 (M.2, `ublox_dgnss`,
`/ubx_nav_hp_pos_llh`, `/ubx_nav_pvt`, frame `gnss_link`), front antenna = receiver 2 (UART bridge,
`gnss_bringup_pkg/ubx_serial_gnss`, `/gnss2/*`, frame `gnss_link_2`). Epochs are paired by GPS time of week;
heading = bearing rear → front minus the baseline's yaw in `base_link` (from the two static TFs, values in
`gnss_bringup_pkg/config/gnss_antennas.yaml`). Valid only when both receivers are RTK FIXED and the measured
antenna distance matches the frames (± `baseline_tol_m`, 0.05 m). While the frames are blank (0.0), every epoch
is invalid with reason "antenna frames not set". Output `/gnss/heading` (`custom_msgs/GnssHeading`: ENU yaw,
compass heading, sigma = √(h_acc₁² + h_acc₂²) / baseline, baseline measured / expected, RTK state of both).
Started by `config_pkg`'s `sensors.launch.py` (`start_dual_gnss_heading:=true`). Nothing in the EKF uses it.

**Calibration record:** `/calibration/imu_yaw_offset` (`custom_msgs/CalibrationEvent`,
latched): the offset in use, with the time it was set. It is published:
- at node start, with status `startup` (so a restart that resets the offset to 0 is visible with its time);
- after every applied calibration, with status `ok`, `warn_turned` or `warn_crab`. The window holds the IMU
  stamps of the first and last sample;
- when `yaw_offset_deg` is set by hand, with status `set_by_parameter`.

Aborted calibrations leave the offset unchanged and only appear on
`~/calibration_result`, whose JSON now carries `time_s`. See "Calibration records" below.

---

### `heading_check`

Live check of the heading in use (`/imu/data_corrected`) against RTK. The true heading is the course over
ground from `/odometry/gps_map` minus the crab angle from the DVL body velocity. A window is only evaluated
on straight legs at the surface with good GNSS. Started by `config_pkg`'s `sensors.launch.py`
(`start_heading_check:=true`) and stays idle until the EKFs and the GNSS map positions are up.

It publishes the following topics:
- `/heading_check/error_deg` (latched median);
- `/heading_check/status` (JSON);
- `/calibration/heading_check` (`custom_msgs/CalibrationEvent`, one per evaluated window): `value` = this
  window's error, `window_start`/`window_end` = the GNSS samples that bound it, and `detail` = the true,
  our and raw IMU heading plus the suggested `yaw_offset_deg`.

A series of these records over a run gives the heading drift against RTK.

### `calibration_monitor`

Stamped, latched records of calibrations that otherwise leave no time in a bag. They are needed for the
heading start of the thesis particle filter: when the heading was last calibrated, and with what value,
on the Jetson clock. Started by `config_pkg`'s `sensors.launch.py` (`start_calibration_monitor:=true`).

| Topic | Content |
|-------|---------|
| `/calibration/xsens_gyro_bias` | Xsens gyro-bias estimation (no-rotation update), one record per finished run. Watches `/gyro_bias_trigger` and `/status` (`no_rotation_update_status`). Status `ok` (3→0), `aborted` (3→2, bias not updated), `no_start` (trigger without a run), `aborted_before_monitor_start`. The window is when the run started and ended; `detail` holds the trigger time and the duration. `value` = NaN (the driver does not output the bias). |
| `/calibration/sbl_topside_heading` | Topside unit heading (`config/generic` `static_orientation`, deg CW from North), polled over HTTP every 2 s. Status `observed` (first value seen; when it was set is unknown), `changed` (set outside the ROS tools, e.g. in the GUI, between window start and end), `written` (by `sbl_heading_calibration` / `sbl_heading_set`; stamp = time of the write). |

### Calibration records (`custom_msgs/CalibrationEvent`)

`header.stamp` (when the record became final, node clock), `name`, `status`, `value` + `unit`,
`window_start` / `window_end`, `detail` (JSON extras). The publishers are latched (TRANSIENT_LOCAL, depth 1).
`ros2 bag record -a` subscribes latched when all publishers of a topic are latched, so a bag started later
still gets the last record of each topic. The recorder must run with the workspace sourced; otherwise
`custom_msgs` is unknown and the topic is skipped.

```bash
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /calibration/imu_yaw_offset
```

---

### `gnss_anchored_pose`

Simpler alternative to the global EKF. Takes a single GPS fix as a fixed
translation offset from the local EKF origin to the map frame. No ongoing
Kalman fusion of GPS — dead-reckoning only after the anchor is set.

Use when: GPS is available for a short time only, or when global EKF tuning
is not yet complete.

| Parameter | Default | Description |
|-----------|---------|-------------|
| `reanchor_on_each_fix` | `false` | Update offset on every valid fix (causes jumps) |
| `gps_antenna_offset_xyz` | `[0,0,0]` | Lever-arm correction for antenna position |

---

### `global_ekf_to_navsatfix`

Inverse UTM projection of `/odometry/filtered/global` back to lat/lon,
published as `/gps/filtered/global` (NavSatFix). Used for Foxglove map
visualisation and logging.

---

### `thruster_velocity_estimator`

**DVL fallback (static model).** Estimates body-frame surge velocity from the
Pixhawk servo PWM command using fixed parameters (`k=0.780`, `b=0.964`) fitted
on Zermatt 2026-04-29 data. Publishes on `/sensors/thruster/odometry_cov` only
when DVL has been absent for `dvl_timeout_s` (default 3 s). The local EKF fuses
this as `odom1` — see [DVL Fallback](#dvl-fallback-thruster-velocity-model).

For a version that learns `k` and `b` online from DVL data, see
[adaptive_thruster_estimator](../adaptive_thruster_estimator/README.md).

---

### `navsatfix_marker`

Debug utility. Publishes a single NavSatFix point with live-tunable lat/lon/alt
parameters for Foxglove Map panel landmark pins.

---

## Launch Files

| File | Use case |
|------|----------|
| `ekf_localization.launch.py` | **Online** — local + global EKF via GNSS datum watchdog |
| `ekf_anchored.launch.py` | **Online** — local EKF + single-fix anchor (no global EKF) |
| `offline_ekf_replay.launch.py` | Rosbag replay of online stack (`use_sim_time=true`) |
| `offline_anchored_replay.launch.py` | Rosbag replay of anchored stack |
| `navsat_global_ekf.launch.py` | Internal — spawned by `gnss_datum_watchdog` |
| `ekf_global.launch.py` | Standalone global EKF for debugging |

Common arguments (both online launches):

```bash
ros2 launch ekf_localization_pkg ekf_localization.launch.py \
  use_thruster_fallback:=true \    # enable DVL fallback node (default true)
  use_navsat_transform:=true \     # enable GPS (default true)
  gps_fix_topic:=/fix \
  h_acc_topic:=/ubx_nav_hp_pos_llh
```

---

## DVL Fallback: Thruster Velocity Model

### Background

When DVL bottom-lock is lost (shallow water, air bubbles, steep terrain), the
local EKF has no velocity input and falls back to IMU-only dead-reckoning.
Free-acceleration integration drifts at ~0.01–0.05 m/s² due to residual
accelerometer bias — even with the XSens gravity compensation active.

### Model

A power-law model was fitted on the Zermatt 2026-04-29 rectangle survey
recordings (`zermatt_rectangle_04` and `zermatt_rectangle_06`, 1177 s total,
zero measurable current):

```
u   = (servo_ch0_pwm − 1500) / 500          # normalised surge command ∈ [−1, 1]
vx  = 0.780 · sign(u) · |u|^0.964  m/s     # surge velocity (base_link frame)
vy  = 0.0  m/s                              # depth-hold survey; vy RMS < 0.05 m/s
vz  = 0.0  m/s                              # depth-hold mode;   vz RMS < 0.03 m/s
```

The exponent b ≈ 1 means the relationship is nearly linear across the survey
speed range — consistent with viscous-dominant drag at low Reynolds number.
At half-throttle (`u = 0.5`) the model predicts 0.40 m/s; at 80% throttle
(`u = 0.8`) it predicts 0.63 m/s.

### Simulation Results (EKF-level validation, 18 dropout scenarios, both bags)

Results from a faithful replay of the `ekf_local.yaml` Kalman filter (state
`[vx, vy, ax, ay]`, Q from yaml, DVL measurement noise from bag covariances)
with injected DVL dropouts on moving-vehicle intervals (`|vx| > 0.05 m/s`).
Position error is integrated from velocity state error over the dropout window.

| Dropout | No-fallback pos (p50) | Thrust model pos (p50) | Improvement |
|---------|-----------------------|------------------------|-------------|
| 10 s | 0.93 m | **0.53 m** | 1.7× |
| 30 s | 3.26 m | **1.07 m** | 3.1× |
| 60 s | 7.90 m | **1.66 m** | 4.8× |
| 120 s | 17.9 m | **4.08 m** | 4.4× |

EKF velocity uncertainty P[vx] at 120 s dropout:
- No fallback: **6.1 × 10⁻²** (m/s)² — unbounded covariance growth
- Thrust model: **3.0 × 10⁻⁴** (m/s)² — **202× smaller**; EKF stays conditioned

Representative time-series at vx = −0.316 m/s, 60 s dropout:
```
  t=0s  (DVL active):    both methods — vel_err 0.000 m/s
  t=30s (mid-dropout):   no-fallback vel_err 0.148 m/s / 3.17 m
                         thrust model vel_err 0.015 m/s / 0.91 m
  t=60s (dropout end):   no-fallback vel_err 0.299 m/s / 8.84 m
                         thrust model vel_err 0.019 m/s / 2.78 m
  t=75s (DVL restored):  both — vel_err 0.000 m/s, pos_err 11.69 m
                         ← position offset from dropout does NOT recover
```

Note: position error accumulated during a DVL outage is **not corrected** when
DVL returns — only velocity state is updated by the DVL measurement. The global
EKF (GPS via navsat_transform) will eventually correct the map-frame position.

### EKF Covariance

The node publishes with twist covariance:

```
cov_vx = 0.0057 (m/s)²    # fitted residual σ² from Zermatt data
cov_vy = 0.0027 (m/s)²    # assume-zero uncertainty
cov_vz = 0.0009 (m/s)²    # assume-zero uncertainty (depth hold)
```

The DVL covariance diagonal is at least 4.4 × 10⁻⁶ (m/s)² for vx (the stationary
floor in `dvl_a50_pkg`; it was ~1 × 10⁻⁸ when this section was first written), so
the ratio is about 1300× or less. That is still enough for the EKF to follow the
DVL once it recovers, and the node stops publishing then anyway — no manual
switching or parameter changes needed.

### Integration

The node is included unconditionally in `ekf_localization.launch.py` and
`ekf_anchored.launch.py`. The local EKF config (`ekf_local.yaml`) has `odom1`
wired to `/sensors/thruster/odometry_cov`. The node is silent until DVL has
been absent for `dvl_timeout_s` (default 3 s), so it has zero effect during
normal operation.

Two details of "absent":

- A DVL sample counts as present here with 4 good beams (`dvl_min_good_beams`,
  default 4) — the same rule as `min_good_beams` in `dvl_a50_pkg`, which marks
  samples with fewer beams as no-lock. Keep the two equal: with 3 here, a stretch
  of 3-beam samples gave the EKF neither source. The comment at that parameter in
  the node gives the replay results behind the value.
- From node start until the first valid DVL sample the fallback is active at once,
  without the `dvl_timeout_s` wait.

### Limitations

- Model is valid for zero or near-zero water current. In significant current
  the velocity-over-ground estimate will be off by the current magnitude.
- Only surge (forward/backward) is modelled. Lateral velocity during turns is
  not captured; the model outputs `vy = 0` during those periods.
- The servo topic is published at ~2 Hz by MAVLink. Between updates the node
  holds the last known command (zero-order hold).
- The node still publishes `vz = 0`, but the local EKF does not fuse it
  (`odom1_config` in `ekf_local.yaml`, since 2026-11-24): during an outage the
  filter keeps getting vertical speed from the pressure depth, and replays showed
  that the `vz = 0` claim made it worse (real outages 0.047 vs 0.036 m/s error,
  injected ones 0.046 vs 0.020). `vx` and `vy` are fused; they have no other
  source in an outage.

---

## Sensor Fusion Summary

```
State vector (robot_localization, 15 elements):
  [x, y, z, roll, pitch, yaw, vx, vy, vz, droll, dpitch, dyaw, ax, ay, az]

Local EKF inputs:
  IMU            → roll, pitch, yaw, droll, dpitch, dyaw        (always)
  DVL            → vx, vy, vz                                   (always, ~9 Hz)
  Pressure       → z                                            (always, ~50 Hz)
  Thruster model → vx, vy  (high covariance; vz not fused)     (DVL absent only)

Global EKF inputs (same raw sensors, not the local EKF's output):
  IMU            → roll, pitch, yaw, droll, dpitch, dyaw        (always)
  DVL            → vx, vy, vz                                   (always, ~9 Hz)
  Pressure       → z  (map frame)                               (always, ~50 Hz)
  gps_to_map_position → x, y  (GNSS, true ENU)                  (GNSS gate open)
```
