#!/usr/bin/env python3
"""
Polaris SITL: Gazebo Harmonic + ArduSub SITL + the REAL autonomy stack.

    ros2 launch orca_sim_bringup sim_launch.py                 # headless, ground-truth odom
    ros2 launch orca_sim_bringup sim_launch.py gzclient:=True  # Gazebo GUI (native Linux only)
    ros2 launch orca_sim_bringup sim_launch.py ground_truth:=False ice_layer:=True  # real EKF
    ros2 launch orca_sim_bringup sim_launch.py world:=ice.world ice_layer:=True  # under-ice mission

Then, exactly as on the vehicle:
    ros2 run autonomy_bringup_pkg nav2_activate

This file must never grow Nav2 nodes or Nav2 parameters of its own. It includes
autonomy_bringup_pkg/launch/autonomy.launch.py and mavlink_bridge.launch.py
unmodified; the only thing it changes about them is POLARIS_USE_SIM_TIME=1
(honoured only in the :sim image, see autonomy.launch.py) and the MAVLink
connection URLs (see mavlink_bridge/connection.py).

ground_truth:=True (Phase 2 default)
    Gazebo odometry stands in for the local EKF: odom_to_tf publishes TF
    odom->base_link and republishes the odometry on /odometry/filtered/local,
    and an identity map->odom (same stamp) replaces the global EKF. Everything downstream of the
    EKF on the vehicle runs unchanged: Nav2 (odom_topic) and ros2_receiver, which
    forwards /odometry/filtered/local to ArduSub as MAVLink ODOMETRY (external
    nav, see cfg/sub.parm EK3_SRC1_*).

ground_truth:=False
    The vehicle's real localization runs on synthetic sensors: ekf_localization.launch.py
    (ekf_local, gnss_datum_watchdog -> navsat_transform + ekf_global), fed by
    orca_sim_sensors (DVL, IMU, GNSS, SBL) through the vehicle's own conversion nodes
    (odometry_covariance_node, imu_yaw_correction, pressure_z_ned_to_pose, the SBL
    translator and selector). ekf_truth_error compares both EKFs against Gazebo truth.

The synthetic sensors and conversion nodes run in both modes, so the sensor topics can be
inspected even while ground truth drives the vehicle. See orca_sim_sensors/README.md.

WARNING: the Polaris thruster geometry in orca_description is not yet
independently verified. Do not transfer any tuning from this sim to the vehicle
(docs/SIM_MERGE_PLAN.md Phase 4).

Derived from orca4 (Clyde McQueen, MIT) via project-polaris-simulation-personal.
"""

import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    NotSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue

# ArduSub SITL serves one MAVLink client per TCP serial port:
# SERIAL0 5760, SERIAL1 5762, SERIAL2 5763. Receiver, GCS heartbeat and
# publisher each need their own. Values already in the environment win.
_MAVLINK_ENV_DEFAULTS = {
    'MAVLINK_PUBLISHER_URL': 'tcp:127.0.0.1:5760',
    'MAVLINK_RECEIVER_URL': 'tcp:127.0.0.1:5762',
    'MAVLINK_GCS_URL': 'tcp:127.0.0.1:5763',
    'MAVLINK_CONNECT_RETRIES': '90',
    'MAVLINK_CONNECT_DELAY_SEC': '1.0',
}


def _ardusub_home(mission_origin_json: str) -> str:
    """lat,lon,alt,yaw for ``ardusub --home``, from the one mission origin file."""
    with open(mission_origin_json, encoding='utf-8') as f:
        o = json.load(f)
    return f"{float(o['lat'])},{float(o['lon'])},{float(o['alt'])},{float(o.get('yaw', 0.0))}"


_EKF_STARTED = []


def _start_ekf_after_pressure_calibration(event):
    """OnProcessIO callback: include the EKF stack once, on the pressure node's calibration line."""
    if _EKF_STARTED or b'Surface pressure calibrated' not in event.text:
        return None
    _EKF_STARTED.append(True)
    ekf_dir = get_package_share_directory('ekf_localization_pkg')
    return [
        LogInfo(msg='[sim] surface pressure calibrated -> starting the EKF stack'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ekf_dir, 'launch', 'ekf_localization.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'gps_fix_topic': '/gps/selected',
                'use_thruster_fallback': 'false',
            }.items(),
        ),
    ]


def generate_launch_description():
    sim_bringup_dir = get_package_share_directory('orca_sim_bringup')
    orca_description_dir = get_package_share_directory('orca_description')
    autonomy_bringup_dir = get_package_share_directory('autonomy_bringup_pkg')
    mavlink_bridge_dir = get_package_share_directory('mavlink_bridge')
    sim_sensors_dir = get_package_share_directory('orca_sim_sensors')
    pressure_pose_dir = get_package_share_directory('pressure_pose_pkg')
    ice_touch_detection_dir = get_package_share_directory('ice_touch_detection_pkg')

    ardusub_params_file = os.path.join(sim_bringup_dir, 'cfg', 'sub.parm')
    world_file = PathJoinSubstitution(
        [orca_description_dir, 'worlds', LaunchConfiguration('world')])
    ardusub_home = _ardusub_home(
        os.path.join(autonomy_bringup_dir, 'missions', 'default_mission_origin.json'))
    # ArduSub writes eeprom.bin and logs into its cwd; keep them out of the workspace.
    ardusub_cwd = os.path.join(os.path.expanduser('~'), '.ros', 'ardusub_sitl')
    os.makedirs(ardusub_cwd, exist_ok=True)

    ground_truth = LaunchConfiguration('ground_truth')

    return LaunchDescription([
        # Must come first: read by autonomy.launch.py when it is included below.
        SetEnvironmentVariable('POLARIS_USE_SIM_TIME', '1'),
        *[SetEnvironmentVariable(k, EnvironmentVariable(k, default_value=v))
          for k, v in _MAVLINK_ENV_DEFAULTS.items()],

        DeclareLaunchArgument(
            'gzclient', default_value='False',
            description='Launch the Gazebo GUI? Headless by default; GUI works on native Linux only.'),
        DeclareLaunchArgument(
            'ardusub', default_value='True',
            description='Launch ArduSub SITL?'),
        DeclareLaunchArgument(
            'nav', default_value='True',
            description='Launch the Nav2 stack via autonomy_bringup_pkg/autonomy.launch.py?'),
        DeclareLaunchArgument(
            'ground_truth', default_value='True',
            description='True: Gazebo odometry drives TF and /odometry/filtered/local. '
                        'False: the real EKF does (Phase 3).'),
        DeclareLaunchArgument(
            'gcs_url', default_value='udpclient:127.0.0.1:14550',
            description='ArduSub SITL SERIAL5 device for a human GCS (MAVProxy / QGroundControl).'),
        DeclareLaunchArgument(
            'foxglove', default_value='True',
            description='Launch foxglove_bridge on port 8765?'),
        DeclareLaunchArgument(
            'ice_layer', default_value='False',
            description='GNSS under ice: each surfacing randomly gets late RTK, float only, '
                        'or nothing. False: RTK within a few seconds of every surfacing.'),
        DeclareLaunchArgument(
            'world', default_value='sand.world',
            description='World in orca_description/worlds. ice.world: ice layer (z -0.3..0.1 m) '
                        'with a 3 x 3 m hole at the origin; combine with ice_layer:=True.'),
        DeclareLaunchArgument(
            'sensor_seed', default_value='-1',
            description='Random seed for the synthetic sensors (-1 = different every run).'),
        DeclareLaunchArgument(
            'clock_rate_hz', default_value='100.0',
            description='Rate of /clock for ROS nodes (Gazebo steps at 400 Hz). Sim-time timers '
                        'resolve to 1/clock_rate_hz; the fastest timer is the 30 Hz local EKF.'),

        # ArduSub SITL with the JSON physics backend (Gazebo ArduPilotPlugin on 9002).
        # -w wipes eeprom so sub.parm always applies; yaw in --home is ignored (Gazebo owns it).
        # SERIAL0-2 (TCP 5760/5762/5763) belong to mavlink_bridge; SERIAL5 sends to UDP 14550
        # for a human GCS (MAVProxy / QGroundControl), see cfg/sub.parm.
        ExecuteProcess(
            cmd=['ardusub', '-S', '-w', '-M', 'JSON', '--defaults', ardusub_params_file,
                 '-I0', '--home', ardusub_home,
                 '--serial5', LaunchConfiguration('gcs_url')],
            cwd=ardusub_cwd,
            output='screen',
            sigterm_timeout='15',
            sigkill_timeout='5',
            condition=IfCondition(LaunchConfiguration('ardusub')),
        ),

        # Gazebo Sim, headless unless gzclient:=True.
        ExecuteProcess(
            cmd=['gz', 'sim', '-v', '3', '-r', world_file],
            output='screen',
            sigterm_timeout='15',
            sigkill_timeout='5',
            condition=IfCondition(LaunchConfiguration('gzclient')),
        ),
        ExecuteProcess(
            cmd=['gz', 'sim', '-v', '3', '-r', '-s', world_file],
            output='screen',
            sigterm_timeout='15',
            sigkill_timeout='5',
            condition=UnlessCondition(LaunchConfiguration('gzclient')),
        ),

        # Gazebo -> ROS: sim clock, ground-truth odometry, ocean current.
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/model/orca4/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/ocean_current@geometry_msgs/msg/Vector3]gz.msgs.Vector3d',
                '/xsens_imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            ],
            remappings=[('/clock', '/clock_raw'),
                        ('/model/orca4/odometry', '/odom'),
                        ('/xsens_imu', '/sim/xsens/imu_raw')],
            output='screen',
        ),
        # /clock_raw (every physics step) -> /clock at clock_rate_hz. Every rclpy node on sim time
        # pays ~1 ms per /clock message; at the physics rate the ~25 nodes starved Gazebo/ArduSub
        # (real-time factor 0.2-0.4). Measured 2026-10-27 with the 2.5 ms step: 200 Hz -> RTF 0.57,
        # 100 Hz -> RTF 1.01 (thesis sim branch; ported 2026-12-16, pre-PR sim test ran at 0.2x).
        Node(
            package='orca_sim_bringup',
            executable='clock_throttle.py',
            name='clock_throttle',
            parameters=[{'rate_hz': ParameterValue(LaunchConfiguration('clock_rate_hz'),
                                                   value_type=float)}],
            output='screen',
        ),

        # Ground-truth stand-in for ekf_local (odom->base_link + /odometry/filtered/local) ...
        Node(
            package='orca_sim_bringup',
            executable='odom_to_tf.py',
            parameters=[{
                'odom_topic': '/odom',
                'parent_frame_id': 'odom',
                'child_frame_id': 'base_link',
                'republish_topic': '/odometry/filtered/local',
                # ... and for ekf_global: identity map->odom, stamped like the odometry. Not a
                # static TF: PurePursuitController3D refuses a map->odom older than
                # transform_tolerance, and a static one's stamp is frozen at startup.
                'map_frame_id': 'map',
                'use_sim_time': True,
            }],
            output='screen',
            condition=IfCondition(ground_truth),
        ),
        # With ground_truth:=False the EKFs own odom->base_link and map->odom instead.

        # Synthetic DVL / IMU / GNSS / SBL on the vehicle's raw topics, + sensor mount TFs.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_sensors_dir, 'launch', 'sim_sensors.launch.py')),
            launch_arguments={
                'ice_layer': LaunchConfiguration('ice_layer'),
                'world_file': world_file,
                'seed': LaunchConfiguration('sensor_seed'),
                # The startup RTK guarantee waits for the watchdog, which only the EKF runs.
                'startup_rtk': NotSubstitution(ground_truth),
            }.items(),
        ),

        # The vehicle's sensor conversion nodes, with the parameters its launch files use.
        # Their driver launch files can't be included (they start hardware drivers), so the
        # nodes are listed here. SetParameter puts them all on sim time.
        GroupAction([
            SetParameter('use_sim_time', True),
            # dvl_a50_pkg/launch/launch_dvl.launch.py
            Node(
                package='dvl_a50_pkg',
                executable='odometry_covariance_node',
                name='dvl_odometry_covariance',
                namespace='sensors',
                parameters=[{
                    'twist_linear_covariance_model': 'stationary_tep',
                    'dvl_variant': 'performance',
                    'no_lock_variance': 1.0e6,
                    'angular_covariance': 1000000.0,
                    'velocity_stale_timeout_sec': 0.5,
                }],
                output='screen',
            ),
            # /imu/data -> /imu/data_corrected. Gazebo's heading is already true-ENU, so the
            # offset is 0 (sim_imu_node's initial_yaw_offset_deg can add one to calibrate).
            Node(
                package='ekf_localization_pkg',
                executable='imu_yaw_correction',
                name='imu_yaw_correction',
                parameters=[{'yaw_offset_deg': 0.0}],
                output='screen',
            ),
            # /pixhawk/scaled_pressure (SITL Bar30) -> /sensors/pressure/pose_enu
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pressure_pose_dir, 'launch', 'pressure_z_ned_to_pose.launch.py')),
            ),
            # uwgpsg2_translator/launch/launch_uwgpsg2.launch.py, minus the Water Linked HTTP
            # interface (sim_sbl_node publishes its topics instead).
            Node(
                package='uwgpsg2_translator',
                executable='to_navsatfix_translator',
                name='to_navsatfix_translator',
                output='screen',
            ),
            Node(
                package='uwgpsg2_translator',
                executable='selector',
                name='selector',
                parameters=[{
                    'max_horizontal_accuracy_m': 4.0,
                    'horizontal_accuracy_confidence': 0.95,
                    'ubx_nav_hp_pos_llh_topic': '/ubx_nav_hp_pos_llh',
                    'imu_topic': '/imu/data',
                    'imu_heading_stable_window_s': 30.0,
                    'imu_heading_stable_threshold_deg': 0.1,
                    'imu_heading_timeout_s': 600.0,
                }],
                output='screen',
            ),
        ]),

        # ground_truth:=False: the vehicle's localization stack, as config_pkg's
        # navigation.launch.py starts it (gps_fix_topic /gps/selected). use_sim_time must be
        # passed explicitly: the watchdog forwards it to the navsat/ekf_global it spawns.
        # thruster_velocity_estimator is left out: it has no use_sim_time and is being retired.
        #
        # Started only after pressure_z_ned_to_pose has calibrated its surface reference (10 s of
        # sim time at the surface, where the vehicle spawns), not on a fixed 3 s timer. Before the
        # calibration it uses p_surface_pa = 101325 Pa, but SITL's Bar30 pressure is computed from
        # the ABSOLUTE altitude (as if the water surface were at sea level), so the node published
        # z = +hundreds of m for 10 s and then stepped to the real depth. The local EKF took that
        # step and carried it into x/y: 50-400 m local error (thesis sim branch 2026-10-27; the
        # pre-PR sim test 2026-12-16 ran away the same way, ~7 m/s at rest). Waiting for the
        # calibration avoids it without touching vehicle code.
        RegisterEventHandler(
            OnProcessIO(on_stdout=_start_ekf_after_pressure_calibration,
                        on_stderr=_start_ekf_after_pressure_calibration),
            condition=UnlessCondition(ground_truth),
        ),
        Node(
            package='orca_sim_sensors',
            executable='ekf_truth_error',
            name='ekf_truth_error',
            parameters=[{'use_sim_time': True}],
            output='screen',
            condition=UnlessCondition(ground_truth),
        ),

        # The vehicle's MAVLink bridge, unmodified. Only one sim-specific parameter is added from
        # outside: Gazebo's heading is true (imu_yaw_correction runs with yaw_offset_deg 0), so
        # there is nothing to calibrate, and ros2_receiver would otherwise never forward external
        # nav. Then EKF3 (EK3_SRC1_POSZ 6) gets no depth and ALT_HOLD drives the vehicle into the
        # floor. The settle check stays on. When exercising the yaw calibration with
        # sim_imu_node's initial_yaw_offset_deg, set it back to true on /ros2_receiver.
        GroupAction([
            SetParameter('extnav_require_heading_calibration', False),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(mavlink_bridge_dir, 'launch', 'mavlink_bridge.launch.py')),
            ),
        ]),

        # Inputs of orca_nav2/IceApproachTaskExecutor, as on the vehicle:
        # mode_control_node mirrors the Pixhawk heartbeat mode on /mode_control/current_mode
        # (without /joy it never sends mode or arm commands itself), and ice touch detection
        # publishes /ice_touch_detection/touching. In the sim only its geometric check works
        # (top ultrasonic + attitude): the Keller sensor and /imu/acceleration are not simulated.
        GroupAction([
            SetParameter('use_sim_time', True),
            Node(
                package='mode_control_pkg',
                executable='mode_control_node',
                name='mode_control_node',
                output='screen',
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ice_touch_detection_dir, 'launch',
                                 'ice_touch_detection.launch.py')),
            ),
        ]),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{'port': 8765, 'use_sim_time': True}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('foxglove')),
        ),

        # The vehicle's Nav2 stack, unmodified. Delayed so /clock and TF exist first.
        # Starts unconfigured (autostart False), exactly as on the vehicle.
        TimerAction(
            period=5.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(autonomy_bringup_dir, 'launch', 'autonomy.launch.py')),
                    condition=IfCondition(LaunchConfiguration('nav')),
                ),
            ],
        ),
    ])
