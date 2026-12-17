import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from config_pkg.constants import Ports


def _truthy(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ("true", "1", "yes", "on")


def check_serial_ports(context, *args, **kwargs):
    """Refuse to start when the second GNSS receiver shares a bridge UART with another enabled sensor.

    Two processes on one tty corrupt each other's bytes (the ping sonar and the ultrasonics also write requests),
    and a lock does not help (pyserial's exclusive flag is advisory; root ignores TIOCEXCL). So this is a loud
    launch error, not a silent switch-off: decide which device owns the port and set the matching start_* arg.
    """
    if not _truthy(context, "start_gnss2"):
        return []
    users = {
        "start_ping_sonar": ("ping sonar", Ports.PING_SONAR_PORT),
        None: ("top ultrasonic (always started)", Ports.TOP_ULTRASONIC_PORT),
    }
    clashes = [
        label if arg is None else f"{label} ({arg})"
        for arg, (label, port) in users.items()
        if port == Ports.GNSS2_PORT and (arg is None or _truthy(context, arg))
    ]
    if clashes:
        raise RuntimeError(
            f"Serial port clash on {Ports.GNSS2_PORT}: the second GNSS receiver (Ports.GNSS2_PORT) and "
            f"{', '.join(clashes)} would both open it. Set that sensor's start_* argument to false, set "
            "start_gnss2:=false, or change Ports.GNSS2_PORT in config_pkg/constants.py."
        )
    return []


def generate_launch_description():
    # IncludeLaunchDescription arguments must remain launch substitutions/strings.
    gnss_respawn_arg_value = LaunchConfiguration("gnss_respawn", default="true")
    ultrasonic_respawn_arg_value = LaunchConfiguration(
        "ultrasonic_respawn", default="false"
    )
    # temperature_respawn_arg_value = LaunchConfiguration(
    #     "temperature_respawn", default="true"
    # )
    xsens_respawn_arg_value = LaunchConfiguration("xsens_respawn", default="true")
    start_calibration_monitor_arg_value = LaunchConfiguration(
        "start_calibration_monitor", default="true"
    )
    start_heading_check_arg_value = LaunchConfiguration("start_heading_check", default="true")
    start_imu_yaw_correction_arg_value = LaunchConfiguration(
        "start_imu_yaw_correction", default="true"
    )
    start_gnss2_arg_value = LaunchConfiguration("start_gnss2", default="true")
    start_dual_gnss_heading_arg_value = LaunchConfiguration(
        "start_dual_gnss_heading", default="true"
    )
    start_ping_sonar_arg_value = LaunchConfiguration("start_ping_sonar", default="false")

    dvl_respawn_arg_value = LaunchConfiguration("dvl_respawn", default="true")
    keller_respawn_arg_value = LaunchConfiguration("keller_respawn", default="true")
    usb_cam_respawn_arg_value = LaunchConfiguration("usb_cam_respawn", default="false")
    uwgpsg2_respawn_arg_value = LaunchConfiguration("uwgpsg2_respawn", default="true")
    ping_sonar_respawn_arg_value = LaunchConfiguration(
        "ping_sonar_respawn", default="true"
    )
    jetson_temperature_respawn_arg_value = LaunchConfiguration(
        "jetson_temperature_respawn", default="true"
    )
    enable_water_sos_arg_value = LaunchConfiguration("enable_water_sos", default="true")
    water_sos_respawn_arg_value = LaunchConfiguration(
        "water_sos_respawn", default="true"
    )
    bms_respawn_arg_value = LaunchConfiguration("bms_respawn", default="true")
    respawn_delay_arg_value = LaunchConfiguration("respawn_delay", default="2.0")
    use_ntrip_arg_value = LaunchConfiguration("use_ntrip")
    ntrip_use_https_arg_value = LaunchConfiguration("ntrip_use_https")
    ntrip_host_arg_value = LaunchConfiguration("ntrip_host")
    ntrip_port_arg_value = LaunchConfiguration("ntrip_port")
    ntrip_mountpoint_arg_value = LaunchConfiguration("ntrip_mountpoint")
    ntrip_version_arg_value = LaunchConfiguration("ntrip_version")
    ntrip_username_arg_value = LaunchConfiguration("ntrip_username")
    ntrip_password_arg_value = LaunchConfiguration("ntrip_password")

    # Reuse launch args so local actions honor CLI overrides.
    ping_sonar_respawn = ping_sonar_respawn_arg_value
    jetson_temperature_respawn = jetson_temperature_respawn_arg_value
    respawn_delay = respawn_delay_arg_value

    # 1. Find the path to the child package
    gnss_bringup_pkg_dir = get_package_share_directory("gnss_bringup_pkg")
    ultrasonic_driver_pkg_dir = get_package_share_directory("ultrasonic_driver")
    # temperature_sensor_pkg_dir = get_package_share_directory("temperature_sensor_pkg")
    xsens_mti_pkg_dir = get_package_share_directory("xsens_mti_ros2_driver")
    dvl_a50_pkg_dir = get_package_share_directory("dvl_a50_pkg")
    keller_26x_pkg_dir = get_package_share_directory("keller_26x_pkg")
    usb_cam_pkg_dir = get_package_share_directory("usb_cam_pkg")
    uwgpsg2_translator_pkg_dir = get_package_share_directory("uwgpsg2_translator")
    water_properties_pkg_dir = get_package_share_directory("water_properties_pkg")
    bms_pkg_dir = get_package_share_directory("bms_pkg")

    gnss_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gnss_bringup_pkg_dir, "launch", "launch_gnss_x20p.launch.py")
        ),
        launch_arguments={
            "respawn": gnss_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
            "start_gnss2": start_gnss2_arg_value,
            "use_ntrip": use_ntrip_arg_value,
            "ntrip_use_https": ntrip_use_https_arg_value,
            "ntrip_host": ntrip_host_arg_value,
            "ntrip_port": ntrip_port_arg_value,
            "ntrip_mountpoint": ntrip_mountpoint_arg_value,
            "ntrip_version": ntrip_version_arg_value,
            "ntrip_username": ntrip_username_arg_value,
            "ntrip_password": ntrip_password_arg_value,
        }.items(),
    )

    ultrasonic_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ultrasonic_driver_pkg_dir, "launch", "top.launch.py")
        ),
        launch_arguments={
            "respawn": ultrasonic_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    # temperature_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(
    #             temperature_sensor_pkg_dir,
    #             "launch",
    #             "launch_temperature_sensors.launch.py",
    #         )
    #     ),
    #     launch_arguments={
    #         "respawn": temperature_respawn_arg_value,
    #         "respawn_delay": respawn_delay_arg_value,
    #     }.items(),
    # )

    xsens_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(xsens_mti_pkg_dir, "launch", "xsens_mti_node.launch.py")
        ),
        launch_arguments={
            "respawn": xsens_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    # Heading correction between the Xsens driver and the EKF: rotates /imu/data by the
    # calibrated yaw offset and republishes it on /imu/data_corrected, which both EKFs,
    # navsat_transform and the mavlink_bridge external-navigation gate read.
    # Started here (with the IMU driver) and not in the EKF launch, because the yaw offset
    # only lives in this node: it must be running before the EKF so the heading can be
    # calibrated first, and it must survive an EKF restart.
    # No respawn: a restarted node would come back with yaw_offset_deg = 0 (uncalibrated).
    imu_yaw_correction_node = Node(
        package="ekf_localization_pkg",
        executable="imu_yaw_correction",
        name="imu_yaw_correction",
        output="screen",
        parameters=[
            {
                "input_topic": "/imu/data",
                "output_topic": "/imu/data_corrected",
            }
        ],
        condition=IfCondition(start_imu_yaw_correction_arg_value),
    )

    # Vehicle heading from the two GNSS antennas (rear = /ubx_nav_hp_pos_llh, front = /gnss2/...), both RTK fixed,
    # minus the antenna baseline's yaw from the TFs base_link -> gnss_link / gnss_link_2: /gnss/heading.
    # Reference of the manual heading calibration in imu_yaw_correction (heading_source auto / dual_antenna).
    dual_gnss_heading_node = Node(
        package="ekf_localization_pkg",
        executable="dual_gnss_heading",
        name="dual_gnss_heading",
        output="screen",
        # Antenna frames from the CAD (gnss_antennas.yaml, 2026-12-10): the temporary "assume on the x axis"
        # mode is off. Baseline tolerance 0.08 m: CAD 0.798 m vs measured RTK 0.747-0.779 m (phase centre).
        parameters=[{"assume_x_baseline": False, "baseline_tol_m": 0.08}],
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(start_dual_gnss_heading_arg_value),
    )

    # Sound-speed corrected SBL fixes, always on (independent of sbl_mode / the EKF, NOT fused):
    # /waterlinked_ugps/navsatfix_corrected (vendor fix rescaled) and /waterlinked_ugps/navsatfix_own (own range
    # solve). Sound speed from water_sound_speed (/sensors/water/speed_of_sound_m_s).
    sbl_corrected_fix_node = Node(
        package="ekf_localization_pkg",
        executable="sbl_corrected_fix",
        name="sbl_corrected_fix",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(LaunchConfiguration("start_sbl_corrected_fix", default="true")),
    )

    # Live check of the heading in use against the RTK course (minus the DVL crab angle) on straight
    # surface legs: /heading_check/error_deg, /heading_check/status and the stamped record
    # /calibration/heading_check. Idle until the EKFs and the GNSS map positions are up.
    heading_check_node = Node(
        package="ekf_localization_pkg",
        executable="heading_check",
        name="heading_check",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(start_heading_check_arg_value),
    )

    # Stamped, latched records of calibrations that otherwise leave no time in a bag (for the heading
    # start of the particle filter): Xsens gyro-bias estimation (/calibration/xsens_gyro_bias) and the
    # topside unit heading (/calibration/sbl_topside_heading, polled over HTTP). The yaw-offset record
    # (/calibration/imu_yaw_offset) is published by imu_yaw_correction itself.
    calibration_monitor_node = Node(
        package="ekf_localization_pkg",
        executable="calibration_monitor",
        name="calibration_monitor",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(start_calibration_monitor_arg_value),
    )

    dvl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(dvl_a50_pkg_dir, "launch", "launch_dvl.launch.py")
        ),
        launch_arguments={
            "respawn": dvl_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    keller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(keller_26x_pkg_dir, "launch", "keller_26x.launch.py")
        ),
        launch_arguments={
            "respawn": keller_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    usb_cam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(usb_cam_pkg_dir, "launch", "launch_cameras_opt.launch.py")
        ),
        launch_arguments={
            "respawn": usb_cam_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    uwgpsg2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(uwgpsg2_translator_pkg_dir, "launch", "launch_uwgpsg2.launch.py")
        ),
        launch_arguments={
            "respawn": uwgpsg2_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    water_sos_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(water_properties_pkg_dir, "launch", "water_sos.launch.py")
        ),
        condition=IfCondition(enable_water_sos_arg_value),
        launch_arguments={
            "respawn": water_sos_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    bms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bms_pkg_dir, "launch", "launch_bms.launch.py")
        ),
        launch_arguments={
            "respawn": bms_respawn_arg_value,
            "respawn_delay": respawn_delay_arg_value,
        }.items(),
    )

    ping_sonar_node = Node(
        package="ping_sonar",
        executable="ice_measurement",
        name="ice_measurement_publisher",
        output="screen",
        respawn=ping_sonar_respawn,
        respawn_delay=respawn_delay,
        condition=IfCondition(start_ping_sonar_arg_value),
    )

    jetson_temperature_node = Node(
        package="jetson_temperature",
        executable="jetson_temperature",
        name="jetson_temperature_monitor_node",
        output="screen",
        respawn=jetson_temperature_respawn,
        respawn_delay=respawn_delay,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gnss_respawn",
                default_value="true",
                description="Respawn GNSS bringup nodes if they exit/crash.",
            ),
            DeclareLaunchArgument(
                "ultrasonic_respawn",
                default_value="true",
                description="Respawn ultrasonic nodes if they exit/crash.",
            ),
            # DeclareLaunchArgument(
            #     "temperature_respawn",
            #     default_value="true",
            #     description="Respawn temperature sensor nodes if they exit/crash.",
            # ),
            DeclareLaunchArgument(
                "xsens_respawn",
                default_value="true",
                description="Respawn Xsens IMU nodes if they exit/crash.",
            ),
            DeclareLaunchArgument(
                "start_imu_yaw_correction",
                default_value="true",
                description=(
                    "Start imu_yaw_correction (/imu/data -> /imu/data_corrected). "
                    "Set false only if the node is started by hand; two instances "
                    "would both publish /imu/data_corrected."
                ),
            ),
            DeclareLaunchArgument(
                "start_gnss2",
                default_value="true",
                description=(
                    "Start the serial driver of the second GNSS receiver (front antenna) on "
                    f"Ports.GNSS2_PORT = {Ports.GNSS2_PORT} -> /gnss2/*."
                ),
            ),
            DeclareLaunchArgument(
                "start_dual_gnss_heading",
                default_value="true",
                description="Start dual_gnss_heading: vehicle heading from the two RTK antennas (/gnss/heading).",
            ),
            DeclareLaunchArgument(
                "start_sbl_corrected_fix",
                default_value="true",
                description="Start sbl_corrected_fix: sound-speed corrected SBL fixes (not fused).",
            ),
            DeclareLaunchArgument(
                "start_ping_sonar",
                default_value="false",
                description=(
                    "Start the ping sonar (no longer used). Its UART (Ports.PING_SONAR_PORT) may be given to "
                    "the second GNSS receiver."
                ),
            ),
            DeclareLaunchArgument(
                "start_heading_check",
                default_value="true",
                description=(
                    "Start heading_check: heading in use vs RTK course on straight surface legs "
                    "(/heading_check/*, /calibration/heading_check)."
                ),
            ),
            DeclareLaunchArgument(
                "start_calibration_monitor",
                default_value="true",
                description=(
                    "Start calibration_monitor: stamped, latched records of the Xsens gyro-bias "
                    "estimation and of the topside unit heading (/calibration/*)."
                ),
            ),
            DeclareLaunchArgument(
                "dvl_respawn",
                default_value="true",
                description="Respawn DVL nodes if they exit/crash.",
            ),
            DeclareLaunchArgument(
                "keller_respawn",
                default_value="true",
                description="Respawn Keller pressure sensor nodes if they exit/crash.",
            ),
            DeclareLaunchArgument(
                "usb_cam_respawn",
                default_value="false",
                description="Respawn USB camera nodes if they exit/crash.",
            ),
            DeclareLaunchArgument(
                "uwgpsg2_respawn",
                default_value="true",
                description="Respawn UGPS G2 nodes if they exit/crash.",
            ),
            DeclareLaunchArgument(
                "ping_sonar_respawn",
                default_value="true",
                description="Respawn ping sonar node if it exits/crashes.",
            ),
            DeclareLaunchArgument(
                "jetson_temperature_respawn",
                default_value="true",
                description="Respawn Jetson temperature node if it exits/crashes.",
            ),
            DeclareLaunchArgument(
                "enable_water_sos",
                default_value="true",
                description=(
                    "Start water_sound_speed: one sound speed (typed or Keller temperature) for the DVL "
                    "(written to the driver) and the SBL correction."
                ),
            ),
            DeclareLaunchArgument(
                "water_sos_respawn",
                default_value="true",
                description="Respawn water speed-of-sound node if it exits/crashes.",
            ),
            DeclareLaunchArgument(
                "bms_respawn",
                default_value="true",
                description="Respawn BMS nodes if they exit/crash.",
            ),
            DeclareLaunchArgument(
                "respawn_delay",
                default_value="2.0",
                description="Seconds to wait before restarting a crashed process.",
            ),
            DeclareLaunchArgument(
                "use_ntrip",
                default_value=EnvironmentVariable("USE_NTRIP", default_value="true"),
                description="Enable NTRIP client inside GNSS bringup.",
            ),
            DeclareLaunchArgument(
                "ntrip_use_https",
                default_value=EnvironmentVariable(
                    "NTRIP_USE_HTTPS", default_value="false"
                ),
            ),
            DeclareLaunchArgument(
                "ntrip_host",
                default_value=EnvironmentVariable(
                    "NTRIP_HOST", default_value="www.swipos.ch"
                ),
            ),
            DeclareLaunchArgument(
                "ntrip_port",
                default_value=EnvironmentVariable("NTRIP_PORT", default_value="2101"),
            ),
            DeclareLaunchArgument(
                "ntrip_mountpoint",
                default_value=EnvironmentVariable(
                    "NTRIP_MOUNTPOINT", default_value="MSM_GISGEO_LV95LHN95"
                ),
            ),
            DeclareLaunchArgument(
                "ntrip_version",
                default_value=EnvironmentVariable(
                    "NTRIP_VERSION", default_value="Ntrip/1.0"
                ),
            ),
            DeclareLaunchArgument(
                "ntrip_username",
                default_value=EnvironmentVariable("NTRIP_USERNAME", default_value=""),
            ),
            DeclareLaunchArgument(
                "ntrip_password",
                default_value=EnvironmentVariable("NTRIP_PASSWORD", default_value=""),
            ),
            OpaqueFunction(function=check_serial_ports),
            gnss_launch,
            ultrasonic_launch,
            # temperature_launch,
            xsens_launch,
            imu_yaw_correction_node,
            dual_gnss_heading_node,
            calibration_monitor_node,
            heading_check_node,
            dvl_launch,
            # keller_launch,  # disabled for now: the BMS uses the Keller RS485 adapter (/dev/keller)
            usb_cam_launch,
            uwgpsg2_launch,
            water_sos_launch,
            sbl_corrected_fix_node,
            ping_sonar_node,
            jetson_temperature_node,
            bms_launch,
        ]
    )
