import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace
from launch_ros.descriptions import ComposableNode


def antenna_tf_node(name, antenna, respawn, respawn_delay):
    """static_transform_publisher base_link -> antenna['frame_id'] from one entry of gnss_antennas.yaml."""
    args = []
    for key in ("x", "y", "z", "roll", "pitch", "yaw"):
        args += [f"--{key}", str(float(antenna.get(key, 0.0)))]
    args += ["--frame-id", "base_link", "--child-frame-id", antenna["frame_id"]]
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=args,
        output="screen",
        respawn=respawn,
        respawn_delay=respawn_delay,
    )


def generate_launch_description():
    package_dir = get_package_share_directory("gnss_bringup_pkg")
    default_config = os.path.join(package_dir, "config", "ublox_x20p_rover.yaml")
    with open(os.path.join(package_dir, "config", "gnss_antennas.yaml"), encoding="utf-8") as fh:
        antennas = yaml.safe_load(fh)

    gnss_config = LaunchConfiguration("gnss_config")
    log_level = LaunchConfiguration("log_level")
    namespace = LaunchConfiguration("namespace")
    start_gnss2 = LaunchConfiguration("start_gnss2")
    start_selector = LaunchConfiguration("start_gnss_selector")

    use_ntrip = LaunchConfiguration("use_ntrip")
    ntrip_use_https = LaunchConfiguration("ntrip_use_https")
    ntrip_host = LaunchConfiguration("ntrip_host")
    ntrip_port = LaunchConfiguration("ntrip_port")
    ntrip_mountpoint = LaunchConfiguration("ntrip_mountpoint")
    ntrip_username = LaunchConfiguration("ntrip_username")
    ntrip_password = LaunchConfiguration("ntrip_password")
    ntrip_version = LaunchConfiguration("ntrip_version")
    respawn = True
    respawn_delay = 2.0

    gnss_container = ComposableNodeContainer(
        name="ublox_dgnss_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        respawn=respawn,
        respawn_delay=respawn_delay,
        arguments=["--ros-args", "--log-level", log_level],
        composable_node_descriptions=[
            ComposableNode(
                package="ublox_dgnss_node",
                plugin="ublox_dgnss::UbloxDGNSSNode",
                name="ublox_dgnss",
                namespace=namespace,
                parameters=[gnss_config],
                remappings=[
                    # Keep only required UBX topics visible; move others to hidden topics.
                    ("ubx_nav_clock", "/_ublox_hidden/ubx_nav_clock"),
                    ("ubx_nav_dop", "/_ublox_hidden/ubx_nav_dop"),
                    ("ubx_nav_eoe", "/_ublox_hidden/ubx_nav_eoe"),
                    ("ubx_nav_hp_pos_ecef", "/_ublox_hidden/ubx_nav_hp_pos_ecef"),
                    ("ubx_nav_odo", "/_ublox_hidden/ubx_nav_odo"),
                    ("ubx_nav_orb", "/_ublox_hidden/ubx_nav_orb"),
                    ("ubx_nav_sig", "/_ublox_hidden/ubx_nav_sig"),
                    ("ubx_nav_pos_ecef", "/_ublox_hidden/ubx_nav_pos_ecef"),
                    ("ubx_nav_pos_llh", "/_ublox_hidden/ubx_nav_pos_llh"),
                    ("ubx_nav_rel_pos_ned", "/_ublox_hidden/ubx_nav_rel_pos_ned"),
                    ("ubx_nav_svin", "/_ublox_hidden/ubx_nav_svin"),
                    ("ubx_nav_time_utc", "/_ublox_hidden/ubx_nav_time_utc"),
                    ("ubx_nav_vel_ecef", "/_ublox_hidden/ubx_nav_vel_ecef"),
                    ("ubx_nav_vel_ned", "/_ublox_hidden/ubx_nav_vel_ned"),
                    ("ubx_rxm_cor", "/_ublox_hidden/ubx_rxm_cor"),
                    ("ubx_rxm_measx", "/_ublox_hidden/ubx_rxm_measx"),
                    ("ubx_rxm_rawx", "/_ublox_hidden/ubx_rxm_rawx"),
                    ("ubx_rxm_spartn", "/_ublox_hidden/ubx_rxm_spartn"),
                    ("ubx_rxm_spartnkey", "/_ublox_hidden/ubx_rxm_spartnkey"),
                    ("ubx_esf_status", "/_ublox_hidden/ubx_esf_status"),
                    ("ubx_esf_meas", "/_ublox_hidden/ubx_esf_meas"),
                    ("ubx_esf_meas_to_device", "/_ublox_hidden/ubx_esf_meas_to_device"),
                    ("ubx_mon_comms", "/_ublox_hidden/ubx_mon_comms"),
                    ("ubx_sec_sig", "/_ublox_hidden/ubx_sec_sig"),
                    ("ubx_sec_sig_log", "/_ublox_hidden/ubx_sec_sig_log"),
                ],
            ),
            ComposableNode(
                package="ublox_nav_sat_fix_hp_node",
                plugin="ublox_nav_sat_fix_hp::UbloxNavSatHpFixNode",
                name="ublox_nav_sat_fix_hp",
                namespace=namespace,
            ),
        ],
    )

    # Two GNSS antennas (towers): base_link -> gnss_link (rear, receiver 1 on the M.2; must match FRAME_ID in
    # ublox_x20p_rover.yaml) and base_link -> gnss_link_2 (front, receiver 2 on the UART bridge). Values in
    # config/gnss_antennas.yaml (still blank = 0.0, to be filled in). The old single-antenna CAD value
    # (-0.0057, -0.00024, 0.174) belonged to the previous antenna position.
    static_tf_base_to_gnss = antenna_tf_node(
        "static_tf_base_to_gnss", antennas["rear"], respawn, respawn_delay
    )
    static_tf_base_to_gnss_2 = antenna_tf_node(
        "static_tf_base_to_gnss_2", antennas["front"], respawn, respawn_delay
    )

    # Receiver 2 (front antenna) on the UART-to-USB bridge. ublox_dgnss is USB-only (libusb, u-blox vendor ID)
    # and never opens a tty, so the two drivers cannot take each other's receiver. The port comes from
    # config_pkg.constants.Ports.GNSS2_PORT; sensors.launch.py checks it against the other serial sensors.
    # It gets the same RTCM corrections (/ntrip_client/rtcm) and publishes /gnss2/{ubx_nav_pvt,
    # ubx_nav_hp_pos_llh,fix}, the same set as receiver 1 under /gnss1 (redundancy, see gnss_selector).
    gnss2_node = Node(
        package="gnss_bringup_pkg",
        executable="ubx_serial_gnss",
        name="ubx_serial_gnss",
        namespace="gnss2",
        output="screen",
        respawn=respawn,
        respawn_delay=respawn_delay,
        parameters=[{"frame_id": antennas["front"]["frame_id"]}],
        arguments=["--ros-args", "--log-level", log_level],
        condition=IfCondition(start_gnss2),
    )

    # Redundancy: receiver 1 publishes under /gnss1 (namespace arg, default gnss1), receiver 2 under /gnss2. The
    # selector republishes the ACTIVE one (rear = primary, front = backup) on /fix, /ubx_nav_pvt and
    # /ubx_nav_hp_pos_llh, moved from the antenna to base_link (lever arm from the TFs above, rotated with the
    # corrected IMU orientation). Everything downstream (datum watchdog, EKF, NTRIP GGA, start-up panel, health
    # check) keeps reading those un-namespaced topics. Switch reason / state: /gnss/selector_status.
    gnss_selector_node = Node(
        package="gnss_bringup_pkg",
        executable="gnss_selector",
        name="gnss_selector",
        output="screen",
        respawn=respawn,
        respawn_delay=respawn_delay,
        arguments=["--ros-args", "--log-level", log_level],
        condition=IfCondition(start_selector),
    )

    # Use LORD ntrip_client here because it can consume /fix and generate/sent GGA
    # upstream to VRS casters such as SWIPOS.
    ntrip_node = GroupAction(
        condition=IfCondition(use_ntrip),
        actions=[
            Node(
                package="gnss_bringup_pkg",
                executable="fix_qos_bridge",
                name="fix_qos_bridge",
                output="screen",
                respawn=respawn,
                respawn_delay=respawn_delay,
            ),
            PushRosNamespace("ntrip_client"),
            Node(
                package="ntrip_client",
                executable="ntrip_ros.py",
                name="ntrip_client",
                output="screen",
                respawn=respawn,
                respawn_delay=respawn_delay,
                parameters=[
                    {
                        "host": ntrip_host,
                        "port": ntrip_port,
                        "mountpoint": ntrip_mountpoint,
                        "authenticate": True,
                        "username": ntrip_username,
                        "password": ntrip_password,
                        "ssl": ntrip_use_https,
                        "ntrip_version": ntrip_version,
                        "rtcm_message_package": "rtcm_msgs",
                    }
                ],
            ),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gnss_config", default_value=default_config),
            DeclareLaunchArgument("log_level", default_value="INFO"),
            DeclareLaunchArgument(
                "namespace",
                default_value="gnss1",
                description="Namespace of receiver 1 (rear, ublox_dgnss). The selector reads /gnss1/*.",
            ),
            DeclareLaunchArgument(
                "start_gnss_selector",
                default_value="true",
                description=(
                    "Start gnss_selector (publishes /fix, /ubx_nav_pvt, /ubx_nav_hp_pos_llh). Without it "
                    "nothing publishes those topics."
                ),
            ),
            DeclareLaunchArgument(
                "start_gnss2",
                default_value="true",
                description="Start the serial driver of the second receiver (front antenna) -> /gnss2/*.",
            ),
            DeclareLaunchArgument("use_ntrip", default_value="false"),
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
            DeclareLaunchArgument("ntrip_version", default_value="Ntrip/1.0"),
            DeclareLaunchArgument(
                "respawn",
                default_value="true",
                description="Automatically relaunch node if it exits/crashes.",
            ),
            DeclareLaunchArgument(
                "respawn_delay",
                default_value="2.0",
                description="Seconds to wait before restarting a crashed node.",
            ),
            DeclareLaunchArgument(
                "ntrip_username",
                default_value=EnvironmentVariable("NTRIP_USERNAME", default_value=""),
            ),
            DeclareLaunchArgument(
                "ntrip_password",
                default_value=EnvironmentVariable("NTRIP_PASSWORD", default_value=""),
            ),
            gnss_container,
            static_tf_base_to_gnss,
            static_tf_base_to_gnss_2,
            gnss2_node,
            gnss_selector_node,
            ntrip_node,
        ]
    )
