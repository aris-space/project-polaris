import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from config_pkg.constants import Comms, Logs


def generate_launch_description():
    config_pkg_dir = get_package_share_directory("config_pkg")
    ice_estimates_pkg_dir = get_package_share_directory("ice_estimates")

    use_navsat_transform_arg_value = LaunchConfiguration("use_navsat_transform")
    use_global_ekf_arg_value = LaunchConfiguration("use_global_ekf")
    gps_fix_topic_arg_value = LaunchConfiguration("gps_fix_topic")
    p_surface_pa_arg_value = LaunchConfiguration("p_surface_pa")
    start_ekf_arg_value = LaunchConfiguration("start_ekf")
    sbl_mode_arg_value = LaunchConfiguration("sbl_mode")

    manual_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(config_pkg_dir, "launch", "manual_control.launch.py")
        ),
        launch_arguments={
            "autonomy": LaunchConfiguration("autonomy"),
            "odom_local_start": LaunchConfiguration("odom_local_start")
        }.items(),
    )

    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(config_pkg_dir, "launch", "sensors.launch.py")
        )
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(config_pkg_dir, "launch", "navigation.launch.py")
        ),
        launch_arguments={
            "use_navsat_transform": use_navsat_transform_arg_value,
            "use_global_ekf": use_global_ekf_arg_value,
            "gps_fix_topic": gps_fix_topic_arg_value,
            "sbl_mode": sbl_mode_arg_value,
            "p_surface_pa": p_surface_pa_arg_value,
            "start_ekf": start_ekf_arg_value,
        }.items(),
    )

    archimedes_measurement_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ice_estimates_pkg_dir, "launch", "launch_archimedes_measurement.launch.py")
        )
    )

    health_check_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(config_pkg_dir, "launch", "launch_health_check.launch.py")
        )
    )

    # The bridge normally runs from base.launch.py (started by the container); the start-up panel
    # starts this file with start_foxglove:=false. Started by hand without the base: default true.
    foxglove_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        parameters=[
            os.path.join(config_pkg_dir, "config", "foxglove.yaml"),
        ],
        condition=IfCondition(LaunchConfiguration("start_foxglove")),
    )

    recorder_controller_node = Node(
        package="config_pkg",
        executable="recorder_controller",
        name="recorder_controller_node",
        parameters=[
            {"base_output_dir": Logs.ROSBAG_DIR},
            {"storage_id": "mcap"},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sbl_mount",
                default_value="top",
                description=(
                    "SBL locator mount: top | bottom. Passed down to the Waterlinked launch (sbl_mount node, "
                    "static TF base_link -> sbl_link); switchable later without a restart (panel step 8)."
                ),
            ),
            DeclareLaunchArgument(
                "start_foxglove",
                default_value="true",
                description=(
                    "Start the Foxglove bridge. false when the bridge already runs from base.launch.py "
                    "(the start-up panel passes false)."
                ),
            ),
            DeclareLaunchArgument(
                "autonomy",
                default_value="false",
                description="Launch the Nav2 autonomy stack iff true is passed.",
            ),
            DeclareLaunchArgument(
                "odom_local_start",
                default_value="false",
                description="Start the local odometry node.",
            ),
            DeclareLaunchArgument(
                "use_navsat_transform",
                default_value="true",
                description=(
                    "Launch navsat_transform_node. When true, publishes /odometry/gps for ekf_global."
                ),
            ),
            DeclareLaunchArgument(
                "use_global_ekf",
                default_value="true",
                description="Launch global map-frame EKF node.",
            ),
            DeclareLaunchArgument(
                "gps_fix_topic",
                default_value="/fix",
                description=(
                    "NavSatFix topic for the GNSS datum watchdog (raw receiver fixes). "
                    "The watchdog's accuracy gate needs the receiver's own messages of the "
                    "same epoch, so /gps/selected (selector: GNSS + SBL) is not the default."
                ),
            ),
            DeclareLaunchArgument(
                "p_surface_pa",
                default_value="101325.0",
                description=(
                    "Surface reference pressure (Pa) for depth from absolute pressure. "
                    "Override with the value read in BlueOS/QGC at the surface (1 hPa = 100 Pa)."
                ),
            ),
            DeclareLaunchArgument(
                "sbl_mode",
                default_value="off",
                description="SBL in the global EKF: 'off' (default; tests), 'shadow' (sbl_position_filter runs, not fused), 'fuse' (field missions). Needs the topside pose in sbl_position_filter.yaml.",
            ),
            DeclareLaunchArgument(
                "start_ekf",
                default_value="false",
                description=(
                    "Launch the localization EKF stack with the rest of the system. "
                    "Default false so the IMU (VRU mode) and pressure can settle on land with "
                    "the boat aligned to true East before the EKF starts in water. "
                    "Launch the EKF separately once in water with: "
                    "`ros2 launch ekf_localization_pkg ekf_localization.launch.py` "
                    "(its gps_fix_topic default is /fix as well)."
                ),
            ),
            manual_control_launch,
            sensors_launch,
            navigation_launch,
            archimedes_measurement_launch,
            health_check_launch,
            foxglove_node,
            recorder_controller_node,
        ]
    )
