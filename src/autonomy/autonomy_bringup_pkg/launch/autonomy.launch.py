#!/usr/bin/env python3
"""
Nav2 autonomy stack: planner, controller, behaviors, BT navigator,
waypoint follower and lifecycle manager for 3D AUV mission execution.

Nodes start unconfigured (autostart=False). Activate on demand via:
  ros2 service call /lifecycle_manager_navigation/manage_nodes \
      nav2_msgs/srv/ManageLifecycleNodes "{command: 0}"

Usage (via start_system):
  ros2 launch config_pkg start_system.launch.py autonomy:=true

Usage (standalone):
  ros2 launch autonomy_bringup_pkg autonomy.launch.py
  ros2 launch autonomy_bringup_pkg autonomy.launch.py bag:=True
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


# DONE: Delete this rosbag things or at least comment them out.

def generate_launch_description():
    orca_bringup_dir = get_package_share_directory('autonomy_bringup_pkg')
    ekf_localization_pkg_dir = get_package_share_directory("ekf_localization_pkg")

    # use_sim_time is ALWAYS False for hardware - not exposed as an arg
    # so it can never be accidentally set to True on the real vehicle.
    # It defaults to False and can only be True inside the simulation
    # image, which is the only place POLARIS_SIM=1 is ever set. A hardware
    # launch that somehow requests True fails loudly instead of freezing every
    # node on a /clock that will never publish. sim_launch.py sets
    # POLARIS_USE_SIM_TIME=1; see docs/SIM_MERGE_PLAN.md T2.4.
    _requested_sim_time = os.getenv('POLARIS_USE_SIM_TIME', '0') == '1'
    if _requested_sim_time and os.getenv('POLARIS_SIM') != '1':
        raise RuntimeError(
            'POLARIS_USE_SIM_TIME=1 outside the simulation image. Refusing to '
            'start: use_sim_time=True on hardware freezes every node.'
        )
    use_sim_time = 'True' if _requested_sim_time else 'False'

    nav2_bt_file = os.path.join(orca_bringup_dir, 'behavior_trees', 'orca4_bt.xml')
    nav2_params_file = os.path.join(orca_bringup_dir, 'params', 'nav2_params.yaml')

    configured_nav2_params = RewrittenYaml(
        source_file=nav2_params_file,
        param_rewrites={
            'use_sim_time': use_sim_time,
            'default_nav_to_pose_bt_xml': nav2_bt_file,
        },
        convert_types=True,
    )

    respawn = LaunchConfiguration('respawn')
    respawn_delay = LaunchConfiguration('respawn_delay')

    # DONE: Change odom_topic in nav2_params.yaml to /odometry/filtered/local
    # DONE: Is this tf_rempapping necessary? where is it used? NOT NECESSARY
    # tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    cont_remappings = [('/cmd_vel', '/pixhawk/cmd_vel')]

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
        parameters=[configured_nav2_params],
        remappings=cont_remappings,
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
        parameters=[configured_nav2_params],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
        parameters=[configured_nav2_params],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
        parameters=[configured_nav2_params],
    )

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
        parameters=[configured_nav2_params],
    )

    # The single owner of the active mission (autonomy_bringup_pkg/mission_manager.py): reads the
    # mission file, transforms it at the GNSS datum, publishes /mission/active (+ the map GeoJSON and
    # the legacy /mission_waypoints_enu / _meta). The start-up mission is the launch argument
    # mission_file (a file name in missions/, or a path). Switch LIVE without restarting anything:
    #   ros2 param set /mission_manager mission_file sbl_line_goldbach_short.csv
    #   ros2 service call /mission_manager/load custom_msgs/srv/LoadMission "{path: pool_mission.csv}"
    # or upload from the Foxglove Mission Planner (/mission_manager/upload).
    mission_manager = Node(
        package='autonomy_bringup_pkg',
        executable='mission_manager',
        name='mission_manager',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
        parameters=[{'mission_file': LaunchConfiguration('mission_file')}],
    )

    # Starts / stops / reports mission runs for the Mission Manager panel and start-up step 12
    # (autonomy_bringup_pkg/mission_control.py): ~/activate_nav2, ~/run, ~/go_to, ~/stop_hold,
    # ~/abort; publishes /mission/progress.
    mission_control = Node(
        package='autonomy_bringup_pkg',
        executable='mission_control',
        name='mission_control',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
    )

    nav2_arm_watchdog = Node(
        package='autonomy_bringup_pkg',
        executable='nav2_arm_watchdog',
        name='nav2_arm_watchdog',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
    )

    nav2_lifecycle_diagnostics = Node(
        package='autonomy_bringup_pkg',
        executable='nav2_lifecycle_diagnostics',
        name='nav2_lifecycle_diagnostics',
        output='screen',
        respawn=respawn,
        respawn_delay=respawn_delay,
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time == 'True',
            'autostart': False,
            'node_names': [
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
                'waypoint_follower',
            ],
            'bond_timeout': 15.0,
        }],
    )

    # Local EKF (no navsat_transform) auto-starts whenever autonomy is requested,
    # since Nav2 needs odom -> base_link TF to activate.
    ekf_local_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ekf_localization_pkg_dir, "launch", "ekf_localization.launch.py")
        ),
        launch_arguments={
            "use_navsat_transform": "false",
            "use_sim_time": use_sim_time.lower(),
        }.items(),
        condition=IfCondition(LaunchConfiguration("odom_local_start")),
    )

    on_exit_shutdown = RegisterEventHandler(
        OnProcessExit(
            target_action=lifecycle_manager,
            on_exit=[
                LogInfo(msg='[FATAL] Lifecycle manager exited - shutting down autonomy stack.'),
                EmitEvent(event=Shutdown(reason='Lifecycle manager lost')),
            ],
        )
    )

    return LaunchDescription([
        # DeclareLaunchArgument(
        #     'bag',
        #     default_value='False',
        #     description='Record interesting topics to a rosbag?',
        # ),
        DeclareLaunchArgument(
            'mission_file',
            default_value='sbl_line_goldbach.csv',
            description='Start-up mission for mission_manager: a file name in missions/ (or a '
                        'path), e.g. sbl_line_goldbach.csv (10..50 m + off-axis 6, 7; default), '
                        'sbl_line_goldbach_short.csv (3..15 m, 20 m cable), '
                        'ice_measurement_goldbach_short.csv. Switch later without a restart: '
                        'ros2 param set /mission_manager mission_file <file>.',
        ),
        DeclareLaunchArgument(
            'respawn',
            default_value='true',
            description='Respawn Nav2 nodes on crash?',
        ),
        DeclareLaunchArgument(
            'respawn_delay',
            default_value='2.0',
            description='Seconds to wait before restarting a crashed node.',
        ),
        DeclareLaunchArgument(
            'odom_local_start',
            default_value='false',
            description='Start the local EKF (odom -> base_link TF) alongside Nav2.',
        ),

        # ExecuteProcess(
        #     cmd=[
        #         'ros2', 'bag', 'record',
        #         '/pure_pursuit_cross_track_xy',
        #         '/pure_pursuit_vertical_error',
        #         '/pure_pursuit_yaw_error',
        #         '/pure_pursuit_closest_point_map',
        #         '/pure_pursuit_robot_pose_map',
        #         '/pure_pursuit_robot_twist',
        #         '/odom',
        #         '/pixhawk/attitude',
        #         '/pixhawk/battery',
        #     ],
        #     output='screen',
        #     condition=IfCondition(LaunchConfiguration('bag')),
        # ),

        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        mission_manager,
        mission_control,
        nav2_arm_watchdog,
        nav2_lifecycle_diagnostics,
        lifecycle_manager,
        on_exit_shutdown,
        ekf_local_launch,
    ])
