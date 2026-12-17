"""Base of the system, started automatically by the container (docker-compose.yaml command):

  foxglove_bridge   so Foxglove can connect
  startup_manager   runs the start-up checklist of the Foxglove "Start-up (POLARIS)" panel
                    (Start system, EKF, calibrations, bag, mission ...)

Everything else is started from the panel. By hand:
  ros2 launch config_pkg base.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_pkg_dir = get_package_share_directory("config_pkg")
    return LaunchDescription([
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            parameters=[os.path.join(config_pkg_dir, "config", "foxglove.yaml")],
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package="config_pkg",
            executable="startup_manager",
            name="startup_manager",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
