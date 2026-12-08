"""Actuation node alone: mpc/planar/wrench (FLU) -> /pixhawk/manual_control. See actuation_node.py."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="mpc_controller",
            executable="actuation_node",
            name="actuation_node",
            output="screen",
        ),
    ])
