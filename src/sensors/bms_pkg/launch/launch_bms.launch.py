from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "respawn",
                default_value="true",
                description="Automatically relaunch the BMS node if it exits.",
            ),
            DeclareLaunchArgument(
                "respawn_delay",
                default_value="2.0",
                description="Seconds to wait before restarting the BMS node.",
            ),
            DeclareLaunchArgument(
                "bms_port",
                default_value="/dev/uart_port_4",
                description="Serial port of the BMS.",
            ),
            DeclareLaunchArgument(
                "bms_protocol",
                default_value="auto",
                description="Daly protocol: auto, a5_rs485, a5_uart or d2.",
            ),
            Node(
                package="bms_pkg",
                executable="bms_node",
                name="bms_node",
                output="screen",
                parameters=[
                    {
                        "port": LaunchConfiguration("bms_port"),
                        "protocol": LaunchConfiguration("bms_protocol"),
                    }
                ],
                respawn=LaunchConfiguration("respawn"),
                respawn_delay=LaunchConfiguration("respawn_delay"),
            ),
        ]
    )
