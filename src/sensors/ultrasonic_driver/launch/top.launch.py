"""Top ultrasonic (ice-touch detection reads /top/ultrasonic/distance).

The front ultrasonic was removed (Gleb 2026-12-02): its UART on the bridge (/dev/uart_port_2) now carries the
second GNSS receiver (config_pkg.constants.Ports.GNSS2_PORT). front.launch.py / front_and_top.launch.py are gone.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

from config_pkg.constants import Ports


def generate_launch_description():
    # Same as the old front_and_top.launch.py: respawn hard-coded (the args are declared for the include only).
    respawn = True
    respawn_delay = 2.0
    return LaunchDescription([
        DeclareLaunchArgument("respawn", default_value="true",
                              description="Automatically relaunch node if it exits/crashes."),
        DeclareLaunchArgument("respawn_delay", default_value="2.0",
                              description="Seconds to wait before restarting a crashed node."),
        Node(
            package="ultrasonic_driver",
            executable="ultrasonic_node",
            name="top_ultrasonic_sensor",
            namespace="top",
            output="screen",
            respawn=respawn,
            respawn_delay=respawn_delay,
            parameters=[
                {"serial_device": Ports.TOP_ULTRASONIC_PORT},
                {"publish_frequency_hz": 10.0},
            ],
        ),
    ])
