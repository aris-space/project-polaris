"""Actuation node alone: mpc/planar/wrench (FLU) -> /pixhawk/manual_control. See actuation_node.py.

  ros2 launch mpc_controller actuation.launch.py                              # vehicle thruster tables
  ros2 launch mpc_controller actuation.launch.py thrusters:=thrusters_sim.yaml   # Gazebo sim
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("thrusters", default_value="thrusters.yaml",
                              description="Thruster config in mpc_controller/config (thrusters_sim.yaml in Gazebo)"),
        Node(
            package="mpc_controller",
            executable="actuation_node",
            name="actuation_node",
            output="screen",
            parameters=[{"thrusters_config": PathJoinSubstitution(
                [FindPackageShare("mpc_controller"), "config", LaunchConfiguration("thrusters")])}],
        ),
    ])
