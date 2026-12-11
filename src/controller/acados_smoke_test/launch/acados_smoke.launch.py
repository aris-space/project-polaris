"""acados runtime check, alone or next to the full vehicle stack.

  ros2 launch acados_smoke_test acados_smoke.launch.py                     # acados node only
  ros2 launch acados_smoke_test acados_smoke.launch.py with_system:=true   # + config_pkg start_system
  ros2 launch acados_smoke_test acados_smoke.launch.py exit_after_s:=60.0  # stop after 60 s, exit 1 on failures

with_system:=true is for the vehicle (Jetson): start_system starts the hardware drivers. Any
start_system argument can be passed on as well (e.g. mpc:=false). Watch the whole launch output
for "process has died" from *any* node, not only acados_smoke_node: a dependency conflict from
the acados install (e.g. numpy 2) shows up as other nodes crashing at import.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument("with_system", default_value="false",
                              description="Also launch config_pkg start_system.launch.py"),
        DeclareLaunchArgument("codegen_dir", default_value="/ros2_ws/acados_generated/acados_smoke_test",
                              description="Writable directory for the generated solver code"),
        DeclareLaunchArgument("rate_hz", default_value="10.0"),
        DeclareLaunchArgument("nlp_solver_type", default_value="SQP", description="SQP or SQP_RTI"),
        DeclareLaunchArgument("exit_after_s", default_value="0.0", description="0 = run until stopped"),
    ]

    smoke_node = Node(
        package="acados_smoke_test",
        executable="acados_smoke_node",
        name="acados_smoke_node",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "codegen_dir": LaunchConfiguration("codegen_dir"),
            "rate_hz": ParameterValue(LaunchConfiguration("rate_hz"), value_type=float),
            "nlp_solver_type": LaunchConfiguration("nlp_solver_type"),
            "exit_after_s": ParameterValue(LaunchConfiguration("exit_after_s"), value_type=float),
        }],
    )

    system_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("config_pkg"), "launch", "start_system.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("with_system")),
    )

    return LaunchDescription(args + [smoke_node, system_launch])
