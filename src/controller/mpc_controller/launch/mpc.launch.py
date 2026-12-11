"""
Planar MPC chain: dummy path -> mpc_node -> mpc/planar/wrench -> actuation_node -> /pixhawk/manual_control.

  ros2 launch mpc_controller mpc.launch.py                       # S-curve dummy path, v_ref 0.3 m/s
  ros2 launch mpc_controller mpc.launch.py path:=lawnmower v_ref:=0.4
  ros2 launch mpc_controller mpc.launch.py dummy_path:=false     # path from elsewhere on mpc/path
  ros2 launch mpc_controller mpc.launch.py actuation:=false      # MPC only (watch mpc/planar/*)
  ros2 launch mpc_controller mpc.launch.py thrusters:=thrusters_sim.yaml   # Gazebo sim: linear thrusters
  ros2 launch mpc_controller mpc.launch.py thrusters:=thrusters_sim.yaml rviz:=true   # + RViz (rviz/mpc.rviz)
  ros2 launch mpc_controller mpc.launch.py thrusters:=thrusters_sim.yaml use_sim_time:=true rviz:=true   # Gazebo sim
  ros2 launch mpc_controller mpc.launch.py thrusters:=thrusters_sim.yaml use_sim_time:=true gz_markers:=true  # + path in Gazebo

In the Gazebo sim use_sim_time:=true: every sim node stamps with Gazebo's clock, and the MPC compares
the odometry stamp with its own clock (odom_timeout). On wall time it would never solve.
The thruster config sets both the actuation node's force -> PWM tables and the MPC's
voltage-dependent per-thruster force limits.

gz_markers:=true mirrors mpc/path into Gazebo's own marker system (gz_path_marker_node), so the
plan is visible directly in the Gazebo GUI, not just RViz -- ros_gz_bridge has no mapping for
visualization_msgs/Marker. Sim-only: leave it false on the real vehicle.

The dummy path starts at (start_x, start_y, start_yaw) in map; put it where the vehicle is.

The MPC starts disengaged: no solving, one preview solve per path (plan in Foxglove/RViz, status on
/mpc/status). Engage and disengage with one service call each (Foxglove Service Call panel):
  ros2 service call /mode_control/mpc_start std_srvs/srv/Trigger   # checks, arms, ALT_HOLD, engages
  ros2 service call /mode_control/mpc_stop  std_srvs/srv/Trigger   # stays armed in ALT_HOLD
At the end of the path, on disarm, on a mode change or on stale odometry it disengages by itself.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument("dummy_path", default_value="true", description="Start the dummy path publisher"),
        DeclareLaunchArgument("path", default_value="scurve", description="line, scurve, lawnmower or csv"),
        DeclareLaunchArgument("csv_file", default_value="", description="x, y per line, for path:=csv"),
        DeclareLaunchArgument("start_x", default_value="0.0"),
        DeclareLaunchArgument("start_y", default_value="0.0"),
        DeclareLaunchArgument("start_yaw", default_value="0.0"),
        DeclareLaunchArgument("v_ref", default_value="0.3", description="Constant speed reference [m/s]"),
        DeclareLaunchArgument("actuation", default_value="true", description="Start the actuation node"),
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz with rviz/mpc.rviz"),
        DeclareLaunchArgument("thrusters", default_value="thrusters.yaml",
                              description="Thruster config in mpc_controller/config (thrusters_sim.yaml in Gazebo)"),
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="true in the Gazebo sim (clock from /clock)"),
        DeclareLaunchArgument("gz_markers", default_value="false",
                              description="Mirror mpc/path into Gazebo's marker system (sim only)"),
    ]
    num = lambda name: ParameterValue(arg(name), value_type=float)  # noqa: E731
    sim_time = {"use_sim_time": ParameterValue(arg("use_sim_time"), value_type=bool)}
    thrusters = PathJoinSubstitution([FindPackageShare("mpc_controller"), "config", arg("thrusters")])
    return LaunchDescription(args + [
        Node(
            package="mpc_controller", executable="dummy_path_node", name="dummy_path_node", output="screen",
            condition=IfCondition(arg("dummy_path")),
            parameters=[{"shape": arg("path"), "csv_file": arg("csv_file"),
                         "start_x": num("start_x"), "start_y": num("start_y"), "start_yaw": num("start_yaw")},
                        sim_time],
        ),
        Node(
            package="mpc_controller", executable="mpc_node", name="mpc_node", output="screen",
            parameters=[{"v_ref": num("v_ref"), "thrusters_config": thrusters}, sim_time],
            # OpenBLAS (used by CasADi's IPOPT) otherwise reserves a buffer per CPU thread:
            # ~1.9 GB in a 22-CPU container for a problem this small, and a slower first solve.
            additional_env={"OPENBLAS_NUM_THREADS": "1"},
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz2", output="log",
            arguments=["-d", PathJoinSubstitution([FindPackageShare("mpc_controller"), "rviz", "mpc.rviz"])],
            parameters=[sim_time],
            condition=IfCondition(arg("rviz")),
        ),
        Node(
            package="mpc_controller", executable="actuation_node", name="actuation_node", output="screen",
            condition=IfCondition(arg("actuation")),
            parameters=[{"thrusters_config": thrusters}, sim_time],
        ),
        Node(
            package="mpc_controller", executable="gz_path_marker_node", name="gz_path_marker_node", output="screen",
            condition=IfCondition(arg("gz_markers")),
            parameters=[sim_time],
        ),
    ])
