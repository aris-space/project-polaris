"""
Dummy path publisher: stands in for Noel's planner until its message is defined.

Publishes ONE nav_msgs/Path (points only, no speeds, no orientation) on mpc/path, latched
(TRANSIENT_LOCAL), so the MPC node gets it whenever it starts. Like a real plan it is sent once.

Parameters:
  shape:     "line", "scurve" or "lawnmower" (see demo_paths.py), or "csv" with csv_file
  csv_file:  x, y per line (header line and '#' comments allowed), used for shape "csv"
  frame_id:  frame of the points, default "map" (the planner's frame)
  start_x, start_y, start_yaw: where the demo path starts in that frame (e.g. the vehicle's start)

Republish with a different shape:  ros2 param set /dummy_path_node shape lawnmower
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from mpc_controller import demo_paths


def load_csv(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.split("#")[0].strip()
            if not line:
                continue
            try:
                rows.append([float(c) for c in line.replace(";", ",").split(",")[:2]])
            except ValueError:
                continue                                    # header line
    return np.array(rows)


class DummyPathNode(Node):
    def __init__(self):
        super().__init__("dummy_path_node")
        self.declare_parameter("shape", "scurve")
        self.declare_parameter("csv_file", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("start_x", 0.0)
        self.declare_parameter("start_y", 0.0)
        self.declare_parameter("start_yaw", 0.0)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, "mpc/path", latched)
        # Humble has no post-set callback: flag the change, a timer republishes once it is applied.
        self._changed = False
        self.add_on_set_parameters_callback(self._on_set)
        self.create_timer(0.5, self._republish_if_changed)
        self.publish()

    def _on_set(self, _params):
        self._changed = True
        return SetParametersResult(successful=True)

    def _republish_if_changed(self):
        if self._changed:
            self._changed = False
            self.publish()

    def _param(self, name):
        return self.get_parameter(name).value

    def publish(self):
        shape = self._param("shape")
        try:
            if shape == "csv":
                points = load_csv(self._param("csv_file"))
            else:
                points, _segments = demo_paths.make(shape)
                points = demo_paths.place(points, self._param("start_x"), self._param("start_y"),
                                          self._param("start_yaw"))
        except (OSError, ValueError) as e:
            self.get_logger().error(f"No path published: {e}")
            return

        msg = Path()
        msg.header.frame_id = self._param("frame_id")
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0                   # unused: the MPC takes the points only
            msg.poses.append(pose)
        self.pub.publish(msg)
        self.get_logger().info(f"Published path '{shape}': {len(points)} points in {msg.header.frame_id}")


def main(args=None):
    rclpy.init(args=args)
    node = DummyPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
