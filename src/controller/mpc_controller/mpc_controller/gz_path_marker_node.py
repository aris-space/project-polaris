#!/usr/bin/env python3
"""
mpc/path (nav_msgs/Path) -> Gazebo's native marker system, so the planned path is visible
directly in the Gazebo GUI, not just RViz.

RViz markers never reach Gazebo: ros_gz_bridge has no mapping for visualization_msgs/Marker,
only the message types listed in its own factories. Gazebo has its own marker system instead
(gz-sim's "MarkerManager" GUI plugin), reached directly over gz-transport with
gz.transport13 / gz.msgs10, independent of ROS and of ros_gz_bridge.

Three gz quirks this node works around, all found the hard way (see docs/gz-markers notes):

1. Markers go in over a gz-transport SERVICE, NOT a topic -- they show up under `gz service -l`,
   not `gz topic -l`. A topic advertise()/publish() on "/marker" "succeeds" at the transport
   layer but MarkerManager never sees it, so nothing renders. Use Node.request().

2. The single-marker service "/marker" (request gz.msgs.Marker, response gz.msgs.Empty) is a
   trap: gz.transport13's request() always returns ok=False and blocks for the FULL timeout on
   it, because the Empty (zero-byte) response confuses the binding. Drawing a path one sphere at
   a time would therefore take max_spheres * timeout seconds (minutes). Instead use the batch
   service "/marker_array" (request gz.msgs.Marker_V, response gz.msgs.Boolean): the whole path
   goes in ONE call that returns a real, trustworthy Boolean in ~100 ms.

3. MarkerManager renders LINE_STRIP/LINE_LIST as 1-pixel GL lines and ignores `scale` for line
   width, so a path line is invisible except right against the camera. SPHERE markers render as
   real solid geometry at any distance. So the path is drawn as a string of small spheres -- one
   marker per sampled point, each with its own id under the "mpc" namespace. The array is sent
   with a leading DELETE_ALL marker so each update fully replaces the previous drawing and stale
   spheres never accumulate.

Points are used as-is, in mpc/path's frame (map). In the ground-truth sim, map->odom is a
static identity transform and Gazebo's own odometry is already in the world frame
(sim_launch.py), so "map" coordinates equal Gazebo world coordinates with no extra transform.

Requires the gz-transport/gz-msgs Python bindings for the workspace's Gazebo version
(python3-gz-transport13, python3-gz-msgs10 on Harmonic) -- already present in the sim image,
not a ROS package.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import Path

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.marker_pb2 import Marker
from gz.msgs10.marker_v_pb2 import Marker_V
from gz.transport13 import Node as GzNode


class GzPathMarkerNode(Node):
    def __init__(self):
        super().__init__("gz_path_marker_node")
        self.declare_parameter("gz_service", "/marker_array")
        self.declare_parameter("namespace", "mpc")
        self.declare_parameter("sphere_diameter", 0.15)
        self.declare_parameter("max_spheres", 80)   # subsample the path to at most this many spheres
        self.declare_parameter("z_offset", 0.1)      # lift above the path so it isn't buried in terrain
        self.declare_parameter("color", [1.0, 1.0, 0.0])  # yellow
        self.declare_parameter("request_timeout_ms", 2000)

        self._gz_service = self._param("gz_service")
        self._ns = self._param("namespace")
        self._gz_node = GzNode()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, "mpc/path", self._path_cb, latched)
        self.get_logger().info(f"Bridging mpc/path to Gazebo markers via {self._gz_service}")

    def _param(self, name):
        return self.get_parameter(name).value

    def _send(self, markers: Marker_V) -> bool:
        ok, resp = self._gz_node.request(
            self._gz_service, markers, Marker_V, Boolean, self._param("request_timeout_ms"))
        return bool(ok and getattr(resp, "data", False))

    def _path_cb(self, msg: Path):
        d = self._param("sphere_diameter")
        z = self._param("z_offset")
        r, g, b = self._param("color")
        max_spheres = self._param("max_spheres")

        mv = Marker_V()
        # Leading DELETE_ALL: wipe the previous drawing so a shorter path can't leave old
        # spheres behind. MarkerManager applies the markers in order, so this clears first.
        clear = mv.marker.add()
        clear.ns = self._ns
        clear.action = Marker.DELETE_ALL

        poses = msg.poses
        if not poses:
            if self._send(mv):
                self.get_logger().info("Empty path -- cleared Gazebo markers")
            else:
                self._warn_unreachable()
            return

        step = max(1, (len(poses) + max_spheres - 1) // max_spheres)
        sampled = list(range(0, len(poses), step))
        if sampled[-1] != len(poses) - 1:
            sampled.append(len(poses) - 1)  # always include the final point

        for marker_id, i in enumerate(sampled, start=1):
            pos = poses[i].pose.position
            m = mv.marker.add()
            m.ns = self._ns
            m.id = marker_id
            m.action = Marker.ADD_MODIFY
            m.type = Marker.SPHERE
            m.visibility = Marker.ALL
            m.material.lighting = False
            m.material.diffuse.r, m.material.diffuse.g, m.material.diffuse.b, m.material.diffuse.a = r, g, b, 1.0
            m.material.ambient.r, m.material.ambient.g, m.material.ambient.b, m.material.ambient.a = r, g, b, 1.0
            m.scale.x = m.scale.y = m.scale.z = d
            m.pose.position.x = pos.x
            m.pose.position.y = pos.y
            m.pose.position.z = pos.z + z

        if self._send(mv):
            self.get_logger().info(
                f"Drew {len(sampled)} path spheres in Gazebo (sampled from {len(poses)} points)")
        else:
            self._warn_unreachable()

    def _warn_unreachable(self):
        self.get_logger().warn(
            f"Gazebo marker request to {self._gz_service} failed -- is gz sim running with the "
            "MarkerManager GUI plugin? (`gz service -i -s /marker_array` should show a provider)")


def main():
    rclpy.init()
    node = GzPathMarkerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
