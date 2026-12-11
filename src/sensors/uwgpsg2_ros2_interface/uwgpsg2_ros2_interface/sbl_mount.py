#!/usr/bin/env python3
"""SBL locator mount: static TF base_link -> sbl_link + latched /sbl/mount, switchable at runtime.

Replaces the fixed static_transform_publisher, so the remount (top -> underside) needs no restart:

    ros2 param set /sbl_mount mount bottom        (or the start-up panel, step 8 "Set SBL mount")

On every change it re-sends the static TF (listeners replace the old base_link -> sbl_link) and publishes
/sbl/mount (std_msgs/String JSON {"mount", "lever_arm_m"}, latched). sbl_corrected_fix and
sbl_position_filter follow /sbl/mount for their lever arm (incl. the locator depth). Positions:
sbl_mount_math.MOUNTS.
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from .sbl_mount_math import DEFAULT_MOUNT, lever_arm, mount_message


class SblMount(Node):
    def __init__(self):
        super().__init__("sbl_mount")
        self.declare_parameter("mount", DEFAULT_MOUNT)
        self.declare_parameter("parent_frame", "base_link")
        self.declare_parameter("child_frame", "sbl_link")
        self._tf = StaticTransformBroadcaster(self)
        self._pub = self.create_publisher(String, "/sbl/mount", QoSProfile(
            depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE))
        mount = str(self.get_parameter("mount").value)
        try:
            lever_arm(mount)
        except ValueError as exc:
            self.get_logger().error(f"{exc}; using '{DEFAULT_MOUNT}'")
            mount = DEFAULT_MOUNT
        self._apply(mount)
        self.add_on_set_parameters_callback(self._on_params)

    def _on_params(self, params):
        for p in params:
            if p.name == "mount":
                try:
                    lever_arm(str(p.value))
                except ValueError as exc:
                    return SetParametersResult(successful=False, reason=str(exc))
                self._apply(str(p.value))   # _apply takes the value, not the (not yet stored) param
        return SetParametersResult(successful=True)

    def _apply(self, mount):
        mount = mount.strip().lower()
        x, y, z = lever_arm(mount)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = str(self.get_parameter("parent_frame").value)
        t.child_frame_id = str(self.get_parameter("child_frame").value)
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.w = 1.0
        self._tf.sendTransform(t)
        self._pub.publish(String(data=mount_message(mount)))
        self.get_logger().info(f"SBL mount = {mount}: base_link -> sbl_link ({x:+.4f}, {y:+.5f}, {z:+.4f}) m")


def main(args=None):
    rclpy.init(args=args)
    node = SblMount()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
