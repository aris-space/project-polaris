"""Helpers for stamped, latched calibration records (custom_msgs/CalibrationEvent).

A calibration record says WHAT was calibrated, WHEN (header.stamp on the node clock = Jetson clock, the
same clock as the sensor stamps) and WITH WHAT VALUE. The publisher is latched (TRANSIENT_LOCAL, depth 1),
so a bag that is started later still receives the last record together with its time.

custom_msgs is imported lazily: if it is not built, the record is simply not published and the calling
node keeps working (the heading correction must never fail because of this bookkeeping).
"""
from __future__ import annotations

import json
import math

from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

try:
    from custom_msgs.msg import CalibrationEvent
    CALIBRATION_EVENT_AVAILABLE = True
except ImportError:  # custom_msgs not built / not sourced
    CalibrationEvent = None
    CALIBRATION_EVENT_AVAILABLE = False


LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


def create_calibration_publisher(node, topic: str):
    """Latched CalibrationEvent publisher, or None (with one warning) if custom_msgs is missing."""
    if not CALIBRATION_EVENT_AVAILABLE:
        node.get_logger().warn(
            f"custom_msgs/CalibrationEvent not available — calibration record '{topic}' is NOT "
            "published (build custom_msgs and source the workspace)."
        )
        return None
    return node.create_publisher(CalibrationEvent, topic, LATCHED_QOS)


def make_calibration_event(
    stamp,
    name: str,
    status: str,
    value: float = math.nan,
    unit: str = "",
    window_start=None,
    window_end=None,
    detail: dict | None = None,
    frame_id: str = "",
):
    """Build a CalibrationEvent. stamp / window_* are builtin_interfaces/Time (e.g. clock.now().to_msg()
    or a sensor header stamp); None leaves the window at zero."""
    msg = CalibrationEvent()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.name = name
    msg.status = status
    msg.value = float(value)
    msg.unit = unit if not math.isnan(float(value)) else ""
    if window_start is not None:
        msg.window_start = window_start
    if window_end is not None:
        msg.window_end = window_end
    msg.detail = json.dumps(detail, separators=(",", ":")) if detail else ""
    return msg


def time_to_s(t) -> float:
    """builtin_interfaces/Time -> float seconds (for JSON fields / logs)."""
    return float(t.sec) + float(t.nanosec) * 1e-9
