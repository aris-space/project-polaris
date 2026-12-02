"""Stamped record of a topside heading write (custom_msgs/CalibrationEvent), shared by
sbl_heading_calibration and sbl_heading_set."""

# --- stamped write record (custom_msgs/CalibrationEvent) -------------------------------------------
# Published latched at the moment of a successful write, so calibration_monitor (ekf_localization_pkg)
# and any running bag get the exact write time; calibration_monitor keeps the record after this tool exits.
try:
    from custom_msgs.msg import CalibrationEvent as _CalibrationEvent
    from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    _WRITE_QOS = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE, history=QoSHistoryPolicy.KEEP_LAST,
                            depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
except ImportError:  # custom_msgs not built: the tool still works, only the record is missing
    _CalibrationEvent = None
    _WRITE_QOS = None

WRITE_EVENT_TOPIC = "/calibration/sbl_topside_heading_write"


def make_write_publisher(node):
    if _CalibrationEvent is None:
        print("  NOTE: custom_msgs/CalibrationEvent not available - the write is not recorded with its time.")
        return None
    return node.create_publisher(_CalibrationEvent, WRITE_EVENT_TOPIC, _WRITE_QOS)


def publish_write_event(node, pub, heading_deg, previous_deg, source):
    if pub is None:
        return
    import json
    msg = _CalibrationEvent()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = source  # which tool wrote it
    msg.name = "sbl_topside_heading"
    msg.status = "written"
    msg.value = float(heading_deg)
    msg.unit = "deg"
    msg.detail = json.dumps({"previous_deg": round(float(previous_deg), 3), "source": source})
    pub.publish(msg)
