"""
calibration_monitor — stamped, latched records of calibrations that otherwise leave no time in a bag.

Why: the heading start of the thesis particle filter needs, AFTER a recording, WHEN each heading-related
calibration happened and WITH WHAT VALUE, on the same clock as the sensor stamps (the Jetson clock).
Recording everything from power-on is not practical, so the last result is published latched
(TRANSIENT_LOCAL, depth 1): any bag started later receives it together with its time.

Records (custom_msgs/CalibrationEvent):

/calibration/xsens_gyro_bias  — Xsens gyro-bias estimation (no-rotation update / MGBE).
    Watches /gyro_bias_trigger (std_msgs/Empty, the on-demand trigger) and /status
    (xsens_mti_ros2_driver/XsStatusWord, no_rotation_update_status: 0 = not running / complete,
    3 = running, 2 = aborted, sticky). One record per FINISHED run:
      status ok        3 -> 0 (bias estimated)
      status aborted   3 -> 2 (rotation detected, bias NOT updated)
      status no_start  a trigger was seen but the status never went to 3 within no_start_timeout_s
      status aborted_before_monitor_start  first status seen was 2 (time unknown)
    window_start / window_end = when the status went to 3 / left 3 (node clock at receipt).
    detail: triggered_at_s (trigger receipt time, if a trigger preceded the run), duration_s, trigger
    ("topic" or "none seen": automatic run at driver start / periodic / before this node started).
    value = NaN (the driver does not output the estimated bias).

/calibration/sbl_topside_heading — the topside unit heading (config/generic static_orientation, deg CW
    from North), polled over HTTP every poll_period_s in a background thread:
      status observed  first value seen since this node started (when it was set is unknown)
      status changed   value changed between two polls (set outside the ROS tools, e.g. in the GUI);
                       it was written between window_start and window_end
      status written   value written by sbl_heading_calibration / sbl_heading_set: stamp = the time of
                       the write (their event on write_event_topic), window = the polls around it
    detail: gps / compass mode of the box (static_orientation is only used in static compass mode),
    previous value.

Parameters
----------
status_topic              /status
trigger_topic             /gyro_bias_trigger
gyro_bias_topic           /calibration/xsens_gyro_bias
no_start_timeout_s        5.0
enable_topside_poll       true
waterlinked_url           http://192.168.194.94
poll_period_s             2.0
http_timeout_s            1.0
heading_config_endpoint   /api/v1/config/generic
heading_config_key        static_orientation
topside_heading_topic     /calibration/sbl_topside_heading
write_event_topic         /calibration/sbl_topside_heading_write
"""
from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty

from ekf_localization_pkg.calibration_event import (
    CALIBRATION_EVENT_AVAILABLE,
    LATCHED_QOS,
    CalibrationEvent,
    create_calibration_publisher,
    make_calibration_event,
    time_to_s,
)

try:
    from xsens_mti_ros2_driver.msg import XsStatusWord
    _XSENS_AVAILABLE = True
except ImportError:
    XsStatusWord = None
    _XSENS_AVAILABLE = False

try:
    import requests
    _REQUESTS_AVAILABLE = True
except ImportError:
    requests = None
    _REQUESTS_AVAILABLE = False


_RUNNING = 3
_ABORTED = 2
_IDLE_OR_DONE = 0


def _norm180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class CalibrationMonitor(Node):

    def __init__(self) -> None:
        super().__init__("calibration_monitor")
        p = self.declare_parameter
        status_topic = str(p("status_topic", "/status").value)
        trigger_topic = str(p("trigger_topic", "/gyro_bias_trigger").value)
        gyro_topic = str(p("gyro_bias_topic", "/calibration/xsens_gyro_bias").value)
        self._no_start_timeout_s = float(p("no_start_timeout_s", 5.0).value)
        self._poll_enabled = bool(p("enable_topside_poll", True).value)
        self._url = str(p("waterlinked_url", "http://192.168.194.94").value).rstrip("/")
        self._poll_period_s = float(p("poll_period_s", 2.0).value)
        self._http_timeout_s = float(p("http_timeout_s", 1.0).value)
        self._endpoint = str(p("heading_config_endpoint", "/api/v1/config/generic").value)
        self._key = str(p("heading_config_key", "static_orientation").value)
        heading_topic = str(p("topside_heading_topic", "/calibration/sbl_topside_heading").value)
        write_topic = str(p("write_event_topic", "/calibration/sbl_topside_heading_write").value)

        self._gyro_pub = create_calibration_publisher(self, gyro_topic)
        self._heading_pub = create_calibration_publisher(self, heading_topic)

        # --- Xsens gyro-bias state ---
        self._prev_status: int | None = None
        self._run_start = None          # builtin Time when the status went to 3
        self._run_trigger = None        # builtin Time of the trigger that started this run (or None)
        self._last_trigger = None       # builtin Time of the latest trigger not yet matched to a run
        if _XSENS_AVAILABLE:
            self.create_subscription(XsStatusWord, status_topic, self._on_status, 50)
        else:
            self.get_logger().warn(
                "xsens_mti_ros2_driver messages not available — gyro-bias record disabled."
            )
        self.create_subscription(Empty, trigger_topic, self._on_trigger, 10)

        # --- topside heading state ---
        self._lock = threading.Lock()
        self._poll_result = None        # (time builtin, value, gps, compass) from the poll thread
        self._last_heading: float | None = None
        self._last_seen = None          # builtin Time of the last poll that saw _last_heading
        self._last_heading_status = ""
        self._last_heading_stamp = None
        self._last_heading_window = (None, None)
        self._last_heading_detail: dict = {}
        self._write_events: list = []   # recent CalibrationEvent from the ROS heading tools
        self._http_warned = False
        if self._poll_enabled and _REQUESTS_AVAILABLE and CALIBRATION_EVENT_AVAILABLE:
            self.create_subscription(CalibrationEvent, write_topic, self._on_write_event, LATCHED_QOS)
            self._stop = threading.Event()
            self._thread = threading.Thread(target=self._poll_loop, daemon=True)
            self._thread.start()
        elif self._poll_enabled:
            self.get_logger().warn("requests / custom_msgs missing — topside heading record disabled.")

        self.create_timer(0.5, self._on_timer)
        self.get_logger().info(
            f"calibration_monitor: gyro bias -> {gyro_topic} (from {status_topic} + {trigger_topic}); "
            f"topside heading -> {heading_topic} "
            f"({'polling ' + self._url + self._endpoint if self._poll_enabled else 'disabled'})"
        )

    # ------------------------------------------------------------------ Xsens gyro bias

    def _now(self):
        return self.get_clock().now().to_msg()

    def _on_trigger(self, _msg: Empty) -> None:
        self._last_trigger = self._now()
        self.get_logger().info("gyro-bias trigger seen — waiting for the no-rotation update to start")

    def _on_status(self, msg) -> None:
        s = int(msg.no_rotation_update_status)
        now = self._now()
        prev = self._prev_status
        self._prev_status = s
        if prev is None:
            if s == _RUNNING:
                self._start_run(now, note="running when this node started")
            elif s == _ABORTED:
                self._publish_gyro("aborted_before_monitor_start", None, None, {
                    "note": "status 2 (sticky) at node start: the last no-rotation update was aborted; "
                            "its time is unknown",
                })
            return
        if prev != _RUNNING and s == _RUNNING:
            self._start_run(now)
        elif prev == _RUNNING and s != _RUNNING:
            status = "ok" if s == _IDLE_OR_DONE else ("aborted" if s == _ABORTED else f"ended_{s}")
            detail = {"duration_s": round(time_to_s(now) - time_to_s(self._run_start), 2)}
            if self._run_trigger is not None:
                detail["trigger"] = "topic"
                detail["triggered_at_s"] = round(time_to_s(self._run_trigger), 3)
            else:
                detail["trigger"] = "none seen (automatic / periodic / before this node started)"
            self._publish_gyro(status, self._run_start, now, detail)
            self._run_start = None
            self._run_trigger = None

    def _start_run(self, now, note: str | None = None) -> None:
        self._run_start = now
        self._run_trigger = None
        if self._last_trigger is not None and (
            time_to_s(now) - time_to_s(self._last_trigger) <= self._no_start_timeout_s
        ):
            self._run_trigger = self._last_trigger
        self._last_trigger = None
        self.get_logger().info(
            "gyro-bias estimation running" + (f" ({note})" if note else "")
            + " — keep the vehicle completely still"
        )

    def _publish_gyro(self, status: str, start, end, detail: dict) -> None:
        # Separate call sites: rclpy forbids one call site with different severities.
        if status == "ok":
            self.get_logger().info(f"gyro-bias estimation: {status} {detail}")
        else:
            self.get_logger().warn(f"gyro-bias estimation: {status} {detail}")
        if self._gyro_pub is None:
            return
        self._gyro_pub.publish(make_calibration_event(
            self._now(), "xsens_gyro_bias", status,
            window_start=start, window_end=end, detail=detail,
        ))

    # ------------------------------------------------------------------ topside heading

    def _poll_loop(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            try:
                r = requests.get(self._url + self._endpoint, timeout=self._http_timeout_s)
                if r.status_code == 200:
                    cfg = r.json()
                    if isinstance(cfg, dict) and self._key in cfg:
                        with self._lock:
                            self._poll_result = (self._now(), float(cfg[self._key]),
                                                 cfg.get("gps"), cfg.get("compass"))
                        self._http_warned = False
            except Exception as exc:  # box not connected is the normal case on land
                if not self._http_warned:
                    self.get_logger().info(f"topside unit not reachable ({type(exc).__name__}); "
                                           "will keep polling quietly")
                    self._http_warned = True
            self._stop.wait(self._poll_period_s)

    def _on_write_event(self, msg) -> None:
        self._write_events = [e for e in self._write_events
                              if time_to_s(msg.header.stamp) - time_to_s(e.header.stamp) < 600.0]
        self._write_events.append(msg)
        # Write seen after the poll already reported the change as "changed": upgrade it.
        if (self._last_heading is not None and self._last_heading_status == "changed"
                and abs(_norm180(msg.value - self._last_heading)) <= 0.5):
            detail = {k: v for k, v in self._last_heading_detail.items() if k != "note"}
            self._publish_heading("written", self._last_heading, msg.header.stamp,
                                   self._last_heading_window[0], self._last_heading_window[1],
                                   dict(detail, source=self._source_of(msg)))

    @staticmethod
    def _source_of(msg) -> str:
        return msg.header.frame_id or "ros tool"

    def _matching_write(self, value: float, t_from: float, t_to: float):
        for e in reversed(self._write_events):
            ts = time_to_s(e.header.stamp)
            if abs(_norm180(e.value - value)) <= 0.5 and t_from - 1.0 <= ts <= t_to + 1.0:
                return e
        return None

    def _publish_heading(self, status, value, stamp, start, end, detail) -> None:
        self._last_heading_status = status
        self._last_heading_stamp = stamp
        self._last_heading_window = (start, end)
        self._last_heading_detail = {k: v for k, v in detail.items() if k != "source"}
        self.get_logger().info(f"topside heading {status}: {value:.2f} deg {detail}")
        if self._heading_pub is None:
            return
        self._heading_pub.publish(make_calibration_event(
            stamp, "sbl_topside_heading", status, value=value, unit="deg",
            window_start=start, window_end=end, detail=detail,
        ))

    def _on_timer(self) -> None:
        # Trigger without a run.
        if self._last_trigger is not None and self._run_start is None:
            if time_to_s(self._now()) - time_to_s(self._last_trigger) > self._no_start_timeout_s:
                self._publish_gyro("no_start", self._last_trigger, None, {
                    "triggered_at_s": round(time_to_s(self._last_trigger), 3),
                    "note": "trigger seen but no_rotation_update_status never went to 3 "
                            "(MGBE disabled in the driver? driver not running?)",
                })
                self._last_trigger = None

        with self._lock:
            res, self._poll_result = self._poll_result, None
        if res is None:
            return
        t, value, gps, compass = res
        mode = {"gps": gps, "compass": compass}
        if self._last_heading is None:
            w = self._matching_write(value, time_to_s(t) - 600.0, time_to_s(t))
            if w is not None:
                self._publish_heading("written", value, w.header.stamp, None, t,
                                      dict(mode, source=self._source_of(w)))
            else:
                self._publish_heading("observed", value, t, None, t, dict(
                    mode, note="first value seen since this node started; when it was set is unknown"))
        elif abs(_norm180(value - self._last_heading)) > 0.05:
            detail = dict(mode, previous_deg=round(self._last_heading, 3))
            w = self._matching_write(value, time_to_s(self._last_seen), time_to_s(t))
            if w is not None:
                self._publish_heading("written", value, w.header.stamp, self._last_seen, t,
                                      dict(detail, source=self._source_of(w)))
            else:
                self._publish_heading("changed", value, t, self._last_seen, t, dict(
                    detail, note="changed outside the ROS tools (e.g. GUI); written between "
                                 "window_start and window_end"))
        self._last_heading = value
        self._last_seen = t

    def destroy_node(self):
        if hasattr(self, "_stop"):
            self._stop.set()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CalibrationMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C / SIGINT from the launch
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
