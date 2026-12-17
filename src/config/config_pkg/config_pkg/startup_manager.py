#!/usr/bin/env python3
"""startup_manager — runs the start-up checklist for the Foxglove "Start-up (POLARIS)" panel.

Started by base.launch.py together with the Foxglove bridge (automatically at container start), so
the whole start-up after that can be done from Foxglove.

  /startup/command  std_msgs/String JSON in, from the panel:
                    {"step": "<step id>", "action": "<action id>", "args": {...}, "force": false}
                    {"step": ..., "action": ..., "op": "stop"}   stops a running process action
  /startup/state    std_msgs/String JSON out (latched, 1 Hz + after every command):
                    {"time_s", "steps": [{id, label, hint, level, ready, requires, blocked_by,
                      checks: [{label, level, value}], actions: [{id, label, kind, args, confirm,
                      once_warning, enabled, visible, running, ran, last}], log: [...]}]}

Steps, buttons and their commands come from config/startup_steps.yaml. The readiness checks are the
functions in CHECKS below (levels: ok / warn / fail / idle = no data yet). A step is ready when all its
checks are ok. An action is enabled when all steps in `requires` are ready; the panel can still run
it with force=true after a confirmation.

Processes run in their own process group (stop = SIGINT, then SIGTERM, then SIGKILL, like
recorder_controller), with stdout/stderr to <recordings>/startup_logs/<date>/ and the last lines in the
state. Arguments are validated (type name / int / float / choice) and passed as argv entries, never
through a shell.
"""
from __future__ import annotations

import collections
import importlib
import json
import math
import os
import re
import signal
import subprocess
import threading
import time
from datetime import datetime

import yaml

import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters

from config_pkg.constants import Logs

# Optional message packages: without them the related check says "not available".
try:
    from custom_msgs.msg import CalibrationEvent
except ImportError:  # pragma: no cover
    CalibrationEvent = None
try:
    from custom_msgs.msg import GnssHeading
except ImportError:  # pragma: no cover
    GnssHeading = None
try:
    from custom_msgs.msg import Mission
except ImportError:  # pragma: no cover
    Mission = None
try:
    from custom_msgs.msg import MissionCatalog, MissionProgress
except ImportError:  # pragma: no cover
    MissionCatalog = MissionProgress = None
try:
    from xsens_mti_ros2_driver.msg import XsStatusWord
except ImportError:  # pragma: no cover
    XsStatusWord = None
try:
    from ublox_ubx_msgs.msg import UBXNavHPPosLLH, UBXNavPVT
except ImportError:  # pragma: no cover
    UBXNavHPPosLLH = UBXNavPVT = None
try:
    from marine_acoustic_msgs.msg import Dvl
except ImportError:  # pragma: no cover
    Dvl = None
try:
    from mavros_msgs.msg import State
except ImportError:  # pragma: no cover
    State = None
try:
    from ekf_localization_pkg.ekf_ready import EkfReadiness
except ImportError:  # pragma: no cover
    EkfReadiness = None

LATCHED = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)
LEVEL_RANK = {"fail": 3, "warn": 2, "idle": 1, "ok": 0}
NAME_RE = re.compile(r"^[A-Za-z0-9_.\-]{1,64}$")

IN_WATER_DEPTH_M = 0.3      # below this pressure depth the vehicle counts as "in water"
DVL_CONFIG_PERIOD_S = 10.0  # get_config poll period while in water
FRESH_S = 2.0               # a sensor topic older than this is "not publishing"


def row(level: str, label: str, value: str = "", advisory: bool = False) -> dict:
    """One readiness row. advisory=True: shown with its own light, but it neither blocks the step's
    readiness nor the steps that require it (information only)."""
    r = {"level": level, "label": label, "value": value}
    if advisory:
        r["advisory"] = True
    return r


def gating(rows):
    return [r for r in rows if not r.get("advisory")]


def worst(levels) -> str:
    levels = list(levels)
    return max(levels, key=lambda lv: LEVEL_RANK[lv]) if levels else "idle"


def validate_arg(spec: dict, raw) -> str:
    """Validate one action argument; return its string form or raise ValueError."""
    kind = spec.get("type", "name")
    s = str(raw).strip()
    if kind == "name_or_empty":
        if s and not NAME_RE.match(s):
            raise ValueError(f"{spec['name']}: letters, digits, _ . - only (got '{s}')")
        return s
    if kind == "name":
        if not NAME_RE.match(s):
            raise ValueError(f"{spec['name']}: letters, digits, _ . - only (got '{s}')")
        return s
    if kind == "int":
        return str(int(s))
    if kind == "float":
        v = float(s)
        if not math.isfinite(v):
            raise ValueError(f"{spec['name']}: not a number")
        return repr(v)
    if kind == "choice":
        choices = [str(c) for c in spec.get("choices", [])]
        if s not in choices:
            raise ValueError(f"{spec['name']}: '{s}' not in {choices}")
        return s
    raise ValueError(f"unknown argument type {kind}")


def import_srv(name: str):
    """'custom_msgs/srv/GoToWaypoint' -> the service class."""
    pkg, kind, cls = name.split("/")
    return getattr(importlib.import_module(f"{pkg}.{kind}"), cls)


def fill_request(srv_type, template: dict, values: dict):
    """
    Build a request of srv_type from `template` ({arg} placeholders).

    Each value is cast to its field's type.
    """
    req = srv_type.Request()
    types = srv_type.Request.get_fields_and_field_types()
    for field, tmpl in (template or {}).items():
        if field not in types:
            raise ValueError(f"{srv_type.__name__} has no request field {field}")
        raw = str(tmpl).format(**values)
        t = types[field]
        if t.startswith(("int", "uint")) or t in ("byte", "octet"):
            val = int(raw)
        elif t in ("float", "double"):
            val = float(raw)
        elif t == "boolean":
            val = raw.strip().lower() in ("1", "true", "yes", "on")
        else:
            val = raw
        setattr(req, field, val)
    return req


def fill_cmd(cmd, values: dict):
    return [part.format(**values) for part in cmd]


def parse_health_value(text: str) -> str:
    """'🔴 FAIL symlink missing; 🟢 OK 88.0 Hz' -> worst level."""
    if "FAIL" in text:
        return "fail"
    if "WARN" in text:
        return "warn"
    if "OK" in text:
        return "ok"
    return "idle"


def abort_line(lines):
    """Last line of a process output that reports an ABORT (calibration scripts), else None."""
    for line in reversed(lines or []):
        txt = line.strip()
        if "ABORT:" in txt:
            return txt[:300]
    return None


class ProcessRun:
    """One running (or finished) subprocess of an action."""

    def __init__(self, argv, log_path, values=None):
        self.argv = argv
        self.values = values or {}      # validated action arguments (e.g. bag_name)
        self.stop_requested = False
        self.log_path = log_path
        self.lines = collections.deque(maxlen=12)
        self.lock = threading.Lock()
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log_file = open(log_path, "a", encoding="utf-8")
        self.log_file.write(f"\n=== {datetime.now().isoformat(timespec='seconds')} $ {' '.join(argv)}\n")
        self.proc = subprocess.Popen(  # noqa: S603 (argv list, no shell)
            argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True,
            text=True, bufsize=1,
        )
        self.started = time.time()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        for line in self.proc.stdout:
            line = line.rstrip("\n")
            with self.lock:
                self.lines.append(line[-300:])
            self.log_file.write(line + "\n")
            self.log_file.flush()
        self.log_file.close()

    def running(self) -> bool:
        return self.proc.poll() is None

    def tail(self):
        with self.lock:
            return list(self.lines)

    def stop(self, timeout: float = 10.0):
        if not self.running():
            return
        self.stop_requested = True
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(os.getpgid(self.proc.pid), sig)
            except ProcessLookupError:
                return
            try:
                self.proc.wait(timeout=timeout)
                return
            except subprocess.TimeoutExpired:
                continue


class StartupManager(Node):

    def __init__(self) -> None:
        super().__init__("startup_manager")
        default_cfg = os.path.join(get_package_share_directory("config_pkg"), "config", "startup_steps.yaml")
        self.declare_parameter("steps_file", default_cfg)
        self.declare_parameter("log_dir", os.path.join(Logs.ROSBAG_DIR, "startup_logs"))
        self.declare_parameter("dvl_get_config_service", "/sensors/get_config")  # driver ns-relative service
        with open(str(self.get_parameter("steps_file").value), encoding="utf-8") as f:
            self.steps = yaml.safe_load(f)["steps"]
        self.log_dir = os.path.join(str(self.get_parameter("log_dir").value),
                                    datetime.now().strftime("%Y-%m-%d"))

        self.runs: dict = {}         # (step, action) -> ProcessRun (latest)
        self.last: dict = {}         # (step, action) -> {"status", "message", "time_s", "exit_code"}
        self.ran: set = set()        # (step, action) that ran at least once this session
        self.svc_clients: dict = {}
        self.topic_pubs: dict = {}
        self.v: dict = {}            # latest values of watched topics
        self.t: dict = {}            # monotonic receive times

        self._subscribe()
        self.ekf = EkfReadiness(self) if EkfReadiness is not None else None
        self._dvl_config_client = self.create_client(
            Trigger, str(self.get_parameter("dvl_get_config_service").value))
        self._dvl_config_due = 0.0

        # Publishers of the topic buttons are created NOW, not on the first press: a publisher created
        # right before publishing is not yet discovered by the subscriber and the message is lost
        # (seen in the test: /pixhawk/mode_cmd MANUAL and /gyro_bias_trigger never arrived).
        for step in self.steps:
            for action in step.get("actions", []):
                if action.get("kind") == "topic":
                    self._topic_publisher(action)

        self.state_pub = self.create_publisher(String, "/startup/state", LATCHED)
        self.create_subscription(String, "/startup/command", self._on_command, 10)
        self.create_timer(1.0, self._tick)
        self.get_logger().info(f"startup_manager: {len(self.steps)} steps from "
                               f"{self.get_parameter('steps_file').value}; logs in {self.log_dir}")

    # ------------------------------------------------------------------ topic cache

    def _keep(self, name, fn=None):
        def cb(msg):
            self.t[name] = time.monotonic()
            self.v[name] = fn(msg) if fn else msg
        return cb

    def _on_dvl_velocity(self, msg):
        self._keep("dvl")(msg)
        # DVL clock: receive time - header stamp (the A50 stamps with its own clock; without NTP it can be
        # years off -> the global EKF drops every DVL message, lake 12-11).
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if st > 0.0:
            self.v["dvl_clock_s"] = self.get_clock().now().nanoseconds * 1e-9 - st

    def _fresh(self, name, max_age=FRESH_S) -> bool:
        return name in self.t and time.monotonic() - self.t[name] < max_age

    def _subscribe(self):
        sub, sd = self.create_subscription, qos_profile_sensor_data
        sub(DiagnosticArray, "/diagnostics", self._on_diagnostics, 20)
        sub(DiagnosticArray, "/diagnostics_software", self._on_diag_software, 10)
        if CalibrationEvent is not None:
            for name in ("xsens_gyro_bias", "sbl_topside_heading", "imu_yaw_offset", "heading_check"):
                sub(CalibrationEvent, f"/calibration/{name}", self._keep("cal_" + name), LATCHED)
        if XsStatusWord is not None:
            sub(XsStatusWord, "/status", self._keep("xs_status", lambda m: int(m.no_rotation_update_status)), 10)
        if UBXNavPVT is not None:
            sub(UBXNavPVT, "/ubx_nav_pvt", self._keep("pvt"), sd)
            sub(UBXNavHPPosLLH, "/ubx_nav_hp_pos_llh", self._keep("hp"), sd)
            # both receivers separately (the topics above are gnss_selector's choice)
            sub(UBXNavPVT, "/gnss1/ubx_nav_pvt", self._keep("pvt_rear"), sd)
            sub(UBXNavPVT, "/gnss2/ubx_nav_pvt", self._keep("pvt_front"), sd)
        sub(String, "/gnss/selector_status", self._keep("gnss_sel", lambda m: json.loads(m.data)), LATCHED)
        if Dvl is not None:
            sub(Dvl, "/sensors/dvl/velocity", self._on_dvl_velocity, sd)
        if State is not None:
            sub(State, "/pixhawk/heartbeat", self._keep("hb"), sd)
        sub(PoseWithCovarianceStamped, "/sensors/pressure/pose_enu",
            self._keep("depth", lambda m: -float(m.pose.pose.position.z)), sd)
        if GnssHeading is not None:
            sub(GnssHeading, "/gnss/heading", self._keep("gnss_heading"), 10)
        sub(String, "/imu_yaw_correction/calibration_result",
            self._keep("cal_result", lambda m: json.loads(m.data)), LATCHED)
        sub(String, "/sbl_quick_check/verdict", self._keep("sbl_verdict", lambda m: json.loads(m.data)), LATCHED)
        sub(String, "/sbl/mount", self._keep("sbl_mount", lambda m: json.loads(m.data)), LATCHED)
        sub(String, "/sensors/water/state", self._keep("water", lambda m: json.loads(m.data)), LATCHED)
        sub(String, "/mission_status", self._keep("mission_status", lambda m: m.data), 10)
        if Mission is not None:
            # mission_manager's active mission (latched): shows what "Load mission" / an upload loaded.
            sub(Mission, "/mission/active", self._keep("mission_active", lambda m: (
                m.name, len(m.waypoints), bool(m.transformed),
                os.path.basename(m.source))), LATCHED)
        if MissionCatalog is not None:
            # Every mission file on the vehicle: the choices of "Load mission" (choices_from).
            sub(MissionCatalog, "/mission_manager/catalog", self._keep(
                "mission_catalog", lambda m: [e.file for e in m.entries if e.valid]), LATCHED)
            # mission_control's run status: the same line the Mission Manager panel shows.
            sub(MissionProgress, "/mission/progress", self._keep("mission_progress", lambda m: (
                int(m.state), m.text)), LATCHED)

    def _on_diagnostics(self, msg: DiagnosticArray):
        for st in msg.status:
            if st.name == "Health Check":
                self.v["health"] = (time.time(), st.message,
                                    [(kv.key, kv.value) for kv in st.values])
                self.t["health"] = time.monotonic()

    def _on_diag_software(self, msg: DiagnosticArray):
        for st in msg.status:
            if st.name == "Autonomy Stack":
                self.v["nav2_diag"] = (int.from_bytes(st.level, "little") if isinstance(st.level, bytes)
                                       else int(st.level), st.message)
                self.t["nav2_diag"] = time.monotonic()

    # ------------------------------------------------------------------ checks

    def check(self, name: str):
        fn = CHECKS.get(name)
        if fn is None:
            return [row("warn", name, "unknown check")]
        try:
            return fn(self)
        except Exception as exc:  # a broken check must not stop the manager
            return [row("warn", name, f"check error: {type(exc).__name__}: {exc}")]

    def process_rows(self, step_id, action_id, label):
        run = self.runs.get((step_id, action_id))
        last = self.last.get((step_id, action_id))
        if run is not None and run.running():
            return row("warn", label, "running …")
        if last is None:
            return row("idle", label, "not run yet")
        lvl = {"ok": "ok", "stopped": "idle"}.get(last["status"], "fail")
        return row(lvl, label, last["message"])

    def _poll_dvl_config(self):
        depth = self.v.get("depth")
        if depth is None or depth < IN_WATER_DEPTH_M or time.monotonic() < self._dvl_config_due:
            return
        self._dvl_config_due = time.monotonic() + DVL_CONFIG_PERIOD_S
        if not self._dvl_config_client.service_is_ready():
            self.v["dvl_config"] = {"error": "get_config service not available"}
            return
        fut = self._dvl_config_client.call_async(Trigger.Request())

        def done(f):
            try:
                res = f.result()
                self.v["dvl_config"] = json.loads(res.message) if res.success else {"error": res.message}
            except Exception as exc:  # noqa: BLE001
                self.v["dvl_config"] = {"error": str(exc)}
            self.t["dvl_config"] = time.monotonic()
        fut.add_done_callback(done)

    # ------------------------------------------------------------------ commands

    def _find(self, step_id, action_id):
        for step in self.steps:
            if step["id"] == step_id:
                for action in step.get("actions", []):
                    if action["id"] == action_id:
                        return step, action
        return None, None

    def _on_command(self, msg: String):
        try:
            cmd = json.loads(msg.data)
            step_id, action_id = cmd["step"], cmd["action"]
        except (ValueError, KeyError, TypeError):
            self.get_logger().warn(f"bad /startup/command: {msg.data[:200]}")
            return
        step, action = self._find(step_id, action_id)
        key = (step_id, action_id)
        if action is None:
            self.get_logger().warn(f"unknown step/action {step_id}/{action_id}")
            return
        try:
            if cmd.get("op") == "stop":
                threading.Thread(target=self._stop, args=key, daemon=True).start()
            else:
                self._run_action(step, action, cmd.get("args") or {}, bool(cmd.get("force")))
        except Exception as exc:  # noqa: BLE001
            self.last[key] = {"status": "failed", "message": str(exc), "time_s": time.time(), "exit_code": None}
            self.get_logger().warn(f"{step_id}/{action_id}: {exc}")
        self._publish_state()

    def _run_action(self, step, action, args: dict, force: bool):
        key = (step["id"], action["id"])
        if not force:
            blocked = self._blocked_by(step)
            if blocked:
                raise RuntimeError(f"waiting for: {', '.join(blocked)} (confirm to run anyway)")
            if action.get("once_warning") and key in self.ran:
                raise RuntimeError("already ran in this session (confirm to run again)")
        kind = action["kind"]
        self.get_logger().info(f"action {key[0]}/{key[1]} ({kind}) args={args}")
        if kind == "process":
            run = self.runs.get(key)
            if run is not None and run.running():
                raise RuntimeError("already running")
            values = {spec["name"]: validate_arg(spec, args.get(spec["name"], spec.get("default")))
                      for spec in action.get("args", [])}
            argv = fill_cmd(action["cmd"], values)
            log_path = os.path.join(self.log_dir, f"{key[0]}_{key[1]}.log")
            self.runs[key] = ProcessRun(argv, log_path, values)
            self.ran.add(key)
            self.last[key] = {"status": "running", "message": " ".join(argv), "time_s": time.time(),
                              "exit_code": None}
        elif kind == "stop":
            self._stop(step["id"], action["target"])
        elif kind == "service":
            if action.get("srv"):
                values = {spec["name"]: validate_arg(spec, args.get(spec["name"],
                                                                    spec.get("default")))
                          for spec in self._resolve_args(action)}
                srv_type = import_srv(action["srv"])
                self._call_trigger(key, action["service"], srv_type,
                                   fill_request(srv_type, action.get("request"), values))
            else:
                self._call_trigger(key, action["service"])
        elif kind == "param":
            values = {spec["name"]: validate_arg(spec, args.get(spec["name"], spec.get("default")))
                      for spec in self._resolve_args(action)}
            params = {name: str(tmpl).format(**values) for name, tmpl in action["params"].items()}
            self._set_params(key, action["node"], params)
        elif kind == "topic":
            also = action.get("also_stop") or []
            for target in ([also] if isinstance(also, str) else also):
                threading.Thread(target=self._stop, args=(step["id"], target), daemon=True).start()
            n_sub = self._topic_publisher(action).get_subscription_count()
            self._publish_topic(action)
            self.ran.add(key)
            self.last[key] = {"status": "ok" if n_sub else "failed",
                              "message": f"published on {action['topic']}"
                              + ("" if n_sub else " — NO subscriber (is its node running?)"),
                              "time_s": time.time(), "exit_code": None}
        else:
            raise RuntimeError(f"unknown action kind {kind}")

    def _stop(self, step_id, action_id):
        run = self.runs.get((step_id, action_id))
        if run is not None:
            run.stop()

    def _resolve_args(self, action) -> list:
        """Return the action args, `choices_from` filled from live data (missions, waypoints)."""
        out = []
        for spec in action.get("args", []):
            src = spec.get("choices_from")
            if src:
                choices = self._live_choices(src) or spec.get("choices", [])
                spec = dict(spec, type="choice", choices=choices)
                if spec["choices"] and str(spec.get("default")) not in spec["choices"]:
                    spec["default"] = self._live_default(src, spec["choices"])
            out.append(spec)
        return out

    def _live_choices(self, src: str) -> list:
        if src == "mission_catalog":
            return list(self.v.get("mission_catalog") or [])
        if src == "active_waypoints":
            active = self.v.get("mission_active")
            return [str(i) for i in range(1, (active[1] if active else 0) + 1)]
        raise ValueError(f"unknown choices_from {src}")

    def _live_default(self, src: str, choices: list) -> str:
        active = self.v.get("mission_active")
        if src == "mission_catalog" and active and active[3] in choices:
            return active[3]
        return choices[0]

    def _call_trigger(self, key, service, srv_type=Trigger, request=None):
        client = self.svc_clients.get(service)
        if client is None:
            client = self.svc_clients[service] = self.create_client(srv_type, service)
        if not client.service_is_ready():
            raise RuntimeError(f"service {service} not available (is its node running?)")
        self.ran.add(key)
        self.last[key] = {"status": "running", "message": f"calling {service} …", "time_s": time.time(),
                          "exit_code": None}
        fut = client.call_async(request if request is not None else srv_type.Request())

        def done(f):
            try:
                res = f.result()
                self.last[key] = {"status": "ok" if res.success else "failed",
                                  "message": res.message[:400], "time_s": time.time(), "exit_code": None}
            except Exception as exc:  # noqa: BLE001
                self.last[key] = {"status": "failed", "message": str(exc), "time_s": time.time(),
                                  "exit_code": None}
            self._publish_state()
        fut.add_done_callback(done)

    def _topic_publisher(self, action):
        topic, kind = action["topic"], action.get("msg_type", "empty")
        mtype = {"empty": Empty, "bool": Bool, "string": String}[kind]
        pub = self.topic_pubs.get(topic)
        if pub is None:
            pub = self.topic_pubs[topic] = self.create_publisher(mtype, topic, 10)
        return pub

    def _set_params(self, key, node_name, params: dict):
        """Set string parameters of a running node (like `ros2 param set`)."""
        service = node_name.rstrip("/") + "/set_parameters"
        client = self.svc_clients.get(service)
        if client is None:
            client = self.svc_clients[service] = self.create_client(SetParameters, service)
        if not client.service_is_ready():
            raise RuntimeError(f"{node_name} not running (no {service})")
        req = SetParameters.Request()
        req.parameters = [ParameterMsg(name=n, value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                                                    string_value=v))
                          for n, v in params.items()]
        self.ran.add(key)
        self.last[key] = {"status": "running", "message": f"setting {params} …", "time_s": time.time(),
                          "exit_code": None}
        fut = client.call_async(req)

        def done(f):
            try:
                results = f.result().results
                bad = [r.reason for r in results if not r.successful]
                self.last[key] = {"status": "failed" if bad else "ok",
                                  "message": "; ".join(bad) if bad else
                                  ", ".join(f"{k}={v or '(none)'}" for k, v in params.items()),
                                  "time_s": time.time(), "exit_code": None}
            except Exception as exc:  # noqa: BLE001
                self.last[key] = {"status": "failed", "message": str(exc), "time_s": time.time(),
                                  "exit_code": None}
            self._publish_state()
        fut.add_done_callback(done)

    def _publish_topic(self, action):
        kind = action.get("msg_type", "empty")
        pub = self._topic_publisher(action)
        if pub.get_subscription_count() == 0:
            self.get_logger().warn(f"{action['topic']}: no subscriber (is its node running?)")
        if kind == "empty":
            pub.publish(Empty())
        elif kind == "bool":
            pub.publish(Bool(data=bool(action.get("data", True))))
        else:
            pub.publish(String(data=str(action.get("data", ""))))

    # ------------------------------------------------------------------ state

    def _step_levels(self):
        out = {}
        for step in self.steps:
            rows = [r for c in step.get("checks", []) for r in self.check(c)]
            out[step["id"]] = rows
        return out

    def _blocked_by(self, step, levels=None):
        levels = levels if levels is not None else self._step_levels()
        return [req for req in step.get("requires", [])
                if not gating(levels.get(req, [])) or any(r["level"] != "ok" for r in gating(levels[req]))]

    def _tick(self):
        for key, run in list(self.runs.items()):
            last = self.last.get(key)
            if last and last["status"] == "running" and not run.running():
                code = run.proc.returncode
                tail = run.tail()
                status = "stopped" if run.stop_requested else ("ok" if code == 0 else "failed")
                # A script ABORT is a failure even if `ros2 launch` exits 0; show its reason, not the
                # launch's "process has finished cleanly" (step 7, lake 12-11).
                abort = abort_line(tail)
                if abort and status == "ok":
                    status = "failed"
                self.last[key] = {"status": status,
                                  "message": abort or (tail[-1] if tail else "") or f"exit code {code}",
                                  "time_s": time.time(), "exit_code": code}
        self._poll_dvl_config()
        self._publish_state()

    def _publish_state(self):
        levels = self._step_levels()
        steps_out = []
        for step in self.steps:
            rows = levels[step["id"]]
            blocked = self._blocked_by(step, levels)
            actions, log = [], []
            for action in step.get("actions", []):
                key = (step["id"], action["id"])
                run = self.runs.get(key)
                if run is not None:
                    log += run.tail()
                pred = VISIBLE_IF.get(action.get("visible_if", ""), lambda _s: True)
                actions.append({
                    "id": action["id"], "label": action["label"], "kind": action["kind"],
                    "args": self._resolve_args(action), "confirm": action.get("confirm"),
                    "once_warning": action.get("once_warning"),
                    "long_running": bool(action.get("long_running")),
                    "enabled": not blocked, "visible": bool(pred(self)),
                    "running": bool(run is not None and run.running()),
                    "ran": key in self.ran, "last": self.last.get(key),
                })
            steps_out.append({
                "id": step["id"], "label": step["label"], "hint": step.get("hint", ""),
                "requires": step.get("requires", []), "blocked_by": blocked,
                "checks": rows, "level": worst(r["level"] for r in gating(rows)) if gating(rows) else "ok",
                "ready": bool(gating(rows)) and all(r["level"] == "ok" for r in gating(rows)),
                "actions": actions, "log": log[-12:],
            })
        self.state_pub.publish(String(data=json.dumps({"time_s": round(time.time(), 2), "steps": steps_out})))

    def shutdown(self):
        for run in self.runs.values():
            run.stop(timeout=5.0)


# ====================================================================== readiness checks
# Each takes the manager and returns a list of rows (level ok / warn / fail / idle).

def _cal_event(m: StartupManager, name):
    return m.v.get("cal_" + name)


def _ago(t_s: float) -> str:
    d = time.time() - t_s
    return f"{d:.0f} s ago" if d < 120 else f"{d / 60:.0f} min ago"


def check_bag(m):
    run = m.runs.get(("bag", "start"))
    if run is None or not run.running():
        return [row("idle", "recording", "not recording")]
    prefix = run.values.get("bag_name", "") + "_"
    base = Logs.ROSBAG_DIR
    try:   # record_bag.launch.py writes <bag_name>_<YYYY_MM_DD-HH_MM_SS>; take the newest
        folders = sorted((os.path.join(base, d) for d in os.listdir(base)
                          if d.startswith(prefix) and os.path.isdir(os.path.join(base, d))),
                         key=os.path.getmtime)
    except OSError:
        folders = []
    if not folders:
        return [row("warn", "recording", "started, no bag folder yet")]
    size = 0
    for root, _dirs, files in os.walk(folders[-1]):
        size += sum(os.path.getsize(os.path.join(root, f)) for f in files)
    return [row("ok", "recording", f"{os.path.basename(folders[-1])} · {size / 1e6:.1f} MB")]


def check_health(m):
    h = m.v.get("health")
    if h is None:
        return [row("idle", "health check", "not run yet (press 'Run health check')")]
    t_wall, message, values = h
    rows = [row(parse_health_value(val), key, val) for key, val in values]
    rows.insert(0, row("ok" if all(r["level"] == "ok" for r in rows) else worst(r["level"] for r in rows),
                       "health check", f"{message} · {_ago(t_wall)}"))
    return rows


def check_gyro_bias(m):
    rows = []
    st = m.v.get("xs_status")
    if st == 3:
        rows.append(row("warn", "estimation", "running — keep still"))
    ev = _cal_event(m, "xsens_gyro_bias")
    if ev is None:
        if XsStatusWord is None or CalibrationEvent is None:
            rows.append(row("warn", "gyro bias", "message types not available"))
        else:
            rows.append(row("idle", "gyro bias", "no estimation recorded yet"))
    else:
        t = ev.header.stamp.sec + ev.header.stamp.nanosec * 1e-9
        rows.append(row("ok" if ev.status == "ok" else "fail", "gyro bias", f"{ev.status} · {_ago(t)}"))
    return rows


def check_rtk(m):
    if UBXNavPVT is None:
        return [row("warn", "RTK", "ublox messages not available")]
    if not m._fresh("pvt"):
        return [row("fail", "GNSS", "no /ubx_nav_pvt")]
    pvt = m.v["pvt"]
    carr = getattr(getattr(pvt, "carr_soln", None), "status", None)
    name = {0: "none", 1: "FLOAT", 2: "FIXED"}.get(carr, str(carr))
    rows = [row("ok" if carr == 2 else ("warn" if carr == 1 else "fail"), "RTK", name)]
    hp = m.v.get("hp")
    if hp is not None:
        h_acc = float(hp.h_acc) * 1e-4
        rows.append(row("ok" if h_acc <= 0.05 else ("warn" if h_acc <= 0.5 else "fail"),
                        "h_acc", f"{h_acc * 100:.1f} cm"))
    rows.append(gnss_selector_row(m))
    rows.append(gnss_receiver_row(m, "pvt_rear", "rear (rx1)"))
    rows.append(gnss_receiver_row(m, "pvt_front", "front (rx2)"))
    return rows


CARR_NAMES = {0: "none", 1: "FLOAT", 2: "FIXED"}


def gnss_receiver_row(m, key, label):
    """One receiver on its own topic: silent -> fail, alive but not RTK FIXED -> warn."""
    if not m._fresh(key, 3.0):
        return row("fail", label, "no messages (receiver silent / driver not running)")
    pvt = m.v[key]
    carr = getattr(getattr(pvt, "carr_soln", None), "status", None)
    sats = getattr(pvt, "num_sv", None)
    return row("ok" if carr == 2 else "warn", label, f"RTK {CARR_NAMES.get(carr, str(carr))}, {sats} sats")


def gnss_selector_row(m):
    """Which receiver feeds /fix, /ubx_nav_pvt (gnss_selector)."""
    if not m._fresh("gnss_sel", 5.0):
        return row("fail", "active receiver", "no /gnss/selector_status (gnss_selector not running?)")
    st = m.v["gnss_sel"]
    active = st.get("active")
    if active == "rear":
        return row("ok", "active receiver", "rear (primary)")
    if active == "front":
        return row("warn", "active receiver", f"FRONT (failover: {st.get('reason', '?')})")
    return row("fail", "active receiver", f"none ({st.get('reason', '?')})")


def check_sbl_position(m):
    return [m.process_rows("sbl_position", "run", "topside position")]


WATER_FRESH_S = 5.0


def water_sound_speed(m):
    """The water node's published sound speed (m/s) or None."""
    if not m._fresh("water", WATER_FRESH_S):
        return None
    return (m.v.get("water") or {}).get("published_m_s")


def dvl_sound_speed_row(dvl_sos, water_c):
    """DVL sound speed vs the water node's value (the node writes it into the driver)."""
    if dvl_sos is None:
        return row("fail", "sound speed", "not reported by the DVL")
    dvl_sos = float(dvl_sos)
    if water_c is None:
        if abs(dvl_sos - 1500.0) < 0.5:
            return row("fail", "sound speed", f"{dvl_sos:.0f} m/s = driver default; set the water temperature above")
        return row("warn", "sound speed", f"{dvl_sos:.0f} m/s (no water value to compare)")
    if abs(dvl_sos - round(float(water_c))) <= 1.0:
        return row("ok", "sound speed", f"{dvl_sos:.0f} m/s (water {float(water_c):.1f})")
    return row("fail", "sound speed", f"DVL {dvl_sos:.0f} m/s ≠ water {float(water_c):.1f} m/s "
                                      "(water_sound_speed rewrites it within ~10 s)")


def check_water(m):
    """Water temperature -> sound speed (typed or Keller), used by the DVL and the SBL correction."""
    if not m._fresh("water", WATER_FRESH_S):
        return [row("fail", "water", "no /sensors/water/state (water_sound_speed not running?)")]
    w = m.v["water"]
    mode, c, temp = w.get("mode"), w.get("sound_speed_m_s"), w.get("temperature_c")
    if c is None:
        rows = [row("fail", "sound speed", str(w.get("source", "no value")))]
    else:
        held = "held" in str(w.get("source", ""))
        src = str(w.get("source", mode))
        rows = [row("warn" if held else "ok", "sound speed", f"{c:.1f} m/s ← {temp:.2f} °C ({src})")]
    if mode == "keller":
        raw = w.get("keller_raw_c")
        rows.append(row("idle", "Keller", (f"{raw:.2f} °C raw, " if raw is not None else "no reading, ")
                        + f"in water {w.get('in_water_for_s', 0):.0f}/{w.get('settle_s', 0):.0f} s",
                        advisory=True))
    st = str(w.get("dvl_status", ""))
    rows.append(row("ok" if st == "ok" else "warn", "DVL write", st or "—", advisory=True))
    return rows


def check_dvl(m):
    rows = []
    depth = m.v.get("depth")
    in_water = depth is not None and depth >= IN_WATER_DEPTH_M
    rows.append(row("ok" if in_water else "idle", "in water",
                    "no pressure depth" if depth is None else f"depth {depth:.2f} m"))
    if not in_water:
        return rows
    cfg = m.v.get("dvl_config")
    if cfg is None:
        rows.append(row("idle", "DVL config", "asking get_config …"))
    elif "error" in cfg:
        rows.append(row("fail", "DVL config", str(cfg["error"])[:120]))
    else:
        acoustic = bool(cfg.get("acoustic_enabled"))
        sos = cfg.get("speed_of_sound")
        rows.append(row("ok" if acoustic else "fail", "acoustics", "on" if acoustic else "OFF (DVL page)"))
        rows.append(dvl_sound_speed_row(sos, water_sound_speed(m)))
    if Dvl is not None:
        if not m._fresh("dvl"):
            rows.append(row("fail", "velocity", "no /sensors/dvl/velocity"))
        else:
            beams = getattr(m.v["dvl"], "num_good_beams", None)
            rows.append(row("ok" if beams is not None and beams >= 4 else "warn", "beams", f"{beams} good"))
            rows.append(dvl_clock_row(m.v.get("dvl_clock_s")))
    return rows


DVL_CLOCK_MAX_S = 1.0


def dvl_clock_row(offset_s):
    """Receive time - DVL stamp. Normal ~0.1 s (pool 12-10); years off without NTP (lake 12-11)."""
    if offset_s is None:
        return row("idle", "DVL clock", "no stamp yet")
    if abs(offset_s) <= DVL_CLOCK_MAX_S:
        return row("ok", "DVL clock", f"stamps {offset_s:+.2f} s behind the Jetson")
    if abs(offset_s) > 86400.0:
        txt = f"{offset_s / 86400.0:+.0f} days"
    else:
        txt = f"{offset_s:+.1f} s"
    return row("fail", "DVL clock",
               f"DVL time off by {txt} — global EKF drops the DVL. Set NTP / time on the DVL web page")


def check_gnss_heading(m):
    """Advisory row: is the dual-antenna heading (reference of the calibration) available right now?"""
    if GnssHeading is None:
        return row("warn", "GNSS heading (info)", "custom_msgs/GnssHeading not available", advisory=True)
    if not m._fresh("gnss_heading", 3.0):
        return row("warn", "GNSS heading (info)", "no /gnss/heading (dual_gnss_heading not running?)",
                   advisory=True)
    h = m.v["gnss_heading"]
    names = {0: "none", 1: "float", 2: "fixed"}
    rtk = f"RTK rear {names.get(h.carr_soln_rear, '?')} / front {names.get(h.carr_soln_front, '?')}"
    if h.valid:
        return row("ok", "GNSS heading (info)",
                   f"{h.heading_compass_deg:.1f}° ±{h.sigma_deg:.1f}° · baseline {h.baseline_m:.3f} m "
                   + (f"(frames {h.baseline_expected_m:.3f} m)" if math.isfinite(h.baseline_expected_m)
                      else "(TEMPORARY: frames assumed along x)")
                   + f" · {rtk}", advisory=True)
    return row("warn", "GNSS heading (info)", f"not valid: {h.reason} — calibration uses the course method",
               advisory=True)


def check_heading_cal(m):
    gnss_row = check_gnss_heading(m)
    res = m.v.get("cal_result")
    if res is None:
        return [row("idle", "heading calibration", "not run yet"), gnss_row]
    st = res.get("status")
    lvl = {"ok": "ok", "running": "warn", "warn_turned": "warn", "warn_crab": "warn"}.get(st, "fail")
    detail = f"{st}, offset {res.get('offset_applied_deg')}°"
    src = res.get("heading_source")
    if src:
        detail += f" · {'dual antenna' if src == 'dual_antenna' else 'course (drive)'}"
    if res.get("time_s"):
        detail += f" · {_ago(float(res['time_s']))}"
    if st == "aborted":
        detail += f" — {res.get('reason', '')}"
    if st in ("rejected_turned", "rejected_crab"):
        # Not applied (imu_yaw_correction reject_suspect): the old offset is still in use.
        detail = (f"REJECTED, not applied — {res.get('reason', '')}; offset stays "
                  f"{res.get('offset_applied_deg')}° · hold still and calibrate again")
    return [row(lvl, "heading calibration", detail), gnss_row]


def check_sbl_heading(m):
    ev = _cal_event(m, "sbl_topside_heading")
    rows = [m.process_rows("sbl_heading", "run", "calibration run")]
    if ev is None:
        rows.append(row("idle", "topside heading", "no value seen yet (calibration_monitor)"))
    else:
        t = ev.header.stamp.sec + ev.header.stamp.nanosec * 1e-9
        rows.append(row("ok" if ev.status in ("written", "changed", "observed") else "warn",
                        "topside heading", f"{ev.value:.1f}° ({ev.status}) · {_ago(t)}"))
    # A process that ran and failed is worth seeing; one that never ran is fine if the value is known.
    if rows[0]["level"] == "idle":
        rows.pop(0)
    return rows


def sbl_mount_row(mount_msg):
    """Active SBL locator mount (sbl_mount node, /sbl/mount)."""
    if mount_msg is None:
        return row("warn", "SBL mount", "no /sbl/mount (sbl_mount node not running?)")
    arm = mount_msg.get("lever_arm_m") or [float("nan")] * 3
    return row("ok", "SBL mount", f"{str(mount_msg.get('mount', '?')).upper()} · locator z {arm[2]:+.3f} m "
               "from base_link (switch: Set SBL mount)")


def check_sbl_check(m):
    mount = sbl_mount_row(m.v.get("sbl_mount"))
    v = m.v.get("sbl_verdict")
    if v is None:
        return [row("idle", "SBL go/no-go", "no verdict yet (first after 30 s)"), mount]
    lvl = {"OK": "ok", "DEGRADED": "warn"}.get(v.get("verdict"), "fail")
    detail = f"{v.get('verdict')} · {v.get('n_pings')} pings · {v.get('label') or '-'}"
    if v.get("reasons"):
        detail += " — " + "; ".join(v["reasons"])[:160]
    return [row(lvl, "SBL go/no-go", detail), mount]


def _ekf_rows(m):
    if m.ekf is None:
        return None, None, [row("warn", "EKF readiness", "ekf_localization_pkg not available")]
    nav2, guided, rows = m.ekf.evaluate_rows()
    lv = {True: "ok", False: "fail", None: "warn"}
    return nav2, guided, [row(lv[r["ok"]], r["label"], r["detail"]) for r in rows]


def check_ekf(m):
    _, _, rows = _ekf_rows(m)
    keep = ("local EKF", "GNSS datum", "global EKF", "TF map", "GNSS gate")
    return [r for r in rows if r["label"].startswith(keep)] or rows


def check_extnav(m):
    _, _, rows = _ekf_rows(m)
    keep = ("bridge forwards", "Pixhawk yaw", "heading_check")
    out = [r for r in rows if r["label"].startswith(keep)]
    ex = (m.ekf.v.get("extnav") if m.ekf is not None else None) or {}
    if ex.get("yaw_state") == "latched":
        out.append(row("fail", "Pixhawk yaw latched", "reboot the Pixhawk while DISARMED"))
    return out or rows


def check_nav2(m):
    nav2, guided, _ = _ekf_rows(m)
    rows = [row("ok" if nav2 else "fail", "NAV2 READY", ""),
            row("ok" if guided else "fail", "GUIDED READY", "")]
    if m._fresh("nav2_diag", 5.0):
        level, message = m.v["nav2_diag"]
        rows.append(row({0: "ok", 1: "warn"}.get(level, "fail"), "Nav2 lifecycle", message))
    else:
        rows.append(row("idle", "Nav2 lifecycle", "no /diagnostics_software"))
    return rows


def check_mission(m):
    rows = []
    if m._fresh("hb", 3.0):
        hb = m.v["hb"]
        rows.append(row("ok", "Pixhawk", f"{hb.mode} · {'ARMED' if hb.armed else 'disarmed'}"))
    else:
        rows.append(row("fail", "Pixhawk", "no heartbeat"))
    active = m.v.get("mission_active")
    if active is None:
        rows.append(row("fail", "loaded mission", "none (mission_manager running?)"))
    else:
        name, n, transformed = active[:3]
        rows.append(row("ok" if transformed else "warn", "loaded mission",
                        f"{name} · {n} waypoints" + ("" if transformed else " · waiting for GNSS datum")))
    progress = m.v.get("mission_progress")
    if progress is not None:
        # mission_control: the same line as the Mission Manager panel.
        state, text = progress
        level = {9: "fail", 8: "warn", 7: "warn"}.get(state, "ok" if 1 <= state <= 6 else "idle")
        rows.append(row(level, "mission", text or "-"))
    else:
        status = m.v.get("mission_status")
        rows.append(row("ok" if status else "idle", "mission",
                        status or "- (mission_control running?)"))
    return rows


CHECKS = {
    "bag": check_bag, "health": check_health, "gyro_bias": check_gyro_bias, "rtk": check_rtk,
    "sbl_position": check_sbl_position, "water": check_water, "dvl": check_dvl, "heading_cal": check_heading_cal,
    "sbl_heading": check_sbl_heading, "sbl_check": check_sbl_check, "ekf": check_ekf,
    "extnav": check_extnav, "nav2": check_nav2, "mission": check_mission,
}

VISIBLE_IF = {
    "pixhawk_yaw_latched": lambda m: ((m.ekf.v.get("extnav") if m.ekf is not None else None) or {})
    .get("yaw_state") == "latched",
}


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StartupManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C / SIGINT from the launch
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
