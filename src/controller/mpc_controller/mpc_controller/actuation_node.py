"""
Actuation node: desired wrench (FLU) -> /pixhawk/manual_control (ArduSub FRD).

Event-driven: every new wrench gives one manual_control message. ArduSub holds the last command
until the next one, so nothing is repeated on a timer.

Sources (one wrench topic per MPC, latest value kept per source):
  - planar:   mpc/planar/wrench (geometry_msgs/WrenchStamped, base_link FLU): force.x, force.y, torque.z.
  - vertical: not yet. Until then its axes (heave, roll, pitch) are neutral: in ALT_HOLD, ArduSub
              holds depth. Later: its own topic, and each message from either source combines the
              latest value of both.

Watchdog: a source silent for longer than its timeout is stale, and its axes go neutral. The planar
timeout is planar_timeout_periods MPC periods, with the period dt read from mpc.yaml (so it follows
the MPC rate: 3 periods = 0.6 s at dt 0.2, 0.3 s at dt 0.1). When a source goes stale, the combined message is sent neutral_repeats times (one per watchdog tick), since
ArduSub would otherwise keep the last thrust until its own pilot-input failsafe.

Also subscribes:
  - battery/state (sensor_msgs/BatteryState): voltage for the thrust table.
  - /mode_control/current_mode, /mode_control/mpc_enabled: manual_control is only sent while
    mpc_enabled is on and the mode is ALT_HOLD or STABILIZE (otherwise the joystick nodes send it).

Publishes:
  - /pixhawk/manual_control (std_msgs/Int16MultiArray), see above.
  - mpc/actuation/debug (std_msgs/Float64MultiArray), with every command, also while not allowed
    to send: [force MOT_1..6 (N), PWM MOT_1..6 (us), battery voltage used (V)].

Axes ArduSub (custom firmware) passes straight to the mixer, per mode:
  - ALT_HOLD:  surge, sway, yaw (yaw needs AHLD_MANYW = 1). Planar MPC; ArduSub holds depth.
  - STABILIZE: surge, sway, heave, yaw, pitch (SBZ_MAN_YAW / SBZ_MAN_PITCH, feature/mpc_stabilize);
               roll stays with ArduSub's stabilization. So the vertical MPC's allocation must give
               zero roll (MOT_3 and MOT_4 equal) and the roll axis is always sent as 0.
Without these flags yaw (and pitch) are targets for ArduSub's attitude controller, not thrust.

Test without the MPC (publish faster than once per planar timeout, else it goes neutral between messages):
  ros2 topic pub -r 10 /mpc/planar/wrench geometry_msgs/msg/WrenchStamped "{wrench: {force: {x: 10.0}}}"
"""

from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float64MultiArray, Int16MultiArray, String

from mpc_controller.actuation import PWM_NEUTRAL, Actuation, load_thrusters_config

NEUTRAL = [0, 0, 500, 0, 0, 0]
MPC_MODES = ("ALT_HOLD", "STABILIZE")


class Source:
    """Latest wrench of one MPC and its watchdog state."""

    def __init__(self, timeout):
        self.timeout = timeout    # s
        self.tau = None           # latest wrench, FLU
        self.time = None          # receive time
        self.stale = True         # no value yet counts as stale


class ActuationNode(Node):
    def __init__(self):
        super().__init__("actuation_node")

        share = Path(get_package_share_directory("mpc_controller")) / "config"
        self.declare_parameter("thrusters_config", str(share / "thrusters.yaml"))
        self.declare_parameter("mpc_config", str(share / "mpc.yaml"))   # for the MPC period dt
        self.declare_parameter("planar_timeout_periods", 3.0)  # missed MPC solves before neutral
        self.declare_parameter("watchdog_rate", 20.0)      # Hz
        self.declare_parameter("neutral_repeats", 3)       # neutral messages when a source goes stale
        self.declare_parameter("battery_timeout", 5.0)     # s, older battery state -> fallback
        self.declare_parameter("fallback_voltage", 22.2)   # V, 6S nominal

        self.actuation = Actuation(load_thrusters_config(self._param("thrusters_config")), share / "thrusters")
        if not self.actuation.ready:
            self.get_logger().error("Actuation not configured, sending neutral only. Missing: "
                                    + ", ".join(self.actuation.missing))

        self.battery_timeout = self._param("battery_timeout")
        self.fallback_voltage = self._param("fallback_voltage")
        self.neutral_repeats = self._param("neutral_repeats")

        with open(self._param("mpc_config")) as f:              # plain yaml: no solver import here
            dt = yaml.safe_load(f)["horizon"]["dt"]
        planar_timeout = self._param("planar_timeout_periods") * dt
        self.sources = {"planar": Source(planar_timeout)}
        self.repeats_left = 0
        self.battery = None
        self.mode = ""
        self.mpc_enabled = False
        self._warned_battery = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(WrenchStamped, "mpc/planar/wrench", self.planar_cb, 10)
        self.create_subscription(BatteryState, "battery/state", self.battery_cb, 10)
        self.create_subscription(String, "/mode_control/current_mode", self.mode_cb, latched)
        self.create_subscription(Bool, "/mode_control/mpc_enabled", self.mpc_enabled_cb, latched)

        self.manual_control_pub = self.create_publisher(Int16MultiArray, "/pixhawk/manual_control", 10)
        self.debug_pub = self.create_publisher(Float64MultiArray, "mpc/actuation/debug", 10)
        self.create_timer(1.0 / self._param("watchdog_rate"), self.watchdog_cb)

        self.get_logger().info(f"Actuation node started, planar timeout {planar_timeout:.2f} s "
                               f"({self._param('planar_timeout_periods'):g} MPC periods of {dt} s)")

    def _param(self, name):
        return self.get_parameter(name).value

    # --- Callbacks ---------------------------------------------------------------------------

    def planar_cb(self, msg):
        w = msg.wrench
        self._update("planar", [w.force.x, w.force.y, w.torque.z])

    def battery_cb(self, msg):
        self.battery = msg

    def mode_cb(self, msg):
        self.mode = msg.data

    def mpc_enabled_cb(self, msg):
        self.mpc_enabled = msg.data

    def watchdog_cb(self):
        now = self.get_clock().now()
        for name, s in self.sources.items():
            if not s.stale and (now - s.time).nanoseconds / 1e9 > s.timeout:
                s.stale = True
                self.repeats_left = self.neutral_repeats
                self.get_logger().warn(f"No {name} wrench for {s.timeout} s, its axes go neutral")
        if self.repeats_left > 0:
            self.repeats_left -= 1
            self.send()

    # --- Command -----------------------------------------------------------------------------

    def _update(self, name, tau):
        s = self.sources[name]
        s.tau, s.time, s.stale = tau, self.get_clock().now(), False
        self.send()

    def voltage(self):
        """Battery voltage, or the fallback if there is none or it is older than battery_timeout.
        The BMS republishes its last valid reading with the original stamp, so the age shows staleness."""
        if self.battery is not None:
            age = (self.get_clock().now() - Time.from_msg(self.battery.header.stamp)).nanoseconds / 1e9
            if age <= self.battery_timeout:
                self._warned_battery = False
                return float(self.battery.voltage)
        if not self._warned_battery:
            self.get_logger().warn(f"No current battery state, using {self.fallback_voltage} V")
            self._warned_battery = True
        return self.fallback_voltage

    def send(self):
        """Combine the latest wrench of every fresh source into one manual_control message.
        Stale sources contribute neutral. Debug is published even when not allowed to send."""
        values = NEUTRAL
        voltage = self.voltage()
        forces = {m: 0.0 for m in self.actuation.motors}
        pwm = {m: float(PWM_NEUTRAL) for m in self.actuation.motors}

        planar = self.sources["planar"]
        if self.actuation.ready and not planar.stale:
            values, details = self.actuation.command(planar.tau, voltage)
            forces.update(details["forces"])
            pwm = details["pwm"]
        # Vertical source: its motors stay neutral (PWM 1500) until a vertical MPC exists.

        debug = Float64MultiArray()
        debug.data = ([float(forces[m]) for m in self.actuation.motors]
                      + [float(pwm[m]) for m in self.actuation.motors] + [voltage])
        self.debug_pub.publish(debug)

        if self.mpc_enabled and self.mode in MPC_MODES:
            msg = Int16MultiArray()
            msg.data = list(values)
            self.manual_control_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ActuationNode()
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
