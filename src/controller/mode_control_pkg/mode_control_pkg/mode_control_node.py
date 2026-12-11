"""
Central mode-switching node. Translates joystick safety+button combos into
mode changes and arms/disarms the Pixhawk.

Mode strings match ArduSub flight modes exactly so that /mode_control/current_mode
and /pixhawk/mode_cmd are always in sync (single source of truth):
  MANUAL    – full 6DOF manual control
  ALT_HOLD  – depth-hold; pilot controls surge/sway/yaw, Pixhawk holds depth
  STABILIZE – attitude-stabilized manual control
  GUIDED    – autonomous waypoint following (Pixhawk handles control loop)

Button layout:
  MODE safety (Triangle) + D-pad Left   → MANUAL
  MODE safety (Triangle) + D-pad Up     → ALT_HOLD
  MODE safety (Triangle) + D-pad Down   → STABILIZE
  MODE safety (Triangle) + D-pad Right  → GUIDED
  SETTING safety (Square) + D-pad Up    → Arm
  SETTING safety (Square) + D-pad Down  → Disarm
  SETTING safety (Square) + D-pad Left  → Toggle collision avoidance
  SETTING safety (Square) + D-pad Right → Reboot Pixhawk
  L3 or R3 (any time, rising edge)      → Emergency disarm + reset to MANUAL

ROS param mpc_enabled (bool, default False), mirrored on the latched topic
/mode_control/mpc_enabled. It decides who sends /pixhawk/manual_control:
  STABILIZE: False → joystick (manual_control_node),  True → full MPC
  ALT_HOLD:  False → joystick (manual_altitude_hold_control_node),
             True  → planar MPC (ArduSub still holds depth)
  MANUAL / GUIDED: unaffected.
Can be switched at any time, e.g. ros2 param set /mode_control_node mpc_enabled true

MPC engagement in one call (std_srvs/Trigger, e.g. from the Foxglove Service Call panel):
  /mode_control/mpc_start  refused (with the reason) unless /mpc/status is OK (path loaded, odometry
                           and TF fine, preview solved). Then arms if disarmed and switches to
                           ALT_HOLD unless already in it (dive and switch to ALT_HOLD first for a run
                           at depth: ALT_HOLD holds the depth it was entered at), waits for the
                           heartbeat to confirm both (resends every 2 s, gives up after 15 s), and
                           sets mpc_enabled = true.
  /mode_control/mpc_stop   mpc_enabled = false. The vehicle stays armed in its mode (ALT_HOLD holds
                           the depth), the joystick drives again.
Automatic disengagement (mpc_enabled = false, logged) while engaged:
  - disarmed, or the mode leaves ALT_HOLD / STABILIZE (joystick, emergency button, failsafe)
  - /mpc/status leaves OK: end of the path ("path finished"), odometry stale, TF lost, path gone
"""

import time

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger
from sensor_msgs.msg import Joy
from mavros_msgs.msg import State
from config_pkg.constants import JoyControlMapping, CONTROLLER_LAYOUT

MPC_MODES = ("ALT_HOLD", "STABILIZE")   # modes in which the actuation node lets the MPC drive
MPC_START_MODE = "ALT_HOLD"             # planar MPC: ArduSub holds the depth
MPC_START_TIMEOUT_S = 15.0
MPC_START_RESEND_S = 2.0
MPC_PATH_FINISHED = "path finished"     # mpc_node's /mpc/status message at the end of the path


class ModeControlNode(Node):
    def __init__(self):
        super().__init__("mode_control_node")
        self.mode = "MANUAL"  # fallback until first heartbeat arrives
        self.prev_mode = None
        self._mode_initialized = False

        # Debounce states for button presses
        self.prev_arm_button_state = False
        self.prev_disarm_button_state = False
        self.prev_emergency_button_state = False
        self.prev_collision_avoidance_button_state = False
        self.prev_reboot_button_state = False
        self.collision_avoidance_active = False

        # Latched: the mode is only published on a change, late subscribers (actuation_node) need the last one.
        self.mode_publisher = self.create_publisher(
            String, "/mode_control/current_mode",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.pixhawk_mode_publisher = self.create_publisher(String, "/pixhawk/mode_cmd", 10)
        self.arm_cmd_publisher = self.create_publisher(Bool, "/pixhawk/arm_cmd", 10)
        self.reboot_cmd_publisher = self.create_publisher(Bool, "/pixhawk/reboot_cmd", 10)
        self.collision_avoidance_checking_publisher = self.create_publisher(
            Bool, "/collision_avoidance/checking", 10
        )
        self.joy_subscriber = self.create_subscription(Joy, "/joy", self.command_callback, 10)
        self.heartbeat_subscriber = self.create_subscription(
            State, "/pixhawk/heartbeat", self._heartbeat_cb, 10
        )

        # MPC on/off. Latched (transient_local) so nodes that start later still get it.
        self.declare_parameter("mpc_enabled", False)
        self.mpc_enabled_publisher = self.create_publisher(
            Bool,
            "/mode_control/mpc_enabled",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.add_on_set_parameters_callback(self._on_params_changed)

        # MPC engagement services and watchdog (see module docstring). The services wait for the
        # heartbeat, so they run in their own reentrant group on a multi-threaded executor.
        self.hb_mode = None
        self.hb_armed = None
        self.mpc_status = None
        self.create_subscription(
            DiagnosticStatus, "/mpc/status", self._mpc_status_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        services = ReentrantCallbackGroup()
        self.create_service(Trigger, "/mode_control/mpc_start", self._mpc_start_cb, callback_group=services)
        self.create_service(Trigger, "/mode_control/mpc_stop", self._mpc_stop_cb, callback_group=services)
        self.publish_mpc_enabled(self.get_parameter("mpc_enabled").value)

        self.get_logger().info("Mode Control Node started. Waiting for Pixhawk heartbeat to sync initial mode...")

    def command_callback(self, msg):
        buttons = msg.buttons
        axes = msg.axes
        setting_on = self.setting_safety_button_pressed(msg)

        # Arm/disarm (SETTING safety held) — runs independently of the mode/emergency chain below.
        # JETSON layout shares the D-pad Down button between disarm and MODE_SPARE_2; debounce is
        # reset whenever setting safety is released so the two contexts don't bleed into each other.
        if setting_on:
            if CONTROLLER_LAYOUT == "DESKTOP":
                cur_arm = axes[JoyControlMapping.SETTING_ARM_DISARM_AXIS_IDX] == 1.0
                cur_disarm = axes[JoyControlMapping.SETTING_ARM_DISARM_AXIS_IDX] == -1.0
            else:
                cur_arm = buttons[JoyControlMapping.SETTING_ARM_BUTTON_IDX] == 1
                cur_disarm = buttons[JoyControlMapping.SETTING_DISARM_BUTTON_IDX] == 1
            if cur_arm and not self.prev_arm_button_state:
                self.publish_arm_cmd(True)
            if cur_disarm and not self.prev_disarm_button_state:
                self.publish_arm_cmd(False)
            self.prev_arm_button_state = cur_arm
            self.prev_disarm_button_state = cur_disarm
        else:
            self.prev_arm_button_state = False
            self.prev_disarm_button_state = False
            self.prev_reboot_button_state = False

        # 1. Emergency disarm: L3 or R3, rising edge → disarm and reset to MANUAL
        cur_emergency = (
            buttons[JoyControlMapping.EMERGENCY_STOP_BUTTON_IDX_LEFT] == 1
            or buttons[JoyControlMapping.EMERGENCY_STOP_BUTTON_IDX_RIGHT] == 1
        )
        if cur_emergency and not self.prev_emergency_button_state:
            self.publish_arm_cmd(False)
            self._set_mode("MANUAL")
        self.prev_emergency_button_state = cur_emergency

        # 2. Mode switching (MODE safety held, no emergency active)
        if not cur_emergency and self.mode_safety_button_pressed(msg):
            if CONTROLLER_LAYOUT == "DESKTOP":
                if axes[JoyControlMapping.MODE_MANUAL_AXES_IDX] == 1.0:
                    self._set_mode("MANUAL")
                elif axes[JoyControlMapping.MODE_ALT_HOLD_AXES_IDX] == 1.0:
                    self._set_mode("ALT_HOLD")
                elif axes[JoyControlMapping.MODE_SPARE_2_DPAD_AXES_IDX] == -1.0:
                    self._set_mode("STABILIZE")
                elif axes[JoyControlMapping.MODE_SPARE_1_DPAD_AXES_IDX] == -1.0:
                    self._set_mode("GUIDED")
            else:
                if buttons[JoyControlMapping.MODE_MANUAL_BUTTON_IDX] == 1:
                    self._set_mode("MANUAL")
                elif buttons[JoyControlMapping.MODE_ALT_HOLD_BUTTON_IDX] == 1:
                    self._set_mode("ALT_HOLD")
                elif buttons[JoyControlMapping.MODE_SPARE_2_DPAD_BUTTON_IDX] == 1:
                    self._set_mode("STABILIZE")
                elif buttons[JoyControlMapping.MODE_SPARE_1_DPAD_BUTTON_IDX] == 1:
                    self._set_mode("GUIDED")

        # 3. Settings (SETTING safety held, no emergency) — collision avoidance toggle + reboot
        elif setting_on and not cur_emergency:
            cur_ca = (
                axes[JoyControlMapping.SETTING_COLLISION_AVOIDANCE_AXIS_IDX] == 1.0
                if CONTROLLER_LAYOUT == "DESKTOP"
                else buttons[JoyControlMapping.SETTING_COLLISION_AVOIDANCE_BUTTON_IDX] == 1
            )
            if cur_ca and not self.prev_collision_avoidance_button_state:
                self.collision_avoidance_active = not self.collision_avoidance_active
                self.publish_collision_avoidance_checking(self.collision_avoidance_active)
            self.prev_collision_avoidance_button_state = cur_ca

            cur_reboot = (
                axes[JoyControlMapping.SETTING_COLLISION_AVOIDANCE_AXIS_IDX] == -1.0
                if CONTROLLER_LAYOUT == "DESKTOP"
                else buttons[JoyControlMapping.SETTING_REBOOT_BUTTON_IDX] == 1
            )
            if cur_reboot and not self.prev_reboot_button_state:
                self.publish_reboot_cmd()
            self.prev_reboot_button_state = cur_reboot

    def _heartbeat_cb(self, msg: State):
        self.hb_mode, self.hb_armed = msg.mode, msg.armed
        if self._mpc_enabled():
            if not msg.armed:
                self._mpc_disengage("vehicle disarmed", warn=True)
            elif msg.mode not in MPC_MODES:
                self._mpc_disengage(f"mode changed to {msg.mode}", warn=True)

        if not self._mode_initialized:
            self._mode_initialized = True
            self.get_logger().info(f"Mode initialized from Pixhawk heartbeat: {msg.mode}")

        if msg.mode != self.prev_mode:
            self.mode = msg.mode
            self.prev_mode = msg.mode
            mode_msg = String()
            mode_msg.data = msg.mode
            self.mode_publisher.publish(mode_msg)
            self.get_logger().info(f"Mode synced from Pixhawk heartbeat: {msg.mode}")

    def _set_mode(self, mode: str):
        """Publish mode to /mode_control/current_mode and /pixhawk/mode_cmd together."""
        if mode == self.prev_mode:
            return
        self.mode = mode
        self.prev_mode = mode
        mode_msg = String()
        mode_msg.data = mode
        self.mode_publisher.publish(mode_msg)
        self.pixhawk_mode_publisher.publish(mode_msg)
        self.get_logger().info(f"Mode → {mode}")

    def _on_params_changed(self, params):
        for p in params:
            if p.name == "mpc_enabled":
                if not isinstance(p.value, bool):
                    return SetParametersResult(
                        successful=False, reason="mpc_enabled must be true or false"
                    )
                self.publish_mpc_enabled(p.value)
        return SetParametersResult(successful=True)

    def publish_mpc_enabled(self, enabled: bool):
        msg = Bool()
        msg.data = enabled
        self.mpc_enabled_publisher.publish(msg)
        self.get_logger().info(f"MPC {'enabled' if enabled else 'disabled'}")

    # --- MPC engagement ------------------------------------------------------------------------

    def _mpc_enabled(self) -> bool:
        return bool(self.get_parameter("mpc_enabled").value)

    def _mpc_ready(self):
        """(ready, reason) from mpc_node's /mpc/status."""
        s = self.mpc_status
        if s is None:
            return False, "no /mpc/status (is mpc_node running?)"
        return s.level == DiagnosticStatus.OK, s.message

    def _mpc_disengage(self, reason: str, warn: bool = False):
        self.set_parameters([Parameter("mpc_enabled", Parameter.Type.BOOL, False)])
        if warn:                                  # (rclpy: one severity per log call site)
            self.get_logger().warning(f"MPC disengaged: {reason}")
        else:
            self.get_logger().info(f"MPC disengaged: {reason}")

    def _mpc_status_cb(self, msg: DiagnosticStatus):
        self.mpc_status = msg
        if self._mpc_enabled() and msg.level != DiagnosticStatus.OK:
            finished = msg.message == MPC_PATH_FINISHED
            self._mpc_disengage(
                "end of path reached" if finished else f"MPC not ready ({msg.message})", warn=not finished
            )

    def _mpc_start_cb(self, request, response):
        def reply(success, message):
            response.success, response.message = success, message
            if success:
                self.get_logger().info(f"mpc_start: {message}")
            else:
                self.get_logger().warning(f"mpc_start: {message}")
            return response

        if self._mpc_enabled():
            return reply(True, "MPC already engaged")
        ready, reason = self._mpc_ready()
        if not ready:
            return reply(False, f"MPC not ready: {reason}")
        if self.hb_mode is None:
            return reply(False, "no Pixhawk heartbeat")

        deadline, last = time.monotonic() + MPC_START_TIMEOUT_S, float("-inf")
        while not (self.hb_armed and self.hb_mode == MPC_START_MODE):
            now = time.monotonic()
            if now > deadline:
                return reply(False, f"timeout after {MPC_START_TIMEOUT_S:.0f} s: heartbeat shows "
                                    f"mode {self.hb_mode}, armed {self.hb_armed}")
            if now - last >= MPC_START_RESEND_S:
                if self.hb_mode != MPC_START_MODE:
                    self.pixhawk_mode_publisher.publish(String(data=MPC_START_MODE))
                if not self.hb_armed:
                    self.publish_arm_cmd(True)
                last = now
            time.sleep(0.05)

        ready, reason = self._mpc_ready()             # may have changed while arming
        if not ready:
            return reply(False, f"armed and in {MPC_START_MODE}, but MPC not ready: {reason}")
        self.set_parameters([Parameter("mpc_enabled", Parameter.Type.BOOL, True)])
        return reply(True, f"MPC engaged (armed, {MPC_START_MODE})")

    def _mpc_stop_cb(self, request, response):
        if not self._mpc_enabled():
            response.success, response.message = True, "MPC was not engaged"
        else:
            self._mpc_disengage("mpc_stop called")
            response.success = True
            response.message = f"MPC disengaged, vehicle stays armed in {self.hb_mode}"
        return response

    def publish_arm_cmd(self, arm: bool):
        msg = Bool()
        msg.data = arm
        self.arm_cmd_publisher.publish(msg)
        self.get_logger().info(f"{'Arm' if arm else 'Disarm'} command sent")

    def publish_reboot_cmd(self):
        msg = Bool()
        msg.data = True
        self.reboot_cmd_publisher.publish(msg)
        self.get_logger().info("Reboot command sent to Pixhawk")

    def publish_collision_avoidance_checking(self, active: bool):
        msg = Bool()
        msg.data = active
        self.collision_avoidance_checking_publisher.publish(msg)
        self.get_logger().info(f"Collision avoidance: {'enabled' if active else 'disabled'}")

    def mode_safety_button_pressed(self, msg):
        return msg.buttons[JoyControlMapping.MODE_SAFETY_BUTTON_IDX] == 1

    def setting_safety_button_pressed(self, msg):
        return msg.buttons[JoyControlMapping.SETTING_SAFETY_BUTTON_IDX] == 1


def main(args=None):
    rclpy.init(args=args)
    node = ModeControlNode()
    executor = MultiThreadedExecutor()   # mpc_start waits for the heartbeat while it is processed
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
