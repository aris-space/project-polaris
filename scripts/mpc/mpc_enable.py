#!/usr/bin/env python3
"""
Switch the MPC path on or off on the (simulated) vehicle in one command.

  python3 scripts/mpc/mpc_enable.py on     # ALT_HOLD, arm, then /mode_control_node mpc_enabled = true
  python3 scripts/mpc/mpc_enable.py off    # mpc_enabled = false, then disarm

"on" waits until the heartbeat (/pixhawk/heartbeat) shows ALT_HOLD and armed, resending the commands
every 3 s, and gives up after 30 s. Only then is mpc_enabled set, so the actuation node starts
sending /pixhawk/manual_control. mode_control_node must be running (sim_launch.py starts it).
In ALT_HOLD ArduSub holds the depth it had when the mode was entered.
"""

import subprocess
import sys
import time

import rclpy
from mavros_msgs.msg import State
from rclpy.node import Node
from std_msgs.msg import Bool, String

TIMEOUT_S = 30.0
RESEND_S = 3.0


class Switch(Node):
    def __init__(self):
        super().__init__("mpc_enable")
        self.state = None
        self.create_subscription(State, "/pixhawk/heartbeat", lambda m: setattr(self, "state", m), 10)
        self.mode_pub = self.create_publisher(String, "/pixhawk/mode_cmd", 10)
        self.arm_pub = self.create_publisher(Bool, "/pixhawk/arm_cmd", 10)

    def wait_for(self, mode, armed):
        """Command mode / arming until the heartbeat shows them. Returns True on success."""
        deadline, last = time.monotonic() + TIMEOUT_S, -RESEND_S
        while time.monotonic() < deadline:
            s = self.state
            if s is not None and (mode is None or s.mode == mode) and s.armed == armed:
                return True
            if time.monotonic() - last >= RESEND_S:
                if mode is not None and (s is None or s.mode != mode):
                    self.mode_pub.publish(String(data=mode))
                if s is None or s.armed != armed:
                    self.arm_pub.publish(Bool(data=armed))
                last = time.monotonic()
            rclpy.spin_once(self, timeout_sec=0.1)
        s = self.state
        print(f"Timeout: heartbeat shows mode={getattr(s, 'mode', None)} armed={getattr(s, 'armed', None)}")
        return False


def set_mpc_enabled(value):
    r = subprocess.run(["ros2", "param", "set", "/mode_control_node", "mpc_enabled", value],
                       capture_output=True, text=True, timeout=20)
    print(r.stdout.strip() or r.stderr.strip())
    return r.returncode == 0


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("on", "off"):
        print(__doc__)
        sys.exit(2)
    rclpy.init()
    node = Switch()
    ok = True
    try:
        if sys.argv[1] == "on":
            print("ALT_HOLD + arm ...")
            ok = node.wait_for("ALT_HOLD", True)
            if ok:
                print("ALT_HOLD, armed. mpc_enabled = true:")
                ok = set_mpc_enabled("true")
        else:
            print("mpc_enabled = false:")
            set_mpc_enabled("false")
            print("disarm ...")
            ok = node.wait_for(None, False)
            if ok:
                print("disarmed")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
