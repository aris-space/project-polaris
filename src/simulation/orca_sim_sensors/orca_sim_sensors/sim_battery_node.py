"""Synthetic BMS: a 6S pack that discharges at a constant rate, on the vehicle's battery/state.

Stands in for bms_pkg/bms_node in the sim, so the actuation chain (thrust table per battery
voltage, MPC force limits) sees a falling voltage as on the vehicle. Same topic and fields as the
real node: sensor_msgs/BatteryState on battery/state at 1 Hz, voltage at the BMS resolution of
0.1 V, percentage, present = True.

The voltage falls linearly in (sim) time from start_voltage to cutoff_voltage and then stays
there. The real discharge curve is not linear and depends on the thrust; this is only meant to
move the voltage through the thrust table's range during a run.

Default rate: 0.1 V every 3 min (0.0333 V/min), i.e. full (25.2 V) to cutoff (21.0 V) in about
2 h 6 min. That is an assumed mission endurance, not a measurement of the Polaris pack. To run
through the whole range quickly, raise drain_v_per_min (e.g. 0.5: 0.1 V every 12 s).

Parameters:
  start_voltage    V      25.2   full 6S (4.2 V/cell)
  cutoff_voltage   V      21.0   undervoltage cutoff (3.5 V/cell), as in bms_node
  drain_v_per_min  V/min  0.0333
  resolution       V      0.1    rounding of the published voltage (the BMS reports 0.1 V)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState


class SimBatteryNode(Node):
    def __init__(self):
        super().__init__('sim_battery_node')
        self.declare_parameter('start_voltage', 25.2)
        self.declare_parameter('cutoff_voltage', 21.0)
        self.declare_parameter('drain_v_per_min', 0.1 / 3.0)
        self.declare_parameter('resolution', 0.1)
        self.pub = self.create_publisher(BatteryState, 'battery/state', 10)
        self.t0 = None                                     # first tick (sim time starts with /clock)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(
            f"Simulated battery: {self._p('start_voltage')} V -> {self._p('cutoff_voltage')} V "
            f"at {self._p('drain_v_per_min'):.4f} V/min")

    def _p(self, name):
        return float(self.get_parameter(name).value)

    def tick(self):
        now = self.get_clock().now()
        if self.t0 is None:
            self.t0 = now
        minutes = (now - self.t0).nanoseconds / 60e9
        v_full, v_cut = self._p('start_voltage'), self._p('cutoff_voltage')
        v = max(v_cut, v_full - self._p('drain_v_per_min') * minutes)
        res = self._p('resolution')
        v = round(round(v / res) * res, 3)                 # BMS resolution

        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.voltage = v
        msg.current = float('nan')                         # not simulated
        msg.percentage = (v - v_cut) / (v_full - v_cut) if v_full > v_cut else 0.0
        msg.present = True
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimBatteryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
