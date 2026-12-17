import rclpy
from rclpy.node import Node
from dalybms import DalyBMS
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue, DiagnosticArray
from rcl_interfaces.msg import SetParametersResult


DEFAULT_THRESHOLDS = {
    "battery_warn_current": -20.0,
    "battery_error_current": -30.0,
    # 6S pack, undervoltage cutoff at 21 V (3.5 V/cell)
    "battery_warn_voltage": 22.0,
    "battery_error_voltage": 21.5,
    "battery_warn_soc": 40.0,
    "battery_error_soc": 20.0,
}


class BMSNode(Node):
    def __init__(self):
        super().__init__("bms_node")

        for name, default in DEFAULT_THRESHOLDS.items():
            self.declare_parameter(name, default)
            setattr(self, name, float(self.get_parameter(name).value))

        self.add_on_set_parameters_callback(self._on_param_change)

        # Daly BMS over RS485 (USB adapter). Address 4 = RS485/USB, 8 = UART/Bluetooth.
        # For now the BMS uses the Keller sensor's RS485 adapter (FT232R A50285BI -> /dev/keller).
        self.declare_parameter("port", "/dev/keller")
        self.declare_parameter("address", 4)
        self.port = str(self.get_parameter("port").value)
        self.bms = DalyBMS(address=int(self.get_parameter("address").value))
        self.bms.connect(self.port)
        self.get_logger().info(f"BMS node: serial port {self.port} opened (the BMS itself may still be silent)")
        self._silent_count = 0

        self.diagnostic_publisher = self.create_publisher(
            DiagnosticArray, "diagnostics", 10
        )
        self.timer = self.create_timer(1.0, self.timer_callback)

    def _on_param_change(self, params):
        for p in params:
            if p.name in DEFAULT_THRESHOLDS:
                if not isinstance(p.value, (int, float)):
                    return SetParametersResult(
                        successful=False, reason=f"{p.name} must be numeric"
                    )
                setattr(self, p.name, float(p.value))
        return SetParametersResult(successful=True)

    def timer_callback(self):

        try:
            soc = self.bms.get_soc()
        except Exception as e:
            self.get_logger().error(f"BMS read failed: {e}")
            soc = None

        if not soc or "total_voltage" not in soc:
            # No answer: say so instead of publishing 0 V / 0 A / 0 % (looks like a real reading).
            self._silent_count += 1
            if self._silent_count in (1, 10) or self._silent_count % 60 == 0:
                self.get_logger().error(
                    f"No answer from the BMS on {self.port} ({self._silent_count} reads)")
            diag_msg = DiagnosticArray()
            diag_msg.header.stamp = self.get_clock().now().to_msg()
            for name in ("Battery: Current", "Battery: Voltage", "Battery: Percentage"):
                st = DiagnosticStatus()
                st.name = name
                st.level = DiagnosticStatus.ERROR
                st.message = f"no answer from BMS on {self.port}"
                st.values = [KeyValue(key="bms_answer", value="none"), KeyValue(key="port", value=self.port)]
                diag_msg.status.append(st)
            self.diagnostic_publisher.publish(diag_msg)
            return
        if self._silent_count:
            self.get_logger().info(f"BMS answers again on {self.port} after {self._silent_count} silent reads")
            self._silent_count = 0
        if self._silent_count:
            self.get_logger().info(f"BMS answers again on {self.port} after {self._silent_count} silent reads")
            self._silent_count = 0

        voltage = float(soc.get("total_voltage", 0.0))
        current = float(soc.get("current", 0.0))
        soc_pct = float(soc.get("soc_percent", 0.0))

        diag_msg = DiagnosticArray()
        diag_msg.header.stamp = self.get_clock().now().to_msg()

        # Battery current
        status_current = DiagnosticStatus()
        status_current.name = "Battery: Current"
        status_current.level = DiagnosticStatus.OK
        status_current.message = f"{current:.2f}A"
        status_current.values = [KeyValue(key="current_A", value=f"{current:.2f}")]
        diag_msg.status.append(status_current)

        if current < self.battery_error_current:
            status_current.level = DiagnosticStatus.ERROR
            status_current.message = (
                f"Current draw is critically high (current: {current:.2f}A)"
            )
        elif current < self.battery_warn_current:
            status_current.level = DiagnosticStatus.WARN
            status_current.message = f"Current draw is high (current: {current:.2f}A)"
        else:
            status_current.level = DiagnosticStatus.OK
            status_current.message = f"{current:.2f}A"

        # Battery voltage
        status_voltage = DiagnosticStatus()
        status_voltage.name = "Battery: Voltage"
        status_voltage.level = DiagnosticStatus.OK
        status_voltage.message = f"{voltage:.2f}V"
        status_voltage.values = [KeyValue(key="voltage", value=f"{voltage:.2f}V")]

        if voltage < self.battery_error_voltage:
            status_voltage.level = DiagnosticStatus.ERROR
            status_voltage.message = (
                f"Voltage is critically low (voltage: {voltage:.2f}V)"
            )
        elif voltage < self.battery_warn_voltage:
            status_voltage.level = DiagnosticStatus.WARN
            status_voltage.message = (
                f"Voltage is close to minimum (voltage: {voltage:.2f}V)"
            )
        else:
            status_voltage.level = DiagnosticStatus.OK
            status_voltage.message = f"{voltage:.2f}V"

        diag_msg.status.append(status_voltage)

        status_pct = DiagnosticStatus()
        status_pct.name = "Battery: Percentage"
        status_pct.level = DiagnosticStatus.OK
        status_pct.message = f"{soc_pct:.2f}%"
        status_pct.values = [KeyValue(key="soc_percent", value=f"{soc_pct:.2f}%")]

        if soc_pct < self.battery_error_soc:
            status_pct.level = DiagnosticStatus.ERROR
            status_pct.message = (
                f"State of Charge is critically low (soc_pct: {soc_pct:.2f}%)"
            )
        elif soc_pct < self.battery_warn_soc:
            status_pct.level = DiagnosticStatus.WARN
            status_pct.message = f"State of Charge is low (soc_pct: {soc_pct:.2f}%)"
        else:
            status_pct.level = DiagnosticStatus.OK
            status_pct.message = f"{soc_pct:.2f}%"

        diag_msg.status.append(status_pct)

        self.diagnostic_publisher.publish(diag_msg)


def main(args=None):
    rclpy.init(args=args)
    node = BMSNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
