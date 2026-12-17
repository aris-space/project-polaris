"""
Read voltage, current and SOC from a Daly BMS, whichever serial protocol it speaks.

Read-only. Probe without ROS: python3 -m bms_pkg.daly_reader /dev/uart_port_3 /dev/uart_port_4
"""

import struct
import sys

from dalybms import DalyBMS

# a5_rs485 / a5_uart: classic Daly protocol, differing only in the host address.
# d2: Modbus-style protocol of newer Daly models.
PROTOCOLS = ("a5_rs485", "a5_uart", "d2")
_A5_ADDRESS = {"a5_rs485": 4, "a5_uart": 8}

_D2_REGISTERS = 62
_D2_CELLS = 32  # registers 0-31: cell voltages [mV]
_D2_VOLTAGE = 40  # [0.1 V]; followed by current [0.1 A, offset 30000] and SOC [0.1 %]


def crc16_modbus(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc.to_bytes(2, "little")


def d2_request():
    frame = struct.pack(">BBHH", 0xD2, 0x03, 0, _D2_REGISTERS)
    return frame + crc16_modbus(frame)


def parse_d2(frame):
    """Return the SOC dict, or None if the frame is invalid or implausible."""
    size = 2 * _D2_REGISTERS
    if len(frame) != size + 5 or frame[:3] != bytes([0xD2, 0x03, size]):
        return None
    if crc16_modbus(frame[:-2]) != frame[-2:]:
        return None
    regs = struct.unpack(f">{_D2_REGISTERS}H", frame[3:-2])
    voltage = regs[_D2_VOLTAGE] / 10
    # Guards against a model with another register layout.
    if abs(sum(regs[:_D2_CELLS]) / 1000 - voltage) > 1.0:
        return None
    return {
        "total_voltage": voltage,
        "current": (regs[_D2_VOLTAGE + 1] - 30000) / 10,
        "soc_percent": regs[_D2_VOLTAGE + 2] / 10,
    }


class DalyReader:
    def __init__(self, port, protocol="auto"):
        if protocol != "auto" and protocol not in PROTOCOLS:
            raise ValueError(f"protocol must be 'auto' or one of {PROTOCOLS}")
        self._candidates = PROTOCOLS if protocol == "auto" else (protocol,)
        self.active = None  # protocol of the last valid answer
        self._bms = DalyBMS(request_retries=1)
        self._bms.connect(port)

    def get_soc(self):
        """Try the last working protocol first, then the others. None if silent."""
        order = sorted(self._candidates, key=lambda p: p != self.active)
        for protocol in order:
            soc = self.read(protocol)
            if soc:
                self.active = protocol
                return soc
        return None

    def read(self, protocol):
        if protocol == "d2":
            soc = self._read_d2()
        else:
            self._bms.address = _A5_ADDRESS[protocol]
            try:
                soc = self._bms.get_soc()
            except struct.error:  # truncated answer
                soc = None
        # 0 V is never real here; it is also what a TX-RX loopback looks like.
        return soc if soc and soc["total_voltage"] > 0 else None

    def _read_d2(self):
        ser = self._bms.serial
        ser.reset_input_buffer()
        ser.write(d2_request())
        head = ser.read(3)
        if len(head) < 3:
            return None
        return parse_d2(head + ser.read(head[2] + 2))

    def close(self):
        self._bms.disconnect()


def main():
    for port in sys.argv[1:] or ["/dev/uart_port_4"]:
        try:
            reader = DalyReader(port)
        except Exception as e:
            print(f"{port}: cannot open ({e})")
            continue
        for protocol in PROTOCOLS:
            try:
                result = reader.read(protocol) or "no valid answer"
            except Exception as e:
                result = f"error: {e}"
            print(f"{port} {protocol}: {result}")
        reader.close()


if __name__ == "__main__":
    main()
