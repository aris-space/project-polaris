import os
import pty
import struct
import threading
import tty

from bms_pkg.daly_reader import crc16_modbus, d2_request, DalyReader
import pytest


def d2_reply():
    regs = [0] * 62
    regs[:6] = [3800] * 6
    regs[40:43] = [228, 29950, 755]
    frame = bytes([0xD2, 3, 124]) + struct.pack(">62H", *regs)
    return frame + crc16_modbus(frame)


def a5_reply():
    frame = bytes([0xA5, 1, 0x90, 8]) + struct.pack(">4H", 228, 0, 29950, 755)
    return frame + bytes([sum(frame) & 255])


def fake_bms(answer):
    master, slave = pty.openpty()
    tty.setraw(slave)

    def run():
        while True:
            try:
                reply = answer(os.read(master, 64))
                if reply:
                    os.write(master, reply)
            except OSError:
                return

    threading.Thread(target=run, daemon=True).start()
    return os.ttyname(slave)


@pytest.mark.parametrize("protocol, prefix, reply", [
    ("a5_rs485", bytes([0xA5, 0x40, 0x90]), a5_reply()),
    ("a5_uart", bytes([0xA5, 0x80, 0x90]), a5_reply()),
    ("d2", d2_request(), d2_reply()),
])
def test_auto_detect(protocol, prefix, reply):
    reader = DalyReader(fake_bms(lambda m: reply if m.startswith(prefix) else None))
    assert reader.get_soc() == {
        "total_voltage": 22.8, "current": -5.0, "soc_percent": 75.5}
    assert reader.active == protocol


@pytest.mark.parametrize("answer", [
    lambda m: None,  # silent
    lambda m: m,  # TX-RX loopback
    lambda m: d2_reply()[:-1] + b"\x00",  # bad CRC
])
def test_no_valid_answer(answer):
    assert DalyReader(fake_bms(answer)).get_soc() is None
