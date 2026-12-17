"""Serial (UART) driver for the second u-blox receiver (front antenna, on the UART-to-USB bridge).

The main driver ublox_dgnss talks libusb only (u-blox USB vendor ID 1546), so it never opens a tty and cannot
collide with this node; this node opens only its own `port`.

- On (re)connect: find the baud rate (target, then the fallbacks); if the receiver answers on a fallback, switch it to
  the target with CFG-VALSET (RAM) and reopen. Then configure UART1 (UBX + RTCM3 in, UBX out, NAV-PVT and
  NAV-HPPOSLLH every epoch, same measurement period as the main receiver so both epochs share the GPS time of week).
  The configuration goes to RAM only and is re-sent on every connect (a receiver power-cycle drops it).
- Publishes in its namespace (launch: /gnss2): ubx_nav_pvt, ubx_nav_hp_pos_llh, ubx_nav_sat, ubx_nav_sig (same types
  as the main driver) and fix (NavSatFix, sensor-data QoS like /fix).
- Writes the RTCM corrections of the NTRIP client (/ntrip_client/rtcm) to the port, so it gets RTK like receiver 1.
- No data for `silence_timeout_s` -> reconnect (re-detects the baud rate, re-configures).
"""

import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Header

from gnss_bringup_pkg import ubx_protocol as ubx

try:
    import serial  # python3-serial
except ImportError:  # pragma: no cover - reported at runtime
    serial = None

try:
    from rtcm_msgs.msg import Message as RtcmMessage
except ImportError:  # pragma: no cover
    RtcmMessage = None

from ublox_ubx_msgs.msg import (CarrSoln, GpsFix, PSMPVT, SatFlags, SatInfo, SigData, SigFlags, UBXNavHPPosLLH,
                                UBXNavPVT, UBXNavSat, UBXNavSig)


def default_port():
    try:
        from config_pkg.constants import Ports

        return Ports.GNSS2_PORT
    except Exception:  # noqa: BLE001
        return "/dev/uart_port_2"


def pvt_to_msg(d, header):
    m = UBXNavPVT()
    m.header = header
    for key in ("itow", "year", "month", "day", "hour", "min", "sec", "valid_date", "valid_time",
                "fully_resolved", "valid_mag", "t_acc", "nano", "gnss_fix_ok", "diff_soln", "head_veh_valid",
                "confirmed_avail", "confirmed_date", "confirmed_time", "num_sv", "lon", "lat", "height", "hmsl",
                "h_acc", "v_acc", "vel_n", "vel_e", "vel_d", "g_speed", "head_mot", "s_acc", "head_acc", "p_dop",
                "invalid_llh", "head_veh", "mag_dec", "mag_acc"):
        setattr(m, key, d[key])
    m.gps_fix = GpsFix(fix_type=d["fix_type"])
    m.psm = PSMPVT(state=d["psm"])
    m.carr_soln = CarrSoln(status=d["carr_soln"])
    return m


def hpposllh_to_msg(d, header):
    m = UBXNavHPPosLLH()
    m.header = header
    for key, val in d.items():
        setattr(m, key, val)
    return m


def nav_sat_to_msg(d, header):
    m = UBXNavSat(header=header, itow=d["itow"], version=d["version"], num_svs=d["num_svs"])
    m.sv_info = [SatInfo(gnss_id=s["gnss_id"], sv_id=s["sv_id"], cno=s["cno"], elev=s["elev"], azim=s["azim"],
                         pr_res=s["pr_res"], flags=SatFlags(**s["flags"])) for s in d["sv_info"]]
    return m


def nav_sig_to_msg(d, header):
    m = UBXNavSig(header=header, itow=d["itow"], version=d["version"], num_sigs=d["num_sigs"])
    m.sig_data = [SigData(**{k: v for k, v in s.items() if k != "sig_flags"}, sig_flags=SigFlags(**s["sig_flags"]))
                  for s in d["sig_data"]]
    return m


def fix_status(pvt):
    """NavSatStatus.status from the last NAV-PVT (same mapping as ublox_nav_sat_fix_hp does from NAV-STATUS)."""
    if pvt is None or pvt["fix_type"] not in (2, 3, 4) or not pvt["gnss_fix_ok"]:
        return NavSatStatus.STATUS_NO_FIX
    if pvt["carr_soln"] >= ubx.CARR_FLOAT:
        return NavSatStatus.STATUS_GBAS_FIX
    if pvt["diff_soln"]:
        return NavSatStatus.STATUS_SBAS_FIX
    return NavSatStatus.STATUS_FIX


class UbxSerialGnss(Node):
    def __init__(self):
        super().__init__("ubx_serial_gnss")
        self.declare_parameter("port", default_port())
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("fallback_baudrates", [38400, 9600, 230400, 460800])
        self.declare_parameter("frame_id", "gnss_link_2")
        self.declare_parameter("rtcm_topic", "/ntrip_client/rtcm")
        self.declare_parameter("configure", True)
        self.declare_parameter("meas_period_ms", 500)
        self.declare_parameter("detect_timeout_s", 2.5)
        self.declare_parameter("silence_timeout_s", 5.0)
        self.declare_parameter("reconnect_delay_s", 2.0)

        self.port = self.get_parameter("port").value
        self.baud = int(self.get_parameter("baudrate").value)
        self.fallbacks = [int(b) for b in self.get_parameter("fallback_baudrates").value if int(b) != self.baud]
        self.frame_id = self.get_parameter("frame_id").value
        self.configure = bool(self.get_parameter("configure").value)
        self.meas_period_ms = int(self.get_parameter("meas_period_ms").value)
        self.detect_timeout = float(self.get_parameter("detect_timeout_s").value)
        self.silence_timeout = float(self.get_parameter("silence_timeout_s").value)
        self.reconnect_delay = float(self.get_parameter("reconnect_delay_s").value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)  # = driver's SystemDefaultsQoS
        self.pvt_pub = self.create_publisher(UBXNavPVT, "ubx_nav_pvt", qos)
        self.hp_pub = self.create_publisher(UBXNavHPPosLLH, "ubx_nav_hp_pos_llh", qos)
        self.fix_pub = self.create_publisher(NavSatFix, "fix", qos_profile_sensor_data)
        self.sat_pub = self.create_publisher(UBXNavSat, "ubx_nav_sat", qos)
        self.sig_pub = self.create_publisher(UBXNavSig, "ubx_nav_sig", qos)
        if RtcmMessage is not None:
            self.create_subscription(RtcmMessage, self.get_parameter("rtcm_topic").value, self._on_rtcm, 10)
        else:
            self.get_logger().error("rtcm_msgs not available: receiver 2 gets NO RTK corrections")

        self._ser = None
        self._lock = threading.Lock()
        self._last_pvt = None
        self._rtcm_bytes = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        if serial is None:
            self.get_logger().fatal("python3-serial (pyserial) is not installed")
        else:
            self._thread.start()

    # ---------------------------------------------------------------- serial helpers
    def _open(self, baud):
        ser = serial.Serial(self.port, baud, timeout=0.1, exclusive=True)
        ser.reset_input_buffer()
        return ser

    def _speaks(self, ser, timeout):
        """True if valid UBX frames or NMEA sentences arrive within `timeout`."""
        parser = ubx.UbxStreamParser()
        end = time.monotonic() + timeout
        raw = bytearray()
        while time.monotonic() < end:
            data = ser.read(512)
            if not data:
                continue
            raw.extend(data)
            if parser.feed(data) or b"$G" in raw:
                return True
        return False

    def _wait_ack(self, ser, cls, msg_id, timeout=1.0):
        parser = ubx.UbxStreamParser()
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for c, i, payload in parser.feed(ser.read(512)):
                if c == ubx.CLS_ACK and ubx.parse_ack(payload) == (cls, msg_id):
                    return i == ubx.ID_ACK_ACK
        return None

    def _connect(self):
        """Open the port at the target baud rate, switching the receiver over if needed. Returns Serial or None."""
        ser = self._open(self.baud)
        if self._speaks(ser, self.detect_timeout):
            return ser
        ser.close()
        for baud in self.fallbacks:
            ser = self._open(baud)
            if not self._speaks(ser, self.detect_timeout):
                ser.close()
                continue
            self.get_logger().info(f"receiver answers at {baud} baud; switching it to {self.baud}")
            ser.write(ubx.valset([(ubx.CFG_UART1_BAUDRATE, self.baud)]))
            ser.flush()
            time.sleep(0.2)
            ser.close()
            ser = self._open(self.baud)
            if self._speaks(ser, self.detect_timeout):
                return ser
            ser.close()
            self.get_logger().warn(f"no data after switching to {self.baud} baud")
        return None

    def _send_config(self, ser):
        ser.write(ubx.valset(ubx.receiver_config(self.meas_period_ms)))
        ser.flush()
        ack = self._wait_ack(ser, ubx.CLS_CFG, ubx.ID_CFG_VALSET)
        if ack is True:
            self.get_logger().info("receiver 2 configured (UART1: UBX+RTCM3 in, PVT+HPPOSLLH out, "
                                   f"{self.meas_period_ms} ms)")
        elif ack is False:
            self.get_logger().error("receiver 2 rejected the configuration (ACK-NAK); check the key IDs")
        else:
            self.get_logger().warn("no ACK for the configuration; continuing with what the receiver sends")

    # ---------------------------------------------------------------- main loop
    def _run(self):
        while not self._stop.is_set() and rclpy.ok():
            try:
                ser = self._connect()
            except (OSError, serial.SerialException) as exc:
                self.get_logger().error(f"cannot open {self.port}: {exc}", throttle_duration_sec=30.0)
                ser = None
            if ser is None:
                self.get_logger().warn(f"no GNSS data on {self.port}; retrying", throttle_duration_sec=30.0)
                self._stop.wait(self.reconnect_delay)
                continue
            self.get_logger().info(f"receiver 2 on {self.port} at {self.baud} baud")
            try:
                if self.configure:
                    self._send_config(ser)
                with self._lock:
                    self._ser = ser
                self._read_loop(ser)
            except (OSError, serial.SerialException) as exc:
                self.get_logger().error(f"serial error on {self.port}: {exc}")
            finally:
                with self._lock:
                    self._ser = None
                try:
                    ser.close()
                except Exception:  # noqa: BLE001
                    pass
            self._stop.wait(self.reconnect_delay)

    def _read_loop(self, ser):
        parser = ubx.UbxStreamParser()
        last_data = time.monotonic()
        while not self._stop.is_set() and rclpy.ok():
            data = ser.read(1024)
            now = time.monotonic()
            if not data:
                if now - last_data > self.silence_timeout:
                    self.get_logger().warn(f"no UBX data for {self.silence_timeout:.0f} s; reconnecting")
                    return
                continue
            for cls, msg_id, payload in parser.feed(data):
                if cls != ubx.CLS_NAV:
                    continue
                try:
                    if msg_id == ubx.ID_NAV_PVT:
                        self._publish_pvt(ubx.parse_nav_pvt(payload))
                        last_data = now
                    elif msg_id == ubx.ID_NAV_HPPOSLLH:
                        self._publish_hp(ubx.parse_nav_hpposllh(payload))
                        last_data = now
                    elif msg_id == ubx.ID_NAV_SAT:
                        self.sat_pub.publish(nav_sat_to_msg(ubx.parse_nav_sat(payload), self._header()))
                    elif msg_id == ubx.ID_NAV_SIG:
                        self.sig_pub.publish(nav_sig_to_msg(ubx.parse_nav_sig(payload), self._header()))
                except ValueError as exc:
                    self.get_logger().warn(str(exc), throttle_duration_sec=10.0)

    def _header(self):
        return Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_id)

    def _publish_pvt(self, d):
        self._last_pvt = d
        self.pvt_pub.publish(pvt_to_msg(d, self._header()))

    def _publish_hp(self, d):
        header = self._header()
        self.hp_pub.publish(hpposllh_to_msg(d, header))
        fix = NavSatFix()
        fix.header = header
        fix.status.status = fix_status(self._last_pvt)
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude, fix.longitude, fix.altitude = ubx.hp_lat_lon_alt(d)
        h_m, v_m = d["h_acc"] * 1e-4, d["v_acc"] * 1e-4  # 0.1 mm -> m
        fix.position_covariance = [h_m * h_m / 2.0, 0.0, 0.0, 0.0, h_m * h_m / 2.0, 0.0, 0.0, 0.0, v_m * v_m]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix_pub.publish(fix)

    # ---------------------------------------------------------------- RTCM in
    def _on_rtcm(self, msg):
        with self._lock:
            ser = self._ser
            if ser is None:
                return
            try:
                ser.write(bytes(msg.message))
                self._rtcm_bytes += len(msg.message)
            except (OSError, serial.SerialException) as exc:
                self.get_logger().warn(f"RTCM write failed: {exc}", throttle_duration_sec=10.0)

    def destroy_node(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UbxSerialGnss()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
