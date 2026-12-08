"""
water_sound_speed — ONE sound speed for the DVL and the SBL correction (Gleb 2026-12-04).

Modes (parameter ``mode``, set from the start-up panel step 5):
  typed  (default) - the operator types the water temperature measured with the reference sensor (±0.5 °C)
                     into ``typed_temperature_c``; nothing is published / written until a value is set.
  keller           - the Keller 26X temperature, ONLY from samples taken after the vehicle has been below
                     ``in_water_depth_m`` for ``in_water_settle_s`` (the Keller reads the housing: warm at the
                     surface, minutes of lag), moving mean over ``keller_filter_s``, + ``keller_offset_c``.
                     Out of the water the last in-water value is held; before the first one there is no value.

c = Marczak (1997) fresh water. Outputs:
  /sensors/water/speed_of_sound_m_s  Float64, latched — read by sbl_position_filter and sbl_corrected_fix
  /sensors/water/state               String (JSON) — start-up panel; includes a temperature-vs-depth table of the
                                     settled Keller samples (logged for later analysis, not used for c)
DVL: every ``dvl_check_period_s`` the DVL's value is read back with ``dvl_get_config_service`` (/sensors/get_config:
the driver names its services relative to its NAMESPACE, like its topics /sensors/dvl/*); if it differs from
round(c) by more than ``dvl_tolerance_mps`` the driver parameter ``speed_of_sound`` is set (the driver sends it to
the DVL at once). This also repairs a driver restart (the driver writes its own parameter at configure).
No depth / path averaging (decided 2026-12-04: the Keller lag would show up as fake layers).
"""
from __future__ import annotations

import json
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Temperature
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from water_properties_pkg.water_math import (
    DepthProfile, InWaterGate, MovingMean, dvl_needs_write, parse_dvl_sound_speed, parse_mode,
    parse_typed_temperature, sound_speed_fresh_water,
)


class WaterSoundSpeed(Node):
    def __init__(self) -> None:
        super().__init__("water_sound_speed")
        P = self.declare_parameter
        P("mode", "typed")                     # typed | keller (string: the panel sets strings)
        # "" = not set; dynamic typing: `ros2 param set ... typed_temperature_c 4.2` (double) and the panel (string)
        P("typed_temperature_c", "", ParameterDescriptor(dynamic_typing=True))
        P("keller_offset_c", 0.0)              # Keller absolute offset (calibration against the reference sensor)
        P("in_water_depth_m", 0.5)
        P("in_water_settle_s", 60.0)
        P("keller_filter_s", 30.0)
        P("temperature_topic", "/sensors/keller26x/water_temperature_degc")
        P("depth_topic", "/sensors/pressure/pose_enu")
        P("sos_topic", "/sensors/water/speed_of_sound_m_s")
        P("state_topic", "/sensors/water/state")
        P("write_dvl", True)
        P("dvl_node", "/sensors/dvl_a50")  # node name -> parameter service <dvl_node>/set_parameters
        P("dvl_get_config_service", "/sensors/get_config")  # driver service, relative to its namespace
        P("dvl_tolerance_mps", 1.0)
        P("dvl_check_period_s", 10.0)
        P("profile_bin_m", 0.25)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.mode = parse_mode(g("mode"))
        self.typed_t: Optional[float] = parse_typed_temperature(g("typed_temperature_c"))
        self.keller_offset = float(g("keller_offset_c"))
        self.gate = InWaterGate(float(g("in_water_depth_m")), float(g("in_water_settle_s")))
        self.filter = MovingMean(float(g("keller_filter_s")))
        self.profile = DepthProfile(float(g("profile_bin_m")))
        self.write_dvl = bool(g("write_dvl"))
        self.dvl_node = str(g("dvl_node")).rstrip("/")
        self.dvl_tol = float(g("dvl_tolerance_mps"))
        self.keller_raw: Optional[float] = None
        self.keller_held: Optional[float] = None   # last settled, filtered Keller temperature (+ offset)
        self.published_c: Optional[float] = None
        self.dvl_c: Optional[float] = None
        self.dvl_status = "not checked yet"
        self.dvl_last_write: Optional[float] = None
        self._dvl_busy = False
        self._unchanged_after_write = 0   # read-backs after a write that still show the old value
        self._written_value: Optional[int] = None

        self.add_on_set_parameters_callback(self._on_params)
        self.create_subscription(Temperature, str(g("temperature_topic")), self._on_temp, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, str(g("depth_topic")), self._on_depth,
                                 qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_c = self.create_publisher(Float64, str(g("sos_topic")), latched)
        self.pub_state = self.create_publisher(String, str(g("state_topic")), latched)
        self.get_config_name = str(g("dvl_get_config_service"))
        self.cli_get = self.create_client(Trigger, self.get_config_name)
        self.cli_set = self.create_client(SetParameters, self.dvl_node + "/set_parameters")
        self.create_timer(1.0, self._tick)
        self.create_timer(float(g("dvl_check_period_s")), self._check_dvl)
        self.get_logger().info(
            f"water_sound_speed: mode={self.mode}, typed={self.typed_t}, keller offset {self.keller_offset:+.2f} °C, "
            f"in water >= {self.gate.depth_m} m for {self.gate.settle_s:.0f} s, DVL write={self.write_dvl}")

    # ------------------------------------------------------------------ parameters (panel)
    def _on_params(self, params) -> SetParametersResult:
        new_mode, new_typed, new_offset = self.mode, self.typed_t, self.keller_offset
        try:
            for p in params:
                if p.name == "mode":
                    new_mode = parse_mode(p.value)
                elif p.name == "typed_temperature_c":
                    new_typed = parse_typed_temperature(p.value)
                elif p.name == "keller_offset_c":
                    new_offset = float(p.value)
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        # (rclpy calls this once per parameter, so "typed" may arrive before its temperature: no check here)
        changed = (new_mode, new_typed, new_offset) != (self.mode, self.typed_t, self.keller_offset)
        self.mode, self.typed_t, self.keller_offset = new_mode, new_typed, new_offset
        if changed:
            self.get_logger().info(f"mode={self.mode}, typed={self.typed_t}, keller offset {self.keller_offset:+.2f}")
            self.dvl_status = "value changed, checking"
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ inputs
    def _now(self) -> float:
        return time.time()

    def _on_depth(self, m: PoseWithCovarianceStamped) -> None:
        self.gate.update(self._now(), -float(m.pose.pose.position.z))

    def _on_temp(self, m: Temperature) -> None:
        t = self._now()
        self.keller_raw = float(m.temperature)
        if self.gate.settled(t):
            self.filter.add(t, self.keller_raw)
            mean = self.filter.mean()
            if mean is not None:
                self.keller_held = mean
                if self.gate.depth is not None:
                    self.profile.add(self.gate.depth, mean)

    # ------------------------------------------------------------------ value
    def _temperature(self):
        """(temperature used, source text) or (None, reason)."""
        if self.mode == "typed":
            if self.typed_t is None:
                return None, "typed mode: no temperature typed yet"
            return self.typed_t, "typed"
        if self.keller_held is None:
            if self.typed_t is not None:
                return self.typed_t, "typed (until the Keller has settled in the water)"
            return None, "keller mode: waiting for water (settled in-water samples)"
        src = "keller" if self.gate.settled(self._now()) else "keller (held: last in-water value)"
        return self.keller_held + self.keller_offset, src

    def _tick(self) -> None:
        temp, source = self._temperature()
        c = sound_speed_fresh_water(temp) if temp is not None else None
        if c is not None and (self.published_c is None or abs(c - self.published_c) > 0.05):
            self.pub_c.publish(Float64(data=float(c)))
            self.published_c = c
        now = self._now()
        state = {
            "t": now, "mode": self.mode, "source": source,
            "temperature_c": None if temp is None else round(temp, 3),
            "sound_speed_m_s": None if c is None else round(c, 2),
            "published_m_s": None if self.published_c is None else round(self.published_c, 2),
            "typed_temperature_c": self.typed_t,
            "keller_raw_c": self.keller_raw, "keller_filtered_c": self.keller_held,
            "keller_offset_c": self.keller_offset,
            "depth_m": self.gate.depth, "in_water": self.gate.in_water(),
            "in_water_for_s": round(self.gate.settled_for(now), 1), "settle_s": self.gate.settle_s,
            "dvl_speed_of_sound": self.dvl_c, "dvl_status": self.dvl_status,
            "dvl_last_write": self.dvl_last_write,
            "profile": self.profile.table(),
        }
        self.pub_state.publish(String(data=json.dumps(state)))

    # ------------------------------------------------------------------ DVL
    def _check_dvl(self) -> None:
        if not self.write_dvl or self._dvl_busy:
            return
        if not self.cli_get.service_is_ready():
            self.dvl_c = None
            if self._blind_write(f"no {self.get_config_name}"):
                return
            self.dvl_status = f"no {self.get_config_name} (DVL driver not running / not activated)"
            return
        self._dvl_busy = True
        fut = self.cli_get.call_async(Trigger.Request())
        fut.add_done_callback(self._on_get_config)

    def _on_get_config(self, fut) -> None:
        try:
            res = fut.result()
            self.dvl_c = parse_dvl_sound_speed(res.message) if res.success else None
            if self.dvl_c is None:
                self._dvl_busy = False
                if self._blind_write("get_config not answering"):
                    return
                self.dvl_status = f"get_config failed: {res.message[:120]}"
                return
            target = self.published_c
            if target is None:
                self.dvl_status = "DVL read, no water value yet"
            elif dvl_needs_write(self.dvl_c, target, self.dvl_tol):
                if self._written_value != int(round(target)):
                    self._unchanged_after_write = 0           # new value: try writing again
                else:
                    self._unchanged_after_write += 1
                if self._unchanged_after_write >= 2:
                    # the driver accepted the parameter but the DVL did not change: driver without the runtime
                    # speed_of_sound callback (submodule not updated) -> stop rewriting, say so
                    self.dvl_status = (f"DVL unchanged ({self.dvl_c:.0f} m/s) after writing {self._written_value}: "
                                       "driver without runtime speed_of_sound (old dvl_a50 submodule?)")
                else:
                    self._write_dvl(int(round(target)))
                    return
            else:
                self.dvl_status = "ok"
                self._unchanged_after_write = 0
        except Exception as exc:  # noqa: BLE001
            self.dvl_status = f"get_config error: {exc}"
        self._dvl_busy = False

    def _blind_write(self, why: str) -> bool:
        """get_config unusable (old driver sent its commands as a JSON array -> never answered): write without
        read-back, once per new value. True if a write was started or the value is already written."""
        target = self.published_c
        if target is None or not self.cli_set.service_is_ready():
            return False
        value = int(round(target))
        # No read-back -> re-write every 60 s, so a driver restart (back to 1500) is covered within a minute.
        if self._written_value == value and self.dvl_last_write and self._now() - self.dvl_last_write < 60.0:
            self.dvl_status = f"written {value} m/s (unverified: {why})"
            return True
        self._dvl_busy = True
        self._write_dvl(value, unverified=why)
        return True

    def _write_dvl(self, value: int, unverified: str = "") -> None:
        if not self.cli_set.service_is_ready():
            self.dvl_status = f"no {self.dvl_node}/set_parameters"
            self._dvl_busy = False
            return
        req = SetParameters.Request()
        req.parameters = [ParameterMsg(name="speed_of_sound",
                                       value=ParameterValue(type=ParameterType.PARAMETER_INTEGER,
                                                            integer_value=value))]
        self.dvl_status = f"writing {value} m/s (DVL had {self.dvl_c})"
        self.get_logger().info(f"DVL speed_of_sound {self.dvl_c} -> {value} m/s")

        def done(f):
            try:
                r = f.result().results[0]
                if r.successful:
                    if self._written_value != value:
                        self._unchanged_after_write = 0
                    self._written_value = value
                    self.dvl_last_write = self._now()
                    self.dvl_status = (f"written {value} m/s (unverified: {unverified})" if unverified
                                       else f"written {value} m/s, verifying at the next check")
                else:
                    self.dvl_status = f"driver refused: {r.reason}"
            except Exception as exc:  # noqa: BLE001
                self.dvl_status = f"set_parameters error: {exc}"
            self._dvl_busy = False
        self.cli_set.call_async(req).add_done_callback(done)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaterSoundSpeed()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
