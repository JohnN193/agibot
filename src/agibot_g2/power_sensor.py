"""Power sensor model for the G2, from ``Robot.get_chassis_power_state``.

The app's power sensor card shows battery charge through the power sensor API's
``GetProperties`` and ``GetBatteryPercent``. viam-sdk 0.85 has neither, so this module
adds both RPCs to the SDK's power sensor service itself (see ``_install_battery_rpcs``).
Drop that once the Python SDK supports them.
"""

from typing import Any, ClassVar, Dict, List, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.power_sensor import PowerSensor
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes

from . import gdk


def _num(v: Any) -> Optional[float]:
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


class _PowerReadings:
    """Construction, GDK reads, get_readings and do_command."""

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        s = cls(config.name)
        s.reconfigure(config, dependencies)
        return s

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        pass

    async def _state(self) -> Any:
        return await gdk.call(gdk.body_interface(), "get_chassis_power_state")

    @staticmethod
    def _batteries(state: Any) -> List[Any]:
        b = gdk.get(state, "battery_states")
        if b is None:
            return []
        if isinstance(b, (list, tuple)):
            return list(b)
        return [b]

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        state = await self._state()
        batteries = self._batteries(state)
        readings: Dict[str, Any] = {}
        volts, amps, watts, socs = [], 0.0, 0.0, []
        charging = False
        for i, b in enumerate(batteries):
            v, a = _num(gdk.get(b, "battery_output_voltage")), _num(gdk.get(b, "battery_output_current"))
            soc = _num(gdk.get(b, "battery_soc"))
            if v is not None:
                volts.append(v)
            if a is not None:
                amps += a
            if v is not None and a is not None:
                watts += v * a
            if soc is not None:
                socs.append(soc)
            status = gdk.get(b, "battery_charging_status")
            if _num(status):
                charging = True
            readings[f"battery_{i}"] = gdk.to_plain(b)
        readings["volts"] = max(volts) if volts else 0.0
        readings["amps"] = amps
        readings["watts"] = watts
        if socs:
            readings["battery_percent"] = sum(socs) / len(socs)
        plugged = _num(gdk.get(state, "charge_plug_insert_state"))
        readings["charger_plugged_in"] = bool(plugged)
        readings["charging"] = charging
        readings["charging_amps"] = sum(_num(gdk.get(b, "battery_charging_current")) or 0.0 for b in batteries)
        healths = [h for h in (_num(gdk.get(b, "battery_soh")) for b in batteries) if h is not None]
        if healths:
            readings["battery_health_percent"] = min(healths)
        temps = [t for t in (_num(gdk.get(b, "battery_temperature")) for b in batteries) if t is not None]
        if temps:
            readings["battery_temperature_c"] = max(temps)
        in_v = _num(gdk.get(state, "charge_plug_input_voltage"))
        in_a = _num(gdk.get(state, "charge_plug_input_current"))
        readings["charger_input_volts"] = in_v
        readings["charger_input_amps"] = in_a
        readings["charger_input_watts"] = in_v * in_a if in_v is not None and in_a is not None else None
        readings["emergency_stop_pedal_state"] = gdk.to_plain(gdk.get(state, "emergency_stop_pedal_state"))
        readings["power_board_temperature_c"] = _num(gdk.get(state, "chassis_power_board_temperature"))
        return readings

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "raw":
            out = {"chassis": gdk.to_plain(await self._state())}
            try:
                out["chest"] = gdk.to_plain(await gdk.call(gdk.body_interface(), "get_chest_power_state"))
            except Exception as e:  # noqa: BLE001
                out["chest_error"] = str(e)
            return out
        raise NotImplementedError(f"unknown command {cmd!r}; supported: raw")


class G2PowerSensor(_PowerReadings, PowerSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-power"

    async def get_battery_percent(self) -> Tuple[float, bool]:
        """Charge (0-100, averaged over the batteries) and whether any battery is charging."""
        batteries = self._batteries(await self._state())
        socs = [v for v in (_num(gdk.get(b, "battery_soc")) for b in batteries) if v is not None]
        charging = any(_num(gdk.get(b, "battery_charging_status")) for b in batteries)
        return (sum(socs) / len(socs) if socs else 0.0, bool(charging))

    async def get_voltage(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Tuple[float, bool]:
        volts = [_num(gdk.get(b, "battery_output_voltage")) for b in self._batteries(await self._state())]
        volts = [v for v in volts if v is not None]
        return (max(volts) if volts else 0.0, False)

    async def get_current(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Tuple[float, bool]:
        amps = [_num(gdk.get(b, "battery_output_current")) for b in self._batteries(await self._state())]
        return (sum(a for a in amps if a is not None), False)

    async def get_power(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        total = 0.0
        for b in self._batteries(await self._state()):
            v, a = _num(gdk.get(b, "battery_output_voltage")), _num(gdk.get(b, "battery_output_current"))
            if v is not None and a is not None:
                total += v * a
        return total


# --- GetProperties / GetBatteryPercent for viam-sdk versions that lack them ---

_SERVICE = "/viam.component.powersensor.v1.PowerSensorService/"


def _battery_messages() -> Dict[str, Any]:
    """Message classes wire-compatible with the power sensor API's battery messages."""
    from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

    f = descriptor_pb2.FileDescriptorProto(name="agibot_g2/powersensor_battery.proto", package="agibot_g2.powersensor", syntax="proto3")
    T = descriptor_pb2.FieldDescriptorProto

    def msg(name: str, fields: List[Tuple[str, int, int]]) -> None:
        m = f.message_type.add(name=name)
        for fname, number, ftype in fields:
            m.field.add(name=fname, number=number, type=ftype, label=T.LABEL_OPTIONAL)

    # Requests carry name = 1 (and extra = 99, which is ignored here).
    msg("NameRequest", [("name", 1, T.TYPE_STRING)])
    msg("GetBatteryPercentResponse", [("percent", 1, T.TYPE_DOUBLE), ("is_charging", 2, T.TYPE_BOOL)])
    msg("GetPropertiesResponse", [("is_battery_percent_supported", 1, T.TYPE_BOOL), ("is_charging_supported", 2, T.TYPE_BOOL)])
    pool = descriptor_pool.DescriptorPool()
    pool.Add(f)
    return {
        n: message_factory.GetMessageClass(pool.FindMessageTypeByName(f"agibot_g2.powersensor.{n}"))
        for n in ("NameRequest", "GetBatteryPercentResponse", "GetPropertiesResponse")
    }


def _install_battery_rpcs() -> None:
    import dataclasses

    import grpclib.const
    from viam.components.power_sensor.service import PowerSensorRPCService
    from viam.resource.registry import Registry

    reg = Registry._APIS.get(PowerSensor.API)
    if reg is None or "GetBatteryPercent" in getattr(PowerSensorRPCService, "__dict__", {}):
        return  # the SDK already serves them
    m = _battery_messages()

    class BatteryPowerSensorRPCService(PowerSensorRPCService):
        async def GetProperties(self, stream: Any) -> None:
            request = await stream.recv_message()
            sensor = self.get_resource(request.name)
            supported = hasattr(sensor, "get_battery_percent")
            await stream.send_message(m["GetPropertiesResponse"](is_battery_percent_supported=supported, is_charging_supported=supported))

        async def GetBatteryPercent(self, stream: Any) -> None:
            request = await stream.recv_message()
            sensor = self.get_resource(request.name)
            if not hasattr(sensor, "get_battery_percent"):
                raise NotImplementedError("this power sensor does not report battery percent")
            percent, charging = await sensor.get_battery_percent()
            await stream.send_message(m["GetBatteryPercentResponse"](percent=percent, is_charging=charging))

        def __mapping__(self) -> Dict[str, Any]:
            out = dict(super().__mapping__())
            unary = grpclib.const.Cardinality.UNARY_UNARY
            out[_SERVICE + "GetProperties"] = grpclib.const.Handler(self.GetProperties, unary, m["NameRequest"], m["GetPropertiesResponse"])
            out[_SERVICE + "GetBatteryPercent"] = grpclib.const.Handler(
                self.GetBatteryPercent, unary, m["NameRequest"], m["GetBatteryPercentResponse"]
            )
            return out

    with Registry._lock:
        Registry._APIS[PowerSensor.API] = dataclasses.replace(reg, rpc_service=BatteryPowerSensorRPCService)


_install_battery_rpcs()
