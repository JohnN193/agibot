"""Power models for the G2, from ``Robot.get_chassis_power_state``.

``g2-power`` is a power_sensor (voltage, current, power). ``g2-battery`` is a plain sensor with
the same readings, so battery percent and charging status show on the app's sensor card,
which a power_sensor card does not show.
"""

from typing import Any, ClassVar, Dict, List, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.power_sensor import PowerSensor
from viam.components.sensor import Sensor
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
    """Shared construction, GDK reads, get_readings and do_command for both power models."""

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


class G2Battery(_PowerReadings, Sensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-battery"
