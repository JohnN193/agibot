"""Power sensor model for the X2, from the PMU state topic ``/aima/hal/pmu/state``.

The app's power sensor card reads battery charge through ``GetBatteryPercent``; the
G2 power sensor module adds that RPC to the SDK's power sensor service, and importing
it here makes sure it is installed for the X2 too.
"""

from typing import Any, ClassVar, Dict, List, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.power_sensor import PowerSensor
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes

from . import ros

PMU_TOPIC = "/aima/hal/pmu/state"
PMU_TYPE = "aimdk_msgs/msg/PmuState"
# Published at 1 Hz.
PMU_MAX_AGE = 5.0

BMS_FLAGS: List[str] = [
    "charge",
    "charge_over_current",
    "discharge",
    "discharge_over_current",
    "short_circuit",
    "cell_over_voltage",
    "cell_under_voltage",
    "battery_over_voltage",
    "battery_under_voltage",
    "cell_open_circuit",
    "ntc_open_circuit",
    "cell_discharge_over_temperature",
    "cell_charge_over_temperature",
    "cell_discharge_under_temperature",
    "cell_charge_under_temperature",
    "",  # reserved
    "cell_max_voltage_diff_over_high",
    "mosfet_charge_disable",
    "mosfet_discharge_disable",
    "mosfet_over_temperature",
    "balance_line_resistance_over_high",
]
PMU_FLAGS: List[str] = [
    "rk3588_power_good",
    "rk3588_monitor_1",
    "rk3588_monitor_2",
    "orin_power_good",
    "orin_monitor_1",
    "orin_monitor_2",
    "bus_48v_over_current",
    "bus_48v_over_temperature",
    "rk3588_plug_detect",
    "orin_nx_plug_detect",
]
# BMS flags that mean something is wrong (everything but charge / discharge).
_BMS_FAULTS = [n for n in BMS_FLAGS if n and n not in ("charge", "discharge")]


def _num(v: Any) -> Optional[float]:
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _flags(bits: Any, names: List[str]) -> List[str]:
    try:
        b = int(bits)
    except (TypeError, ValueError):
        return []
    return [n for i, n in enumerate(names) if n and b & (1 << i)]


class X2PowerSensor(PowerSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-power"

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
        return await ros.latest(PMU_TOPIC, PMU_TYPE, timeout=3.0, max_age=PMU_MAX_AGE)

    @staticmethod
    def _volts(s: Any) -> float:
        v = _num(getattr(s, "battery_pack_voltage", None))
        if not v:
            v = _num(getattr(s, "battery_voltage", None))
        return v or 0.0

    @staticmethod
    def _amps(s: Any) -> float:
        # The BMS reports + for charging and - for discharging; report what the robot draws.
        a = _num(getattr(s, "battery_current", None))
        return -a if a else 0.0

    @staticmethod
    def _charging(s: Any) -> bool:
        return "charge" in _flags(getattr(s, "bms_status_bits", 0), BMS_FLAGS)

    @staticmethod
    def _percent(s: Any) -> float:
        return _num(getattr(s, "battery_remaining_capacity_percentage", None)) or 0.0

    async def get_battery_percent(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[float, bool]:
        """Charge (0-100) and whether the battery is charging."""
        s = await self._state()
        return self._percent(s), self._charging(s)

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> PowerSensor.Properties:
        return PowerSensor.Properties(is_battery_percent_supported=True, is_charging_supported=True)

    async def get_voltage(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Tuple[float, bool]:
        return self._volts(await self._state()), False

    async def get_current(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Tuple[float, bool]:
        return self._amps(await self._state()), False

    async def get_power(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        s = await self._state()
        return self._volts(s) * self._amps(s)

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        s = await self._state()
        volts, amps = self._volts(s), self._amps(s)
        bms = _flags(getattr(s, "bms_status_bits", 0), BMS_FLAGS)
        pmu = _flags(getattr(s, "pmu_bool_status", 0), PMU_FLAGS)
        return {
            "volts": volts,
            "amps": amps,
            "watts": volts * amps,
            "battery_percent": self._percent(s),
            "charging": "charge" in bms,
            "battery_remaining_mah": _num(getattr(s, "battery_remaining_capacity", None)),
            "battery_cycle_count": _num(getattr(s, "battery_cycle_count", None)),
            "battery_temperature_c": _num(getattr(s, "battery_temperature", None)),
            "battery_output_power_w": _num(getattr(s, "battery_output_power", None)),
            "battery_faults": [f for f in bms if f in _BMS_FAULTS],
            "bus_48v_volts": _num(getattr(s, "bus_48v_voltage", None)),
            "bus_48v_amps": _num(getattr(s, "bus_48v_current", None)),
            "pmu_temperature_c": _num(getattr(s, "pmu_temperature", None)),
            "fan_rpm": _num(getattr(s, "fan_speed", None)),
            "pmu_faults": [f for f in pmu if f.startswith("bus_48v_over")],
        }

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "raw":
            s = await self._state()
            out = ros.to_plain(s)
            out["bms_flags"] = _flags(getattr(s, "bms_status_bits", 0), BMS_FLAGS)
            out["pmu_flags"] = _flags(getattr(s, "pmu_bool_status", 0), PMU_FLAGS)
            return {"pmu": out}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: raw")
