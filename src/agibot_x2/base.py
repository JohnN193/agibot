"""Base model for the X2: walking through ``/aima/mc/locomotion/velocity``.

Locomotion is open-loop velocity control. The robot stops if it gets no command
for 200 ms, so a velocity is streamed at 50 Hz until ``stop``. ``move_straight``
and ``spin`` walk at the requested speed for distance / speed seconds.
"""

import asyncio
import math
import threading
import time
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.base import Base, Vector3
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import aimdk, ros

LOGGER = getLogger(__name__)

TOPIC = "/aima/mc/locomotion/velocity"
TYPE = "aimdk_msgs/msg/McLocomotionVelocity"
HZ = 50.0
# Hip width (left_hip_pitch_joint is 0.071 m from the pelvis center).
WIDTH_M = 0.143


class _Velocity:
    """The one locomotion stream for the process."""

    def __init__(self):
        self.lock = threading.Lock()
        self.cmd: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.zeros_left = 0
        self.streamer = aimdk.Streamer("aimdk-locomotion", HZ, self._tick)

    def set(self, forward: float, lateral: float, angular: float) -> None:
        with self.lock:
            self.cmd = (forward, lateral, angular)
            self.zeros_left = 10  # keep sending zeros briefly after a stop
        self.streamer.start()

    def _tick(self, dt: float) -> bool:
        with self.lock:
            forward, lateral, angular = self.cmd
            if forward == lateral == angular == 0.0:
                if self.zeros_left <= 0:
                    return False
                self.zeros_left -= 1
        msg = ros.new(TYPE)
        if hasattr(msg, "header"):
            ros.stamp(msg.header)
        msg.source = aimdk.input_source_name()
        msg.forward_velocity = float(forward)
        msg.lateral_velocity = float(lateral)
        msg.angular_velocity = float(angular)
        ros.publish(TOPIC, TYPE, msg)
        return True

    @property
    def moving(self) -> bool:
        with self.lock:
            return self.cmd != (0.0, 0.0, 0.0)


_velocity = _Velocity()


def velocity_stream() -> _Velocity:
    return _velocity


class X2Base(Base, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-base"

    def __init__(self, name: str):
        super().__init__(name)
        self.max_forward = 0.8
        self.max_lateral = 1.0
        self.max_angular = 1.0
        self.auto_mode = False
        self._move_id = 0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        b = cls(config.name)
        b.reconfigure(config, dependencies)
        return b

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        for key in ("max_forward_m_per_sec", "max_lateral_m_per_sec", "max_angular_degs_per_sec"):
            if key in attrs and (not isinstance(attrs[key], (int, float)) or attrs[key] <= 0):
                raise ValueError(f"{key} must be a positive number")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.max_forward = float(attrs.get("max_forward_m_per_sec", 0.8))
        self.max_lateral = float(attrs.get("max_lateral_m_per_sec", 1.0))
        self.max_angular = math.radians(float(attrs.get("max_angular_degs_per_sec", math.degrees(1.0))))
        self.auto_mode = bool(attrs.get("auto_mode", False))

    def _clamp(self, forward: float, lateral: float, angular: float) -> Tuple[float, float, float]:
        def c(v: float, lim: float) -> float:
            return max(-lim, min(lim, v))

        return c(forward, self.max_forward), c(lateral, self.max_lateral), c(angular, self.max_angular)

    async def _go(self, forward: float, lateral: float, angular: float) -> None:
        """Start streaming a velocity (m/s, m/s left, rad/s counterclockwise)."""
        if forward or lateral or angular:
            await aimdk.require_mode(aimdk.WALK_MODES, self.auto_mode, f"walking with {self.name}")
            await aimdk.ensure_input_source()
            await aimdk.check_control(f"walking with {self.name}")
        velocity_stream().set(*self._clamp(forward, lateral, angular))

    async def _for(self, seconds: float, forward: float, lateral: float, angular: float) -> None:
        self._move_id += 1
        my_id = self._move_id
        await self._go(forward, lateral, angular)
        try:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if my_id != self._move_id:
                    raise RuntimeError("move interrupted by stop or a newer command")
                await asyncio.sleep(min(0.05, max(0.0, end - time.monotonic())))
        finally:
            if my_id == self._move_id:
                velocity_stream().set(0.0, 0.0, 0.0)

    async def move_straight(
        self, distance: int, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if distance == 0 or velocity == 0:
            return
        speed = min(abs(velocity) / 1000.0, self.max_forward)
        sign = (1.0 if distance > 0 else -1.0) * (1.0 if velocity > 0 else -1.0)
        await self._for(abs(distance) / 1000.0 / speed, sign * speed, 0.0, 0.0)

    async def spin(
        self, angle: float, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if angle == 0 or velocity == 0:
            return
        speed = min(math.radians(abs(velocity)), self.max_angular)
        sign = (1.0 if angle > 0 else -1.0) * (1.0 if velocity > 0 else -1.0)
        await self._for(math.radians(abs(angle)) / speed, 0.0, 0.0, sign * speed)

    async def set_power(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        self._move_id += 1
        # Viam: +y forward, +x right, +z counterclockwise. AimDK: lateral is positive to the left.
        await self._go(linear.y * self.max_forward, -linear.x * self.max_lateral, angular.z * self.max_angular)

    async def set_velocity(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        self._move_id += 1
        await self._go(linear.y / 1000.0, -linear.x / 1000.0, math.radians(angular.z))

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        self._move_id += 1
        velocity_stream().set(0.0, 0.0, 0.0)

    async def is_moving(self) -> bool:
        return velocity_stream().moving

    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Base.Properties:
        return Base.Properties(width_meters=WIDTH_M, turning_radius_meters=0.0, wheel_circumference_meters=0.0)

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "speed_status":
            msg = await ros.latest(aimdk.COMMON_STATE_TOPIC, aimdk.COMMON_STATE_TYPE, timeout=2.0, max_age=2.0)
            return {"speed_status": ros.to_plain(msg.speed_status)}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: speed_status")
