"""Base model for the G2's wheeled chassis, through the GDK's navigation (``Pnc``) tasks.

The GDK has no velocity interface for the chassis, so this base supports
``move_straight`` and ``spin`` (as relative navigation moves) but not
``set_velocity`` or ``set_power``.
"""

import math
from typing import Any, ClassVar, Dict, Mapping, Optional

from typing_extensions import Self
from viam.components.base import Base, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk, navigation

# Wheel track from the Genie Sim G2 URDF (wheels at y = +/-0.218 m).
WIDTH_M = 0.436


class G2Base(Base, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-base"

    def __init__(self, name: str):
        super().__init__(name)
        self.move_timeout_s = 60.0
        self._moving = False
        self._move_id = 0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        b = cls(config.name)
        b.reconfigure(config, dependencies)
        return b

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.move_timeout_s = float(attrs.get("move_timeout_sec", 60.0))

    async def _relative(self, dx: float, dy: float, dyaw: float) -> None:
        self._move_id += 1
        my_id = self._move_id
        self._moving = True
        try:
            before = await navigation.task_state()
            await navigation.relative_move(dx, dy, dyaw)
            await navigation.wait_for_task(self.move_timeout_s, previous=before, cancelled=lambda: my_id != self._move_id)
        finally:
            if my_id == self._move_id:
                self._moving = False

    async def move_straight(
        self, distance: int, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if distance == 0:
            return
        sign = -1.0 if velocity < 0 else 1.0
        await self._relative(sign * distance / 1000.0, 0.0, 0.0)

    async def spin(
        self, angle: float, velocity: float, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        if angle == 0:
            return
        sign = -1.0 if velocity < 0 else 1.0
        await self._relative(0.0, 0.0, sign * math.radians(angle))

    async def set_power(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        raise NotImplementedError("the GDK has no chassis velocity or power interface; use move_straight and spin")

    async def set_velocity(
        self, linear: Vector3, angular: Vector3, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        raise NotImplementedError("the GDK has no chassis velocity interface; use move_straight and spin")

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        self._move_id += 1
        self._moving = False
        st = await navigation.task_state()
        if st["state"] in navigation.ACTIVE_STATES:
            await gdk.call("Pnc", "cancel_task")

    async def is_moving(self) -> bool:
        if self._moving:
            return True
        return (await navigation.task_state())["state"] in navigation.ACTIVE_STATES

    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Base.Properties:
        return Base.Properties(width_meters=WIDTH_M, turning_radius_meters=0.0, wheel_circumference_meters=0.0)

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "task_state":
            return await navigation.task_state()
        if cmd == "move":
            dx = float(command.get("x_m", 0.0))  # type: ignore[arg-type]
            dy = float(command.get("y_m", 0.0))  # type: ignore[arg-type]
            dyaw = math.radians(float(command.get("yaw_deg", 0.0)))  # type: ignore[arg-type]
            await self._relative(dx, dy, dyaw)
            return {"ok": True}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: move, task_state")
