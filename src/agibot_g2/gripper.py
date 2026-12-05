"""Gripper models for the G2's end effectors, through ``Robot.move_end_effector_joint``
(``RobotBody.direct_move`` in older GDKs)."""

import asyncio
import time
from typing import Any, ClassVar, Dict, List, Mapping, Optional

from typing_extensions import Self
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import KinematicsFileFormat, ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk

LOGGER = getLogger(__name__)

# Last command sent for each side. direct_move takes both sides in one call, so a
# command for one side repeats the other side's last command instead of leaving it out.
_last_command: Dict[str, Dict[str, float]] = {}


def _action(position: float, velocity: float, effort: float) -> Dict[str, float]:
    return {
        "joint_position": float(position),
        "joint_velocity": float(velocity),
        "joint_effort": float(effort),
        "motor_position": float(position),
        "motor_velocity": float(velocity),
        "motor_current": 0.0,
        "error_code": 0,
    }


class G2Gripper(Gripper, EasyResource, register=False):
    MODEL: ClassVar[Any] = "viam:agibot:g2-gripper"
    SIDE: ClassVar[str] = ""

    def __init__(self, name: str):
        super().__init__(name)
        self.open_position = 0.0
        self.closed_position = 1.0
        self.velocity = 0.2
        self.effort = 0.0
        self.holding_effort = 0.3
        self.settle_s = 3.0
        self._moving = False

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        g = cls(config.name)
        g.reconfigure(config, dependencies)
        return g

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        for key in ("open_position", "closed_position"):
            if key in attrs and not (isinstance(attrs[key], (int, float)) and 0.0 <= attrs[key] <= 1.0):
                raise ValueError(f"{key} must be between 0 and 1")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.open_position = float(attrs.get("open_position", 0.0))
        self.closed_position = float(attrs.get("closed_position", 1.0))
        self.velocity = float(attrs.get("velocity", 0.2))
        self.effort = float(attrs.get("effort", 0.0))
        self.holding_effort = float(attrs.get("holding_effort", 0.3))
        self.settle_s = float(attrs.get("settle_sec", 3.0))

    async def _end_state(self) -> Any:
        state = await gdk.end_state()
        return gdk.get(state, f"{self.SIDE}_end_state")

    async def _joints(self) -> List[Any]:
        return list(gdk.get(await self._end_state(), "end_states") or [])

    async def set_position(self, position: float) -> None:
        position = min(1.0, max(0.0, float(position)))
        if gdk.body_interface() == "Robot":
            # Current GDKs: one position per hand for the omnipicker, group left_tool / right_tool.
            result = await gdk.call("Robot", "move_end_effector_joint", [position], [float(self.velocity)], f"{self.SIDE}_tool")
            if isinstance(result, int) and result != 0:
                raise RuntimeError(f"move_end_effector_joint failed ({result})")
            return
        _last_command[self.SIDE] = _action(position, self.velocity, self.effort)
        action = {f"{side}_ee_state": cmd for side, cmd in _last_command.items()}
        result = await gdk.call("RobotBody", "direct_move", "gripper", action)
        if isinstance(result, int) and result != 0:
            raise RuntimeError(f"direct_move failed ({result})")

    async def _settle(self) -> None:
        """Wait until the gripper stops moving (or settle_sec passes)."""
        deadline = time.monotonic() + self.settle_s
        await asyncio.sleep(0.2)
        while time.monotonic() < deadline:
            joints = await self._joints()
            if joints and all(abs(float(gdk.get(j, "velocity", 0.0) or 0.0)) < 0.5 for j in joints):
                return
            await asyncio.sleep(0.1)

    async def _move(self, position: float) -> None:
        self._moving = True
        try:
            await self.set_position(position)
            await self._settle()
        finally:
            self._moving = False

    async def open(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        await self._move(self.open_position)

    async def grab(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        await self._move(self.closed_position)
        return (await self.is_holding_something()).is_holding_something

    async def is_holding_something(self, *, extra: Optional[Dict[str, Any]] = None, **kwargs) -> Gripper.HoldingStatus:
        joints = await self._joints()
        efforts = [abs(float(gdk.get(j, "effort", 0.0) or 0.0)) for j in joints]
        holding = bool(efforts) and max(efforts) >= self.holding_effort
        return Gripper.HoldingStatus(is_holding_something=holding, meta={"effort": max(efforts) if efforts else 0.0})

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        self._moving = False

    async def is_moving(self) -> bool:
        return self._moving

    async def get_kinematics(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        return (KinematicsFileFormat.KINEMATICS_FILE_FORMAT_UNSPECIFIED, b"")

    async def get_current_inputs(self, *args, **kwargs):
        raise NotImplementedError("the G2 gripper has no kinematic inputs")

    async def go_to_inputs(self, *args, **kwargs):
        raise NotImplementedError("the G2 gripper has no kinematic inputs")

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "set_position":
            await self._move(float(command["position"]))  # type: ignore[arg-type]
            return {"ok": True}
        if cmd == "state":
            return {"state": gdk.to_plain(await self._end_state())}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: set_position, state")


class G2LeftGripper(G2Gripper):
    MODEL = "viam:agibot:g2-left-gripper"
    SIDE = "left"


class G2RightGripper(G2Gripper):
    MODEL = "viam:agibot:g2-right-gripper"
    SIDE = "right"
