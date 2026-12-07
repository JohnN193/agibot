"""Gripper models for the X2's OmniPicker claws.

Commands go through the upper body command in ``UPPERBODY_REMOTE_SPLIT`` mode
(``hand_sub_mode`` 1: claw position 0.0 closed to 1.0 open). State comes from
``/aima/hal/joint/hand/state``.
"""

import asyncio
import time
from typing import Any, ClassVar, Dict, Mapping, Optional

from typing_extensions import Self
from viam.components.gripper import Gripper
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import KinematicsFileFormat, ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import aimdk

# HandState.state for a claw.
CLAW_STATES = {0: "reached", 1: "moving", 2: "stalled", 3: "dropped"}
CLAW_FAULTS = {0: "none", 1: "over_temperature", 2: "overspeed", 3: "initialization_fault", 4: "limit_detection"}


class X2Gripper(Gripper, EasyResource, register=False):
    MODEL: ClassVar[Any] = "viam:agibot:x2-gripper"
    SIDE: ClassVar[str] = ""

    def __init__(self, name: str):
        super().__init__(name)
        self.open_position = 1.0
        self.closed_position = 0.0
        self.settle_s = 3.0
        self.auto_mode = False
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
                raise ValueError(f"{key} must be between 0 (closed) and 1 (open)")
        if "settle_sec" in attrs and (not isinstance(attrs["settle_sec"], (int, float)) or attrs["settle_sec"] <= 0):
            raise ValueError("settle_sec must be a positive number")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.open_position = float(attrs.get("open_position", 1.0))
        self.closed_position = float(attrs.get("closed_position", 0.0))
        self.settle_s = float(attrs.get("settle_sec", 3.0))
        self.auto_mode = bool(attrs.get("auto_mode", False))

    def _state(self) -> Optional[Any]:
        return aimdk.claw_state(self.SIDE)

    async def _move(self, position: float) -> Optional[Any]:
        await aimdk.require_mode([aimdk.ARM_MODE], self.auto_mode, f"moving {self.name}")
        await aimdk.ensure_input_source()
        await aimdk.check_control(f"moving {self.name}")
        self._moving = True
        try:
            await asyncio.to_thread(aimdk.upper_body().set_claw, self.SIDE, position)
            start = time.monotonic()
            await asyncio.sleep(0.2)
            while time.monotonic() - start < self.settle_s:
                s = self._state()
                if s is not None and int(getattr(s, "state", 1)) != 1:
                    return s
                await asyncio.sleep(0.05)
            return self._state()
        finally:
            self._moving = False

    async def open(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        await self._move(self.open_position)

    async def grab(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        s = await self._move(self.closed_position)
        return s is not None and int(getattr(s, "state", 0)) == 2

    async def is_holding_something(self, *, extra: Optional[Dict[str, Any]] = None, **kwargs) -> Gripper.HoldingStatus:
        s = self._state()
        return Gripper.HoldingStatus(is_holding_something=s is not None and int(getattr(s, "state", 0)) == 2)

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        s = self._state()
        if s is not None and aimdk.upper_body().streaming:
            await asyncio.to_thread(aimdk.upper_body().set_claw, self.SIDE, float(getattr(s, "position", self.open_position)))
        self._moving = False

    async def is_moving(self) -> bool:
        if self._moving:
            return True
        s = self._state()
        return s is not None and int(getattr(s, "state", 0)) == 1

    async def get_kinematics(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        return (KinematicsFileFormat.KINEMATICS_FILE_FORMAT_UNSPECIFIED, b"")

    async def get_current_inputs(self, *args, **kwargs):
        raise NotImplementedError("the X2 claw has no kinematic inputs")

    async def go_to_inputs(self, *args, **kwargs):
        raise NotImplementedError("the X2 claw has no kinematic inputs")

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "state":
            s = self._state()
            if s is None:
                return {"state": None}
            return {
                "position": float(getattr(s, "position", 0.0)),
                "velocity": float(getattr(s, "velocity", 0.0)),
                "effort": float(getattr(s, "effort", 0.0)),
                "state": CLAW_STATES.get(int(getattr(s, "state", -1)), str(getattr(s, "state", None))),
                "fault": CLAW_FAULTS.get(int(getattr(s, "faultcode", -1)), str(getattr(s, "faultcode", None))),
            }
        if cmd == "set_position":
            position = float(command.get("position", -1))  # type: ignore[arg-type]
            if not 0.0 <= position <= 1.0:
                raise ValueError("position must be between 0 (closed) and 1 (open)")
            await self._move(position)
            return {"position": position}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: state, set_position")


class X2LeftGripper(X2Gripper):
    MODEL = "viam:agibot:x2-left-gripper"
    SIDE = "left"


class X2RightGripper(X2Gripper):
    MODEL = "viam:agibot:x2-right-gripper"
    SIDE = "right"
