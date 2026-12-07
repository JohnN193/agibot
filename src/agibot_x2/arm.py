"""Arm models for the X2: both 7-DoF arms and the head, plus the waist and legs for state and frames.

Joint states come from ``/aima/hal/joint/<group>/state``. The arms and head move
through the upper body command (``/mc/upper_body_command``), which needs motion
mode ``UPPERBODY_REMOTE_SPLIT`` for the arms and ``HEAD_ONLY`` for the head. The
waist and legs belong to the walking controller, so their models only report.
"""

import asyncio
import math
import time
from typing import Any, ClassVar, Dict, List, Mapping, Optional, Sequence

from typing_extensions import Self
from viam.components.arm import Arm, JointPositions, KinematicsFileFormat, Pose
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import Mesh, ResourceName
from viam.proto.component.arm import MoveOptions
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from agibot_g2.kinematics import Chain, matrix_to_quat, quat_to_ov

from . import aimdk
from .kinematics import VARIANTS, chain_path

LOGGER = getLogger(__name__)

DEFAULT_SPEED_DEGS = 30.0
DEFAULT_TOLERANCE_DEGS = 2.0
POLL_S = 0.05
STALL_TIMEOUT_S = 3.0


class X2JointGroup(Arm, EasyResource, register=False):
    """Shared implementation; subclasses set MODEL, PART, GROUP and MODE."""

    MODEL: ClassVar[Any] = "viam:agibot:x2-joint-group"
    PART: ClassVar[str] = ""  # kinematics file suffix, e.g. "left_arm"
    GROUP: ClassVar[str] = ""  # AimDK joint group, e.g. "arm"
    MODE: ClassVar[Optional[str]] = None  # motion mode that takes commands; None = state only

    def __init__(self, name: str):
        super().__init__(name)
        self.variant = "ultra_n"
        self.chain = Chain.load(chain_path(self.variant, self.PART))
        self.joint_names: List[str] = self.chain.joint_names
        self.speed_degs = DEFAULT_SPEED_DEGS
        self.tolerance_degs = DEFAULT_TOLERANCE_DEGS
        self.move_timeout_s = 30.0
        self.read_only = self.MODE is None
        self.auto_mode = False
        self._moving = False
        self._move_id = 0
        self._move_lock = asyncio.Lock()

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        arm = cls(config.name)
        arm.reconfigure(config, dependencies)
        return arm

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        variant = attrs.get("variant", "ultra_n")
        if variant not in VARIANTS:
            raise ValueError(f"variant must be one of {sorted(VARIANTS)}, got {variant!r}")
        if cls.PART == "head" and VARIANTS[variant] is None:
            raise ValueError("the X2 EDU has no head joints")
        if "model_path" in attrs and not isinstance(attrs["model_path"], str):
            raise ValueError("model_path must be a string")
        for key in ("speed_degs_per_sec", "tolerance_degs", "move_timeout_sec"):
            if key in attrs and (not isinstance(attrs[key], (int, float)) or attrs[key] <= 0):
                raise ValueError(f"{key} must be a positive number")
        if cls.MODE is None and attrs.get("read_only") is False:
            raise ValueError(f"{cls.MODEL} only reports state; the walking controller owns these joints")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.variant = str(attrs.get("variant", "ultra_n"))
        self.chain = Chain.load(attrs.get("model_path") or chain_path(self.variant, self.PART))
        self.joint_names = list(self.chain.joint_names)
        unknown = [n for n in self.joint_names if aimdk.JOINT_GROUP.get(n) != self.GROUP]
        if unknown:
            raise ValueError(f"kinematics joints {unknown} are not {self.GROUP} joints the X2 reports")
        self.speed_degs = float(attrs.get("speed_degs_per_sec", DEFAULT_SPEED_DEGS))
        self.tolerance_degs = float(attrs.get("tolerance_degs", DEFAULT_TOLERANCE_DEGS))
        self.move_timeout_s = float(attrs.get("move_timeout_sec", 30.0))
        self.read_only = self.MODE is None or bool(attrs.get("read_only", False))
        self.auto_mode = bool(attrs.get("auto_mode", False))

    # --- state ---

    async def _states(self) -> Dict[str, Dict[str, float]]:
        return await aimdk.read_joint_states([self.GROUP])

    async def _positions_rad(self) -> List[float]:
        states = await self._states()
        missing = [n for n in self.joint_names if n not in states]
        if missing:
            raise RuntimeError(f"robot did not report joints {missing}; it reported {sorted(states)}")
        return [states[n]["position"] for n in self.joint_names]

    async def get_joint_positions(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> JointPositions:
        return JointPositions(values=[math.degrees(p) for p in await self._positions_rad()])

    async def get_end_position(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Pose:
        m = self.chain.forward(await self._positions_rad())
        ox, oy, oz, theta = quat_to_ov(matrix_to_quat(m))
        return Pose(x=m[0][3] * 1000, y=m[1][3] * 1000, z=m[2][3] * 1000, o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def is_moving(self) -> bool:
        return self._moving

    async def get_kinematics(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        return (KinematicsFileFormat.KINEMATICS_FILE_FORMAT_URDF, self.chain.urdf)

    async def get_3d_models(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, Mesh]:
        return {}

    async def get_properties(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Arm.Properties:
        return Arm.Properties(support_manual_mode=False, support_cartesian_commands=False)

    async def set_manual_mode(self, enabled: bool, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        raise NotImplementedError("the X2 has no manual (teach) mode in the AimDK")

    async def get_manual_mode(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> bool:
        return False

    # --- motion ---

    def _check_limits(self, targets_rad: Sequence[float]) -> None:
        for name, joint, value in zip(self.joint_names, self.chain.movable, targets_rad):
            if joint.lower is not None and joint.upper is not None and not (joint.lower - 1e-6 <= value <= joint.upper + 1e-6):
                raise ValueError(
                    f"{name} target {math.degrees(value):.1f}° is outside "
                    f"[{math.degrees(joint.lower):.1f}°, {math.degrees(joint.upper):.1f}°]"
                )

    def _speeds(self, options: Optional[MoveOptions]) -> List[float]:
        speed = self.speed_degs
        per_joint: Optional[List[float]] = None
        if options is not None:
            if len(options.max_vel_degs_per_sec_joints) == len(self.joint_names):
                per_joint = list(options.max_vel_degs_per_sec_joints)
            elif options.HasField("max_vel_degs_per_sec") and options.max_vel_degs_per_sec > 0:
                speed = options.max_vel_degs_per_sec
        return [math.radians(v) for v in (per_joint or [speed] * len(self.joint_names))]

    async def _prepare(self) -> None:
        if self.read_only or self.MODE is None:
            raise PermissionError(f"{self.name} is read_only")
        await aimdk.require_mode([self.MODE], self.auto_mode, f"moving {self.name}")
        await aimdk.ensure_input_source()
        await aimdk.check_control(f"moving {self.name}")

    async def _move_to(self, targets_rad: List[float], speeds_rad: List[float]) -> None:
        if len(targets_rad) != len(self.joint_names):
            raise ValueError(f"expected {len(self.joint_names)} joint positions, got {len(targets_rad)}")
        self._check_limits(targets_rad)
        self._move_id += 1
        my_id = self._move_id
        tol = math.radians(self.tolerance_degs)
        body = aimdk.upper_body()
        self._moving = True
        try:
            await asyncio.to_thread(body.command, dict(zip(self.joint_names, targets_rad)), dict(zip(self.joint_names, speeds_rad)))
            start = time.monotonic()
            best_err = math.inf
            best_at = start
            while True:
                await asyncio.sleep(POLL_S)
                if my_id != self._move_id:
                    raise RuntimeError("move interrupted by stop or a newer move")
                if not body.streaming:
                    raise RuntimeError("upper body control was released during the move")
                current = await self._positions_rad()
                err = max(abs(c - t) for c, t in zip(current, targets_rad))
                now = time.monotonic()
                if err <= tol and body.settled(self.joint_names):
                    return
                if err < best_err - 1e-3:
                    best_err, best_at = err, now
                if body.settled(self.joint_names) and now - best_at > STALL_TIMEOUT_S:
                    raise RuntimeError(
                        f"{self.name} stopped {math.degrees(err):.1f}° from its target; "
                        f"check that the robot is in {self.MODE} with the x2 component's status command"
                    )
                if now - start > self.move_timeout_s:
                    raise TimeoutError(f"{self.name} did not reach its target in {self.move_timeout_s:.0f}s")
        except BaseException:
            if my_id == self._move_id:
                body.hold(self.joint_names)
            raise
        finally:
            if my_id == self._move_id:
                self._moving = False

    async def move_to_joint_positions(
        self, positions: JointPositions, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ):
        targets = [math.radians(v) for v in positions.values]
        await self._prepare()
        async with self._move_lock:
            await self._move_to(targets, self._speeds(None))

    async def move_through_joint_positions(
        self,
        positions: List[JointPositions],
        options: Optional[MoveOptions] = None,
        *,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ):
        speeds = self._speeds(options)
        await self._prepare()
        async with self._move_lock:
            for p in positions:
                await self._move_to([math.radians(v) for v in p.values], speeds)

    async def move_through_joint_positions_streamed(self, *args, **kwargs):
        raise NotImplementedError("streamed trajectories are not supported; use move_through_joint_positions")

    async def move_to_position(self, pose: Pose, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        raise NotImplementedError(
            "cartesian moves are not supported directly; use the motion service, which plans with this arm's kinematics"
        )

    async def stop(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs):
        self._move_id += 1
        self._moving = False
        if not self.read_only:
            aimdk.upper_body().hold(self.joint_names)

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "joint_names":
            return {"joint_names": list(self.joint_names)}
        if cmd == "joint_states":
            states = await self._states()
            return {n: states.get(n, {}) for n in self.joint_names}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: joint_names, joint_states")


class X2LeftArm(X2JointGroup):
    MODEL = "viam:agibot:x2-left-arm"
    PART = "left_arm"
    GROUP = "arm"
    MODE = aimdk.ARM_MODE


class X2RightArm(X2JointGroup):
    MODEL = "viam:agibot:x2-right-arm"
    PART = "right_arm"
    GROUP = "arm"
    MODE = aimdk.ARM_MODE


class X2Head(X2JointGroup):
    MODEL = "viam:agibot:x2-head"
    PART = "head"
    GROUP = "head"
    MODE = aimdk.HEAD_MODE


class X2Waist(X2JointGroup):
    MODEL = "viam:agibot:x2-waist"
    PART = "waist"
    GROUP = "waist"


class X2LeftLeg(X2JointGroup):
    MODEL = "viam:agibot:x2-left-leg"
    PART = "left_leg"
    GROUP = "leg"


class X2RightLeg(X2JointGroup):
    MODEL = "viam:agibot:x2-right-leg"
    PART = "right_leg"
    GROUP = "leg"
