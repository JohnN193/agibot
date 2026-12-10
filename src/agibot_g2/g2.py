"""Generic model for whole-robot G2 status and the GDK's SLAM, map and navigation commands."""

import asyncio
import math
import uuid
from typing import Any, ClassVar, Dict, List, Mapping, Optional

from typing_extensions import Self
from viam.components.generic import Generic
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk, navigation

MOTION_MODES = {0: "stop", 1: "servo", 2: "planning"}


def _result(value: Any) -> Dict[str, Any]:
    if isinstance(value, bool):
        return {"ok": value}
    if isinstance(value, int):
        return {"result": value, "ok": value == 0}
    plain = gdk.to_plain(value)
    return plain if isinstance(plain, dict) else {"result": plain}


class G2(Generic, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2"

    COMMANDS: ClassVar[List[str]] = [
        "status",
        "joint_states",
        "joint_control",
        "slam_state",
        "start_mapping",
        "stop_mapping",
        "odom",
        "maps",
        "current_map",
        "switch_map",
        "navigate",
        "relative_move",
        "task_state",
        "cancel_task",
        "pause_task",
        "resume_task",
        "clear_errors",
    ]

    def __init__(self, name: str):
        super().__init__(name)
        self.navigate_timeout_s = 300.0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        g = cls(config.name)
        g.reconfigure(config, dependencies)
        return g

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.navigate_timeout_s = float(attrs.get("navigate_timeout_sec", 300.0))

    async def status(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {}
        try:
            out["whole_body"] = gdk.to_plain(await gdk.whole_body_status())
        except Exception as e:  # noqa: BLE001
            out["whole_body_error"] = str(e)
        try:
            mc = await gdk.call(gdk.motion_interface(), "get_motion_control_status")
            mode = gdk.get(mc, "mode")
            out["motion_control"] = {
                "mode": mode,
                "mode_name": MOTION_MODES.get(int(mode), "unknown") if mode is not None else None,
                "error_code": gdk.get(mc, "error_code"),
                "error_msg": gdk.get(mc, "error_msg"),
                "frame_names": gdk.to_plain(gdk.get(mc, "frame_names")),
                "collision_pairs_1": gdk.to_plain(gdk.get(mc, "collision_pairs_1")),
                "collision_pairs_2": gdk.to_plain(gdk.get(mc, "collision_pairs_2")),
            }
        except Exception as e:  # noqa: BLE001
            out["motion_control_error"] = str(e)
        return out

    async def get_status(self, *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        """What the status command returns, so the mode shows wherever a resource's status does."""
        return await self.status()

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "status":
            return await self.status()
        if cmd == "joint_states":
            return {"joints": await gdk.read_joint_states()}
        if cmd == "joint_control":
            names = [str(n) for n in command["joint_names"]]  # type: ignore[union-attr]
            positions = [float(v) for v in command["positions_rad"]]  # type: ignore[union-attr]
            if len(names) != len(positions):
                raise ValueError("joint_names and positions_rad must be the same length")
            speed = float(command.get("velocity_rad_per_sec", math.radians(20)))  # type: ignore[arg-type]
            req = gdk.sdk().JointControlReq()
            if hasattr(req, "uuid"):  # older GDKs only
                req.uuid = str(uuid.uuid4())
            req.life_time = float(command.get("life_time_sec", 1.0))  # type: ignore[arg-type]
            req.joint_names = names
            req.joint_positions = positions
            req.joint_velocities = [speed] * len(names)
            return _result(await gdk.call(gdk.motion_interface(), "joint_control_request", req))
        if cmd == "clear_errors":
            # After a collision or force-limit trip the arms stop taking commands
            # ("Joint position control is braked"). Move whatever is pressing on the arm
            # away first, or it trips again. Each step is tried even if an earlier one
            # fails: the GDK raises when there is no motion-control error to clear.
            iface = gdk.motion_interface()
            steps = [("motion_control", "clear_motion_control_error", ())]
            if command.get("hal", False):
                steps.append(("hal", "clear_hal_error", ()))
            if command.get("control_mode") is not None:
                steps.append(("control_mode", "set_control_mode", (int(command["control_mode"]),)))  # type: ignore[arg-type]
            out: Dict[str, Any] = {}
            for key, method, args in steps:
                try:
                    out[key] = _result(await gdk.call(iface, method, *args))
                except Exception as e:  # noqa: BLE001
                    out[key] = {"ok": False, "error": str(e)}
            await asyncio.sleep(0.5)
            out["status"] = (await self.status()).get("motion_control")
            return out
        if cmd == "slam_state":
            return _result(await gdk.call("Slam", "get_slam_state"))
        if cmd == "start_mapping":
            return _result(await gdk.call("Slam", "start_mapping"))
        if cmd == "stop_mapping":
            return _result(await gdk.call("Slam", "stop_mapping"))
        if cmd == "odom":
            return {"odom": gdk.to_plain(await gdk.call("Slam", "get_odom_info"))}
        if cmd == "maps":
            return _result(await gdk.call("Map", "get_all_map"))
        if cmd == "current_map":
            return _result(await gdk.call("Map", "get_curr_map"))
        if cmd == "switch_map":
            return _result(await gdk.call("Map", "switch_map", int(command["map_id"])))  # type: ignore[arg-type]
        if cmd in ("navigate", "relative_move"):
            x = float(command.get("x_m", 0.0))  # type: ignore[arg-type]
            y = float(command.get("y_m", 0.0))  # type: ignore[arg-type]
            yaw = math.radians(float(command.get("yaw_deg", 0.0)))  # type: ignore[arg-type]
            before = await navigation.task_state()
            if cmd == "navigate":
                await gdk.call("Pnc", "normal_navi", navigation.navi_req(x, y, 0.0, navigation.yaw_quat(yaw)))
            else:
                await navigation.relative_move(x, y, yaw)
            if command.get("wait", True):
                return await navigation.wait_for_task(self.navigate_timeout_s, previous=before)
            return await navigation.task_state()
        if cmd == "task_state":
            return await navigation.task_state()
        if cmd == "cancel_task":
            task_id = command.get("task_id")
            if task_id is None:
                task_id = (await navigation.task_state())["task_id"]
            return _result(await gdk.call("Pnc", "cancel_task", int(task_id)))  # type: ignore[arg-type]
        if cmd in ("pause_task", "resume_task"):
            return _result(await gdk.call("Pnc", cmd))
        raise NotImplementedError(f"unknown command {cmd!r}; supported: {', '.join(self.COMMANDS)}")
