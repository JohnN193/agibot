"""Generic component for the whole X2: status, motion modes, preset motions and raw joint states."""

import asyncio
from typing import Any, ClassVar, Dict, Mapping, Optional

from typing_extensions import Self
from viam.components.generic import Generic
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import aimdk, ros
from .base import velocity_stream

PRESET_MOTIONS = {"raise": 1001, "wave": 1002, "handshake": 1003, "airkiss": 1004}
PRESET_AREAS = {"left": 1, "right": 2}
HAND_TYPES = {0: "none", 1: "dexterous_hand", 2: "gripper", 255: "error"}

COMMANDS = [
    "status",
    "get_mode",
    "set_mode",
    "joint_states",
    "input_source",
    "preset_motion",
    "hand_type",
    "release",
    "ros_graph",
    "ros_stats",
]


def _enum(table: Dict[int, str], value: Any) -> Any:
    v = int(getattr(value, "value", value) or 0)
    return table.get(v, v)


class X2(Generic, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2"

    def __init__(self, name: str):
        super().__init__(name)

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        struct_to_dict(config.attributes)

    async def status(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {}
        msg = await ros.latest(aimdk.COMMON_STATE_TOPIC, aimdk.COMMON_STATE_TYPE, timeout=2.0, max_age=2.0)
        out["mode"] = str(msg.action_info.action_desc)
        out["mode_status"] = _enum(aimdk.ACTION_STATUS, msg.action_info.status)
        out["fsm_state"] = _enum(aimdk.FSM_STATES, msg.fsm_state.current_state)
        out["body_pose"] = _enum(aimdk.BODY_POSES, msg.body_status)
        out["speed_mode"] = _enum(aimdk.SPEED_MODES, msg.speed_status.speed_mode)
        out["input_source"] = str(msg.input_source.name)
        out["joint_domains"] = {g: aimdk.domain_state(g) for g in aimdk.GROUP_JOINTS}
        errors: Dict[str, int] = {}
        for g in aimdk.GROUP_JOINTS:
            m = ros.peek(aimdk.state_topic(g), aimdk.JOINT_STATE_TYPE, aimdk.JOINT_STATE_MAX_AGE)
            if m is not None:
                errors.update({n: s["error_code"] for n, s in aimdk.parse_joint_states(g, m).items() if s["error_code"]})
        out["joint_errors"] = errors
        out["upper_body_streaming"] = aimdk.upper_body().streaming
        out["walking"] = velocity_stream().moving
        return out

    async def get_status(self, *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        """What the status command returns, so the mode shows wherever a resource's status does.

        A robot that is not reporting its state gives {"error": ...} here and does not raise,
        since whoever lists statuses should still get the other resources' answers.
        """
        try:
            return await self.status()
        except Exception as e:  # noqa: BLE001
            return {"error": str(e)}

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "status":
            return await self.status()
        if cmd == "get_mode":
            return {"mode": await aimdk.current_mode()}
        if cmd == "set_mode":
            mode = str(command.get("mode", ""))
            if mode not in (aimdk.ARM_MODE, aimdk.HEAD_MODE):
                aimdk.upper_body().release()
            await aimdk.set_mode(mode)
            return {"mode": mode}
        if cmd == "joint_states":
            groups = command.get("groups") or list(aimdk.GROUP_JOINTS)
            if isinstance(groups, str):
                groups = [groups]
            unknown = [g for g in groups if g not in aimdk.GROUP_JOINTS]  # type: ignore[union-attr]
            if unknown:
                raise ValueError(f"unknown joint groups {unknown}; valid: {list(aimdk.GROUP_JOINTS)}")
            return await aimdk.read_joint_states([str(g) for g in groups])  # type: ignore[union-attr]
        if cmd == "input_source":
            resp = await ros.call(*aimdk.SRV_GET_INPUT, lambda req: None)
            return {"input_source": ros.to_plain(resp.input_source)}
        if cmd == "preset_motion":
            return await self._preset(command)
        if cmd == "hand_type":
            resp = await ros.call(*aimdk.SRV_HAND_TYPE, lambda req: None)
            return {"left": _enum(HAND_TYPES, resp.left_hands_type), "right": _enum(HAND_TYPES, resp.right_hands_type)}
        if cmd == "release":
            aimdk.upper_body().release()
            return {"released": True}
        if cmd == "ros_graph":
            result: Dict[str, Any] = {"environment": ros.environment()}
            graph = ros.backend().graph()
            prefix = command.get("prefix")
            if prefix:
                for key in ("topics", "services"):
                    graph[key] = {k: v for k, v in graph[key].items() if k.startswith(str(prefix))}
            result.update(graph)
            return result
        if cmd == "ros_stats":
            out: Dict[str, Any] = {"read": ros.stats()}
            seconds = float(command.get("seconds", 0) or 0)
            if seconds > 0:
                out["rates"] = await asyncio.to_thread(ros.measure, min(seconds, 10.0))
            return out
        raise NotImplementedError(f"unknown command {cmd!r}; supported: {', '.join(COMMANDS)}")

    async def _preset(self, command: Mapping[str, ValueTypes]) -> Dict[str, Any]:
        motion = command.get("motion")
        motion_id = PRESET_MOTIONS.get(str(motion), motion)
        area = str(command.get("arm", "right"))
        if not isinstance(motion_id, (int, float)):
            raise ValueError(f"motion must be one of {sorted(PRESET_MOTIONS)} or a motion id, got {motion!r}")
        if area not in PRESET_AREAS:
            raise ValueError(f"arm must be one of {sorted(PRESET_AREAS)}, got {area!r}")
        await aimdk.ensure_input_source()

        def build(req: Any) -> None:
            req.input_source.name = aimdk.input_source_name()
            req.input_source.priority = aimdk.input_source_priority()
            req.input_source.timeout = 1000
            req.motion.value = int(motion_id)
            req.area.value = PRESET_AREAS[area]
            req.interrupt = bool(command.get("interrupt", False))

        resp = await ros.call(*aimdk.SRV_PRESET, build)
        # Code 0 is accepted; a non-zero code with a running state means the motion is still going.
        r = resp.response
        return {
            "motion": int(motion_id),
            "arm": area,
            "code": int(r.header.code),
            "state": int(getattr(getattr(r, "state", None), "value", 0) or 0),
            "task_id": ros.to_plain(getattr(r, "task_id", None)),
        }
