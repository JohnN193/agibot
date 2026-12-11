"""Movement sensor model for the X2's leg odometry: how fast the pelvis moves and turns, from the joints."""

import math
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.movement_sensor import GeoPoint, MovementSensor, Orientation, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes

from agibot_g2.kinematics import quat_to_ov

from . import ros

TOPIC = "/aima/mc/leg_odometry"
TYPE = "nav_msgs/msg/Odometry"


class X2LegOdometry(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-leg-odometry"

    def __init__(self, name: str):
        super().__init__(name)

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

    async def _odometry(self) -> Any:
        # motion control sends this at about 170 Hz, so a message a second old means it has stopped
        return await ros.latest(TOPIC, TYPE, timeout=2.0, max_age=1.0)

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        raise NotImplementedError('leg odometry has no place on the globe; {"command": "odometry"} gives its pose')

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        v = (await self._odometry()).twist.twist.linear
        return Vector3(x=float(v.x), y=float(v.y), z=float(v.z))

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        w = (await self._odometry()).twist.twist.angular
        return Vector3(x=math.degrees(float(w.x)), y=math.degrees(float(w.y)), z=math.degrees(float(w.z)))

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        raise NotImplementedError("leg odometry reports no acceleration")

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the X2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        q = (await self._odometry()).pose.pose.orientation
        ox, oy, oz, theta = quat_to_ov((float(q.w), float(q.x), float(q.y), float(q.z)))
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        return MovementSensor.Properties(
            linear_velocity_supported=True,
            angular_velocity_supported=True,
            orientation_supported=True,
            position_supported=False,
            compass_heading_supported=False,
            linear_acceleration_supported=False,
        )

    async def get_accuracy(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Accuracy:
        return MovementSensor.Accuracy()

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        # one message for all three, so they belong to the same instant
        msg = await self._odometry()
        v, w, q = msg.twist.twist.linear, msg.twist.twist.angular, msg.pose.pose.orientation
        ox, oy, oz, theta = quat_to_ov((float(q.w), float(q.x), float(q.y), float(q.z)))
        return {
            "linear_velocity": Vector3(x=float(v.x), y=float(v.y), z=float(v.z)),
            "angular_velocity": Vector3(x=math.degrees(float(w.x)), y=math.degrees(float(w.y)), z=math.degrees(float(w.z))),
            "orientation": Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta),
        }

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "odometry":
            return {"odometry": ros.to_plain(await self._odometry())}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: odometry")
