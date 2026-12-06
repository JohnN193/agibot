"""Movement sensor model for the G2: an IMU, plus chassis odometry from ``Slam.get_odom_info`` if enabled.

The odometry comes from AgiBot's SLAM, which logs "Slam odom is null" on every call when
it isn't running, so it is off unless ``odometry`` is true.
"""

import math
from typing import Any, ClassVar, Dict, Mapping, Optional, Tuple

from typing_extensions import Self
from viam.components.movement_sensor import GeoPoint, MovementSensor, Orientation, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import SensorReading, ValueTypes, struct_to_dict

from . import gdk
from .kinematics import quat_to_ov

IMUS: Dict[str, str] = {
    "chassis": "kImuChassis",
    "chest": "kImuChest",
    "front": "kImuFront",
    "back": "kImuBack",
}


def _xyz(v: Any) -> Tuple[float, float, float]:
    return (float(gdk.get(v, "x", 0.0) or 0.0), float(gdk.get(v, "y", 0.0) or 0.0), float(gdk.get(v, "z", 0.0) or 0.0))


def _quat(q: Any) -> Tuple[float, float, float, float]:
    """GDK quaternion (x, y, z, w attributes) as (w, x, y, z)."""
    x, y, z = _xyz(q)
    return (float(gdk.get(q, "w", 1.0)), x, y, z)


def _unwrap(v: Any, key: str) -> Any:
    """Odometry fields are ROS-style ``pose.pose`` / ``twist.twist``; accept the flat form too."""
    inner = gdk.get(v, key)
    return inner if inner is not None else v


class G2MovementSensor(MovementSensor, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-movementsensor"

    def __init__(self, name: str):
        super().__init__(name)
        self.imu = "chassis"
        self.timeout_ms = 1000.0
        self.odometry = False

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        s = cls(config.name)
        s.reconfigure(config, dependencies)
        return s

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        imu = attrs.get("imu", "chassis")
        if imu not in IMUS:
            raise ValueError(f"imu must be one of {sorted(IMUS)}, got {imu!r}")
        if not isinstance(attrs.get("odometry", False), bool):
            raise ValueError("odometry must be true or false")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.imu = str(attrs.get("imu", "chassis"))
        self.timeout_ms = float(attrs.get("timeout_ms", 1000.0))
        self.odometry = bool(attrs.get("odometry", False))

    async def _odom(self) -> Any:
        if not self.odometry:
            raise NotImplementedError("odometry uses AgiBot's SLAM and is off; set \"odometry\": true to use it")
        odom = await gdk.call("Slam", "get_odom_info")
        if odom is None:
            raise RuntimeError("no odometry from the robot")
        return odom

    async def _imu(self) -> Any:
        data = await gdk.call("Imu", "get_latest_imu", gdk.enum("ImuType", IMUS[self.imu]), self.timeout_ms)
        if data is None:
            raise TimeoutError(f"no {self.imu} IMU data within {self.timeout_ms:.0f} ms")
        return data

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        raise NotImplementedError("odometry is local x/y/z, not GPS; see position_meters in get_readings")

    async def get_linear_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        twist = _unwrap(gdk.get(await self._odom(), "twist"), "twist")
        x, y, z = _xyz(gdk.get(twist, "linear"))
        return Vector3(x=x, y=y, z=z)

    async def get_angular_velocity(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Vector3:
        x, y, z = _xyz(gdk.get(await self._imu(), "angular_velocity"))
        return Vector3(x=math.degrees(x), y=math.degrees(y), z=math.degrees(z))

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        x, y, z = _xyz(gdk.get(await self._imu(), "linear_acceleration"))
        return Vector3(x=x, y=y, z=z)

    async def get_compass_heading(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> float:
        raise NotImplementedError("the G2 has no compass")

    async def get_orientation(self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs) -> Orientation:
        pose = _unwrap(gdk.get(await self._odom(), "pose"), "pose")
        ox, oy, oz, theta = quat_to_ov(_quat(gdk.get(pose, "orientation")))
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        return MovementSensor.Properties(
            linear_velocity_supported=self.odometry,
            angular_velocity_supported=True,
            orientation_supported=self.odometry,
            position_supported=False,
            compass_heading_supported=False,
            linear_acceleration_supported=True,
        )

    async def get_accuracy(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Accuracy:
        return MovementSensor.Accuracy()

    async def get_readings(
        self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        readings: Dict[str, Any] = {}
        if self.odometry:
            odom = await self._odom()
            pose = _unwrap(gdk.get(odom, "pose"), "pose")
            x, y, z = _xyz(gdk.get(pose, "position"))
            readings["position_meters"] = {"x": x, "y": y, "z": z}
            ox, oy, oz, theta = quat_to_ov(_quat(gdk.get(pose, "orientation")))
            readings["orientation"] = Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)
            twist = _unwrap(gdk.get(odom, "twist"), "twist")
            lx, ly, lz = _xyz(gdk.get(twist, "linear"))
            readings["linear_velocity"] = Vector3(x=lx, y=ly, z=lz)
            for key in ("is_stationary", "is_slipping", "loc_confidence", "loc_state", "localization_confidence", "localization_state"):
                value = gdk.get(odom, key)
                if isinstance(value, (bool, int, float, str)):
                    readings[key] = value
        try:
            readings["angular_velocity"] = await self.get_angular_velocity()
            readings["linear_acceleration"] = await self.get_linear_acceleration()
        except Exception as e:  # noqa: BLE001 - odometry is still useful without the IMU
            if not self.odometry:
                raise
            readings["imu_error"] = str(e)
        return readings

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "odom":
            return {"odom": gdk.to_plain(await self._odom())}
        if cmd == "imu":
            return {"imu": gdk.to_plain(await self._imu())}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: odom, imu")
