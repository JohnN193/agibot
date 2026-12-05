"""Lidar model for the G2's lidars, through ``agibot_gdk.Lidar``. Serves point clouds as PCD."""

from typing import Any, ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from typing_extensions import Self
from viam.components.camera import Camera
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk

LIDARS: Dict[str, str] = {
    "front": "kLidarFront",
    "back": "kLidarBack",
    "chest": "kLidarChest",
}

# sensor_msgs/PointField datatypes -> numpy type
_DATATYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def to_pcd(cloud: Any) -> bytes:
    """Convert an ``agibot_gdk`` PointCloud (PointCloud2 layout) to a binary PCD with x, y, z in meters.

    An ``intensity`` field is kept when present. Points with a NaN coordinate are dropped.
    """
    fields = {str(gdk.get(f, "name")): f for f in (gdk.get(cloud, "fields") or [])}
    for axis in ("x", "y", "z"):
        if axis not in fields:
            raise ValueError(f"point cloud has no {axis} field; fields are {sorted(fields)}")
    names = ["x", "y", "z"] + (["intensity"] if "intensity" in fields else [])
    endian = ">" if gdk.get(cloud, "is_bigendian", False) else "<"
    step = int(gdk.get(cloud, "point_step"))
    width = int(gdk.get(cloud, "width"))
    height = int(gdk.get(cloud, "height") or 1)
    row_step = int(gdk.get(cloud, "row_step") or 0) or width * step
    data = bytes(gdk.get(cloud, "data", b""))

    dtype = np.dtype(
        {
            "names": names,
            "formats": [endian + _DATATYPES[int(gdk.get(fields[n], "datatype"))] for n in names],
            "offsets": [int(gdk.get(fields[n], "offset")) for n in names],
            "itemsize": step,
        }
    )
    rows = min(height, len(data) // row_step)
    raw = np.frombuffer(data, dtype=np.uint8, count=rows * row_step).reshape(rows, row_step)
    points = raw[:, : width * step].copy().view(dtype).reshape(-1)
    out = np.empty((len(points), len(names)), dtype="<f4")
    for i, n in enumerate(names):
        out[:, i] = points[n]
    out = out[~np.isnan(out[:, :3]).any(axis=1)]

    count = len(out)
    k = len(names)
    header = (
        "VERSION .7\n"
        f"FIELDS {' '.join(names)}\n"
        f"SIZE {' '.join(['4'] * k)}\n"
        f"TYPE {' '.join(['F'] * k)}\n"
        f"COUNT {' '.join(['1'] * k)}\n"
        f"WIDTH {count}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {count}\n"
        "DATA binary\n"
    )
    return header.encode() + out.tobytes()


class G2Lidar(Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-lidar"

    def __init__(self, name: str):
        super().__init__(name)
        self.lidar = "front"
        self.timeout_ms = 1000.0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        lidar = attrs.get("lidar", "front")
        if lidar not in LIDARS:
            raise ValueError(f"lidar must be one of {sorted(LIDARS)}, got {lidar!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.lidar = str(attrs.get("lidar", "front"))
        self.timeout_ms = float(attrs.get("timeout_ms", 1000.0))

    async def _latest(self) -> Any:
        cloud = await gdk.call("Lidar", "get_latest_pointcloud", gdk.enum("LidarType", LIDARS[self.lidar]), self.timeout_ms)
        if cloud is None:
            raise TimeoutError(f"no point cloud from the {self.lidar} lidar within {self.timeout_ms:.0f} ms")
        return cloud

    async def get_point_cloud(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[bytes, str]:
        cloud = await self._latest()
        return await gdk.run(lambda: to_pcd(cloud)), CameraMimeType.PCD

    async def get_images(
        self,
        *,
        filter_source_names: Optional[Sequence[str]] = None,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        raise NotImplementedError("the lidar has no images; use get_point_cloud")

    async def get_properties(self, *, timeout: Optional[float] = None, **kwargs) -> Camera.Properties:
        return Camera.Properties(supports_pcd=True)

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("command") == "info":
            cloud = await self._latest()
            return {
                "width": gdk.get(cloud, "width"),
                "height": gdk.get(cloud, "height"),
                "point_step": gdk.get(cloud, "point_step"),
                "fields": [gdk.get(f, "name") for f in gdk.get(cloud, "fields") or []],
                "timestamp_ns": gdk.get(cloud, "timestamp_ns"),
            }
        raise NotImplementedError("supported commands: info")
