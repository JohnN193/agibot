"""Lidar model for the G2's lidars, through ``agibot_gdk.Lidar``. Serves point clouds as PCD."""

import asyncio
import io
from typing import Any, ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from PIL import Image
from typing_extensions import Self
from viam.components.camera import Camera
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from . import gdk
from .camera import EPOCH_2001_NS

LIDARS: Dict[str, str] = {
    "front": "kLidarFront",
    "back": "kLidarBack",
    "chest": "kLidarChest",
}

# sensor_msgs/PointField datatypes -> numpy type
_DATATYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def to_points(cloud: Any) -> Tuple[np.ndarray, List[str]]:
    """Unpack an ``agibot_gdk`` PointCloud (PointCloud2 layout) into an (N, k) float32 array.

    Columns are x, y, z in meters, plus ``intensity`` when present. Points with a NaN coordinate are dropped.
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
    rows = min(height, len(data) // row_step) if row_step else 0
    raw = np.frombuffer(data, dtype=np.uint8, count=rows * row_step).reshape(rows, row_step)
    points = raw[:, : width * step].copy().view(dtype).reshape(-1)
    out = np.empty((len(points), len(names)), dtype="<f4")
    for i, n in enumerate(names):
        out[:, i] = points[n]
    return out[~np.isnan(out[:, :3]).any(axis=1)], names


def to_pcd(cloud: Any) -> bytes:
    """Convert an ``agibot_gdk`` PointCloud to a binary PCD with x, y, z in meters (and intensity when present)."""
    out, names = to_points(cloud)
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


# --- 2D projections, so GetImages has something to show ---

PROJECTIONS = ("top", "panorama")


def _turbo(t: np.ndarray) -> np.ndarray:
    """Google's polynomial approximation of the Turbo colormap. ``t`` in [0, 1] -> (N, 3) uint8."""
    t = np.clip(t, 0.0, 1.0)[:, None]
    r = np.array([0.13572138, 4.61539260, -42.66032258, 132.13108234, -152.94239396, 59.28637943])
    g = np.array([0.09140261, 2.19418839, 4.84296658, -14.18503333, 4.27729857, 2.82956604])
    b = np.array([0.10667330, 12.64194608, -60.58204836, 110.36276771, -89.90310912, 27.34824973])
    powers = t ** np.arange(6)
    rgb = np.stack([powers @ r, powers @ g, powers @ b], axis=1)
    return (np.clip(rgb, 0, 1) * 255).astype(np.uint8)


def _normalize(v: np.ndarray) -> np.ndarray:
    if len(v) == 0:
        return v
    lo, hi = np.percentile(v, 2), np.percentile(v, 98)
    return (v - lo) / max(hi - lo, 1e-6)


def project_top(points: np.ndarray, size_px: int = 640, range_m: float = 10.0) -> np.ndarray:
    """Bird's-eye view centered on the lidar: forward (+x) is up, left (+y) is left, color is height.

    Covers ``range_m`` meters in every direction. Returns an RGB array of shape (size_px, size_px, 3).
    """
    img = np.zeros((size_px, size_px, 3), dtype=np.uint8)
    res = 2.0 * range_m / size_px
    c = size_px / 2.0
    rows = (c - points[:, 0] / res).astype(np.int64)
    cols = (c - points[:, 1] / res).astype(np.int64)
    keep = (rows >= 0) & (rows < size_px) & (cols >= 0) & (cols < size_px)
    rows, cols, z = rows[keep], cols[keep], points[keep, 2]
    order = np.argsort(z)  # draw low to high so the highest point in a pixel wins
    rows, cols, colors = rows[order], cols[order], _turbo(_normalize(z))[order]
    for dr in (0, 1):  # 2x2 dots so a sparse scan is still readable
        for dc in (0, 1):
            img[np.minimum(rows + dr, size_px - 1), np.minimum(cols + dc, size_px - 1)] = colors
    # the lidar itself: a small white cross
    i = int(c)
    img[max(i - 6, 0) : i + 7, i] = 255
    img[i, max(i - 6, 0) : i + 7] = 255
    return img


def project_panorama(points: np.ndarray, width_px: int = 1024, height_px: int = 256) -> np.ndarray:
    """Spherical range image: azimuth across (behind on both edges, forward in the middle), elevation up,
    color is distance (near is red, far is blue). Rows span the scan's own elevation range."""
    img = np.zeros((height_px, width_px, 3), dtype=np.uint8)
    if len(points) == 0:
        return img
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    rng = np.sqrt(x * x + y * y + z * z)
    ok = rng > 1e-3
    x, y, z, rng = x[ok], y[ok], z[ok], rng[ok]
    if len(rng) == 0:
        return img
    az = np.arctan2(y, x)  # 0 forward, + left
    el = np.arcsin(np.clip(z / rng, -1, 1))
    lo, hi = float(el.min()), float(el.max())
    cols = ((np.pi - az) / (2 * np.pi) * width_px).astype(np.int64) % width_px
    rows = ((hi - el) / max(hi - lo, 1e-6) * (height_px - 1)).astype(np.int64)
    order = np.argsort(-rng)  # draw far to near so the nearest return in a pixel wins
    rows, cols, colors = rows[order], cols[order], _turbo(1.0 - _normalize(rng))[order]
    for dr in (0, 1):  # 2x2 dots: a scan only hits a fraction of the pixels
        for dc in (0, 1):
            img[np.minimum(rows + dr, height_px - 1), (cols + dc) % width_px] = colors
    return img


def to_jpeg(img: np.ndarray, quality: int = 85) -> bytes:
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def project(points: np.ndarray, projection: str, size_px: int = 640, range_m: float = 10.0) -> bytes:
    if projection == "top":
        return to_jpeg(project_top(points, size_px, range_m))
    if projection == "panorama":
        return to_jpeg(project_panorama(points, size_px, max(size_px // 4, 1)))
    raise ValueError(f"projection must be one of {PROJECTIONS}, got {projection!r}")


async def lidar_images(cloud: Any, source: str, filter_source_names: Optional[Sequence[str]], size_px: int, range_m: float):
    """GetImages for a lidar: one JPEG per projection, named ``<source>-top`` and ``<source>-panorama``."""
    wanted = [p for p in PROJECTIONS if not filter_source_names or f"{source}-{p}" in filter_source_names]
    if not wanted:
        return []

    def work():
        points, _ = to_points(cloud)
        return [NamedImage(f"{source}-{p}", project(points, p, size_px, range_m), CameraMimeType.JPEG) for p in wanted]

    return await asyncio.to_thread(work)


class G2Lidar(Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:g2-lidar"

    def __init__(self, name: str):
        super().__init__(name)
        self.lidar = "front"
        self.timeout_ms = 1000.0
        self.image_size_px = 640
        self.image_range_m = 10.0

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
        if int(attrs.get("image_size_px", 640)) < 16:
            raise ValueError("image_size_px must be at least 16")
        if float(attrs.get("image_range_m", 10.0)) <= 0:
            raise ValueError("image_range_m must be positive")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.lidar = str(attrs.get("lidar", "front"))
        self.timeout_ms = float(attrs.get("timeout_ms", 1000.0))
        self.image_size_px = int(attrs.get("image_size_px", 640))
        self.image_range_m = float(attrs.get("image_range_m", 10.0))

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
        cloud = await self._latest()
        images = await lidar_images(cloud, self.lidar, filter_source_names, self.image_size_px, self.image_range_m)
        meta = ResponseMetadata()
        ts = int(gdk.get(cloud, "timestamp_ns", 0) or 0)
        if ts > EPOCH_2001_NS:  # the GDK may stamp with a monotonic clock; that is not a capture time
            meta.captured_at.FromNanoseconds(ts)
        return images, meta

    async def get_properties(self, *, timeout: Optional[float] = None, **kwargs) -> Camera.Properties:
        return Camera.Properties(supports_pcd=True, mime_types=[CameraMimeType.JPEG])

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
        # Say "not implemented" in words: the type name doesn't survive gRPC, and nav-stack's SLAM
        # probes lidars with get_laser_scan and only falls back to get_point_cloud for good when the
        # error text says so.
        raise NotImplementedError(f"command {command.get('command')!r} not implemented; supported commands: info")
