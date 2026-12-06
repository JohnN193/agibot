"""Camera model for the X2's head cameras (RGB-D color and depth, stereo left and right, rear)."""

import array
import asyncio
import io
from typing import Any, ClassVar, Dict, List, Mapping, NamedTuple, Optional, Sequence, Tuple

from PIL import Image
from typing_extensions import Self
from viam.components.camera import Camera
from viam.logging import getLogger
from viam.media.video import CameraMimeType, NamedImage
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.proto.component.camera import DistortionParameters, IntrinsicParameters
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import ValueTypes, struct_to_dict

from agibot_g2.camera import _uint16, depth_bytes

from . import ros

LOGGER = getLogger(__name__)

PREFIX = "/aima/hal/sensor/"


class Source(NamedTuple):
    image: str  # raw sensor_msgs/Image topic
    compressed: Optional[str]  # sensor_msgs/CompressedImage topic
    info: str  # sensor_msgs/CameraInfo topic
    depth: bool = False


CAMERAS: Dict[str, Source] = {
    "rgbd_color": Source(
        PREFIX + "rgbd_head_front/rgb_image",
        PREFIX + "rgbd_head_front/rgb_image/compressed",
        PREFIX + "rgbd_head_front/rgb_camera_info",
    ),
    "rgbd_depth": Source(PREFIX + "rgbd_head_front/depth_image", None, PREFIX + "rgbd_head_front/depth_camera_info", True),
    "stereo_left": Source(
        PREFIX + "stereo_head_front_left/rgb_image",
        PREFIX + "stereo_head_front_left/rgb_image/compressed",
        PREFIX + "stereo_head_front_left/camera_info",
    ),
    "stereo_right": Source(
        PREFIX + "stereo_head_front_right/rgb_image",
        PREFIX + "stereo_head_front_right/rgb_image/compressed",
        PREFIX + "stereo_head_front_right/camera_info",
    ),
    "rear": Source(
        PREFIX + "rgb_head_rear/rgb_image",
        PREFIX + "rgb_head_rear/rgb_image/compressed",
        PREFIX + "rgb_head_rear/camera_info",
    ),
}
IMAGE_TYPE = "sensor_msgs/msg/Image"
COMPRESSED_TYPE = "sensor_msgs/msg/CompressedImage"
INFO_TYPE = "sensor_msgs/msg/CameraInfo"


class Feed(NamedTuple):
    topic: str
    type_name: str


# RGB-D cameras served as one Viam camera with a "color" and a "depth" source. Each
# stream lists the topics to try in order: the firmware's Orbbec driver first, then
# the x2-depthcam publisher some X2s run instead (JPEG color, PNG 16-bit millimeter depth).
RGBD: Dict[str, Dict[str, List[Feed]]] = {
    "head": {
        "color": [
            Feed(PREFIX + "rgbd_head_front/rgb_image/compressed", COMPRESSED_TYPE),
            Feed("/x2/depthcam/color/compressed", COMPRESSED_TYPE),
        ],
        "depth": [
            Feed(PREFIX + "rgbd_head_front/depth_image", IMAGE_TYPE),
            Feed("/x2/depthcam/depth_raw/png", COMPRESSED_TYPE),
        ],
    },
}
RGBD_INFO = {"head": PREFIX + "rgbd_head_front/rgb_camera_info"}


def convert_depth_png(msg: Any) -> Tuple[bytes, CameraMimeType]:
    """A 16-bit PNG depth CompressedImage (millimeters) as a Viam depth map."""
    pil = Image.open(io.BytesIO(bytes(msg.data)))
    width, height = pil.size
    if pil.mode not in ("I;16", "I;16B", "I;16L", "I"):
        raise ValueError(f"depth PNG is {pil.mode}, not 16-bit")
    mm = [min(65535, max(0, int(v))) for v in pil.getdata()]
    return depth_bytes(width, height, mm), CameraMimeType.VIAM_RAW_DEPTH


def convert_image(msg: Any, jpeg_quality: int = 85) -> Tuple[bytes, CameraMimeType]:
    """A sensor_msgs/Image as JPEG, or as a Viam depth map for 16-bit (millimeter) depth."""
    enc = str(msg.encoding).lower()
    width, height = int(msg.width), int(msg.height)
    step = int(getattr(msg, "step", 0) or 0)
    data = bytes(msg.data)
    big = bool(getattr(msg, "is_bigendian", False))
    if enc in ("16uc1", "mono16"):
        row = width * 2
        if step and step != row:
            data = b"".join(data[r * step : r * step + row] for r in range(height))
        return depth_bytes(width, height, _uint16(data, big)), CameraMimeType.VIAM_RAW_DEPTH
    if enc == "32fc1":
        meters = array.array("f")
        meters.frombytes(data[: len(data) - len(data) % 4])
        mm = [0 if v != v else min(65535, max(0, int(v * 1000))) for v in meters]
        return depth_bytes(width, height, mm), CameraMimeType.VIAM_RAW_DEPTH
    modes = {"rgb8": ("RGB", "RGB", 3), "bgr8": ("RGB", "BGR", 3), "mono8": ("L", "L", 1), "rgba8": ("RGBA", "RGBA", 4)}
    if enc not in modes:
        raise ValueError(f"unsupported image encoding {msg.encoding!r}")
    mode, raw, channels = modes[enc]
    pil = Image.frombytes(mode, (width, height), data, "raw", raw, step or width * channels)
    if pil.mode == "RGBA":
        pil = pil.convert("RGB")
    out = io.BytesIO()
    pil.save(out, format="JPEG", quality=jpeg_quality)
    return out.getvalue(), CameraMimeType.JPEG


def convert_compressed(msg: Any) -> Tuple[bytes, CameraMimeType]:
    fmt = str(msg.format).lower()
    data = bytes(msg.data)
    if "png" in fmt:
        return data, CameraMimeType.PNG
    if "jpeg" in fmt or "jpg" in fmt or data[:2] == b"\xff\xd8":
        return data, CameraMimeType.JPEG
    raise ValueError(f"unsupported compressed image format {msg.format!r}")


def _captured_at(msg: Any, meta: ResponseMetadata) -> None:
    stamp = getattr(getattr(msg, "header", None), "stamp", None)
    if stamp is None:
        return
    ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    if ns > 0:
        meta.captured_at.FromNanoseconds(ns)


class X2Camera(Camera, EasyResource):
    MODEL: ClassVar[Any] = "viam:agibot:x2-camera"

    def __init__(self, name: str):
        super().__init__(name)
        self.camera = "rgbd_color"
        self.source = CAMERAS[self.camera]
        self.rgbd: Optional[Dict[str, List[Feed]]] = None
        self.compressed = True
        self.jpeg_quality = 85
        self.timeout_s = 2.0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        c = cls(config.name)
        c.reconfigure(config, dependencies)
        return c

    @classmethod
    def validate_config(cls, config: ComponentConfig):
        attrs = struct_to_dict(config.attributes)
        camera = attrs.get("camera", "rgbd_color")
        if camera not in CAMERAS and camera not in RGBD:
            raise ValueError(f"camera must be one of {sorted(set(CAMERAS) | set(RGBD))}, got {camera!r}")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.camera = str(attrs.get("camera", "rgbd_color"))
        self.rgbd = RGBD.get(self.camera)
        if self.rgbd is not None:
            self.source = Source(
                self.rgbd["color"][0].topic, self.rgbd["color"][0].topic, RGBD_INFO[self.camera]
            )
        else:
            self.source = CAMERAS[self.camera]
        self.compressed = bool(attrs.get("compressed", True)) and self.source.compressed is not None
        self.jpeg_quality = int(attrs.get("jpeg_quality", 85))
        self.timeout_s = float(attrs.get("timeout_ms", 2000)) / 1000.0

    async def _frame(self) -> Tuple[Any, bool]:
        if self.compressed:
            assert self.source.compressed is not None
            return await ros.latest(self.source.compressed, COMPRESSED_TYPE, self.timeout_s, max_age=1.0), True
        return await ros.latest(self.source.image, IMAGE_TYPE, self.timeout_s, max_age=1.0), False

    async def get_images(
        self,
        *,
        filter_source_names: Optional[Sequence[str]] = None,
        extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs,
    ) -> Tuple[List[NamedImage], ResponseMetadata]:
        if self.rgbd is not None:
            return await self._rgbd_images(filter_source_names)
        if filter_source_names and self.camera not in filter_source_names:
            return [], ResponseMetadata()
        msg, compressed = await self._frame()
        if compressed:
            data, mime = convert_compressed(msg)
        else:
            data, mime = await asyncio.to_thread(lambda: convert_image(msg, self.jpeg_quality))
        meta = ResponseMetadata()
        _captured_at(msg, meta)
        return [NamedImage(self.camera, data, mime)], meta

    async def _stream(self, stream: str) -> Tuple[Any, Feed]:
        """The freshest message among the stream's feeds; subscribes to all of them."""
        assert self.rgbd is not None
        feeds = self.rgbd[stream]
        deadline = asyncio.get_running_loop().time() + self.timeout_s
        while True:
            for feed in feeds:
                msg = ros.peek(feed.topic, feed.type_name, max_age=1.0)
                if msg is not None:
                    return msg, feed
            if asyncio.get_running_loop().time() >= deadline:
                topics = ", ".join(f.topic for f in feeds)
                raise TimeoutError(f"no {self.camera} {stream} image within {self.timeout_s:.1f}s on any of: {topics}")
            await asyncio.sleep(0.02)

    async def _rgbd_images(self, filter_source_names: Optional[Sequence[str]]) -> Tuple[List[NamedImage], ResponseMetadata]:
        wanted = [s for s in ("color", "depth") if not filter_source_names or s in filter_source_names]
        images: List[NamedImage] = []
        meta = ResponseMetadata()
        errors = []
        for stream in wanted:
            try:
                msg, feed = await self._stream(stream)
            except TimeoutError as e:
                errors.append(str(e))
                continue
            if feed.type_name == COMPRESSED_TYPE:
                if stream == "depth":
                    data, mime = await asyncio.to_thread(convert_depth_png, msg)
                else:
                    data, mime = convert_compressed(msg)
            else:
                data, mime = await asyncio.to_thread(lambda m=msg: convert_image(m, self.jpeg_quality))
            if not images:
                _captured_at(msg, meta)
            images.append(NamedImage(stream, data, mime))
        if not images and errors:
            raise TimeoutError("; ".join(errors))
        return images, meta

    async def get_point_cloud(
        self, *, extra: Optional[Dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Tuple[bytes, str]:
        raise NotImplementedError("use the x2-lidar model for point clouds")

    async def _info(self) -> Any:
        # Camera info is published at 1 Hz on most cameras.
        return await ros.latest(self.source.info, INFO_TYPE, timeout=max(self.timeout_s, 2.5))

    async def get_properties(self, *, timeout: Optional[float] = None, **kwargs) -> Camera.Properties:
        if self.rgbd is not None:
            mimes = [CameraMimeType.JPEG, CameraMimeType.VIAM_RAW_DEPTH]
        else:
            mimes = [CameraMimeType.VIAM_RAW_DEPTH if self.source.depth else CameraMimeType.JPEG]
        props = Camera.Properties(supports_pcd=False, mime_types=mimes)
        try:
            info = await self._info()
            k = list(info.k)
            props.intrinsic_parameters.CopyFrom(
                IntrinsicParameters(
                    width_px=int(info.width),
                    height_px=int(info.height),
                    focal_x_px=k[0],
                    focal_y_px=k[4],
                    center_x_px=k[2],
                    center_y_px=k[5],
                )
            )
            d = [float(v) for v in info.d]
            if d:
                props.distortion_parameters.CopyFrom(DistortionParameters(model=str(info.distortion_model), parameters=d))
        except Exception as e:  # noqa: BLE001 - properties are best effort
            LOGGER.debug("camera properties: %s", e)
        return props

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "info":
            topics: Any = self.source._asdict()
            if self.rgbd is not None:
                topics = {s: [f.topic for f in feeds] for s, feeds in self.rgbd.items()}
            try:
                info = ros.to_plain(await self._info())
            except TimeoutError as e:
                info = str(e)
            return {"camera": self.camera, "topics": topics, "camera_info": info}
        raise NotImplementedError(f"unknown command {cmd!r}; supported: info")
