"""Shared ROS 2 access for the X2 models.

The X2's AimDK is a set of ROS 2 topics and services (``aimdk_msgs``). The
module makes one ``rclpy`` node per process, spins it in a background thread,
and keeps the latest message of every topic a component subscribes to.

``rclpy`` and ``aimdk_msgs`` are imported on first use, so the G2 models still
load on robots without ROS. Tests swap in a fake with :func:`reset_for_tests`.
"""

import asyncio
import importlib
import os
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from viam.logging import getLogger

LOGGER = getLogger(__name__)

NODE_NAME = "viam_agibot_x2"


class RosUnavailableError(RuntimeError):
    pass


class RclpyBackend:
    """The real backend: one rclpy node spun by a multi-threaded executor."""

    def __init__(self):
        try:
            import rclpy
            from rclpy.executors import MultiThreadedExecutor
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        except ImportError as e:
            raise RosUnavailableError(
                f"cannot import rclpy: {e}. The X2 models need ROS 2 Humble and the AimDK workspace "
                "sourced; run viam-server in the aimdk-dev container or on a PC set up for the AimDK (see the README)."
            ) from e
        self._rclpy = rclpy
        node_name = os.environ.get("AIMDK_NODE_NAME", NODE_NAME)
        # From X2 firmware v1.2 PC1 runs a Fast DDS discovery server and its nodes only
        # discover through it (ROS_DISCOVERY_SERVER), while PC2's sensor apps (cameras,
        # lidar) may still use multicast discovery. A participant can't do both, so with
        # ROS_DISCOVERY_SERVER set the module also makes a second node in its own context
        # without it, subscribes on both, and publishes and calls services on the first.
        # Fast DDS reads ROS_DISCOVERY_SERVER when each participant is created.
        self._local_node = None
        server = os.environ.get("ROS_DISCOVERY_SERVER", "")
        if server and os.environ.get("AIMDK_LOCAL_DISCOVERY", "1") != "0":
            from rclpy.context import Context

            os.environ.pop("ROS_DISCOVERY_SERVER", None)
            try:
                ctx = Context()
                rclpy.init(args=[], context=ctx)
                self._local_node = rclpy.create_node(node_name + "_local", context=ctx)
            except Exception as e:  # noqa: BLE001 - the discovery-server node still works
                LOGGER.warning("could not make the local-discovery ROS node: %s", e)
            finally:
                os.environ["ROS_DISCOVERY_SERVER"] = server
        if not rclpy.ok():
            rclpy.init(args=[])
        self.node = rclpy.create_node(node_name)
        # Sensor-data QoS (best effort, volatile) is compatible with every AimDK publisher,
        # whether it publishes reliable or best effort, volatile or transient local.
        self._sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._lock = threading.Lock()
        self._latest: Dict[str, Tuple[Any, float]] = {}
        self._subs: Dict[str, Any] = {}
        self._pubs: Dict[str, Any] = {}
        self._clients: Dict[str, Any] = {}
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, args=(self._executor,), name="aimdk-ros", daemon=True)
        self._thread.start()
        if self._local_node is not None:
            local_exec = MultiThreadedExecutor(num_threads=2, context=self._local_node.context)
            local_exec.add_node(self._local_node)
            self._local_executor = local_exec
            threading.Thread(target=self._spin, args=(local_exec,), name="aimdk-ros-local", daemon=True).start()
            LOGGER.info("ROS discovery: %s for PC1, plus local multicast discovery", server)

    def _nodes(self) -> list:
        return [self.node] + ([self._local_node] if self._local_node is not None else [])

    @staticmethod
    def _spin(executor: Any) -> None:
        try:
            executor.spin()
        except Exception as e:  # noqa: BLE001 - log and let the module keep serving
            LOGGER.error("ROS executor stopped: %s", e)

    @staticmethod
    def resolve(type_name: str) -> Any:
        """``"aimdk_msgs/msg/McCommonState"`` -> the message class."""
        pkg, kind, name = type_name.split("/")
        return getattr(importlib.import_module(f"{pkg}.{kind}"), name)

    def new(self, type_name: str) -> Any:
        if type_name.endswith(".Request"):
            return self.resolve(type_name[: -len(".Request")]).Request()
        return self.resolve(type_name)()

    def subscribe(self, topic: str, type_name: str) -> None:
        with self._lock:
            if topic in self._subs:
                return

            def store(msg: Any, topic: str = topic) -> None:
                self._latest[topic] = (msg, time.monotonic())

            LOGGER.info("subscribing to %s", topic)
            cls = self.resolve(type_name)
            self._subs[topic] = [n.create_subscription(cls, topic, store, self._sub_qos) for n in self._nodes()]

    def latest(self, topic: str) -> Optional[Tuple[Any, float]]:
        return self._latest.get(topic)

    def publish(self, topic: str, type_name: str, msg: Any) -> None:
        with self._lock:
            pub = self._pubs.get(topic)
            if pub is None:
                pub = self.node.create_publisher(self.resolve(type_name), topic, 10)
                self._pubs[topic] = pub
        pub.publish(msg)

    def graph(self) -> Dict[str, Any]:
        """Topics, services and nodes this node can see; needs no aimdk_msgs."""
        topics: Dict[str, Any] = {}
        services: Dict[str, Any] = {}
        nodes = set()
        for node in self._nodes():
            for name, types in node.get_topic_names_and_types():
                topics[name] = sorted(set(topics.get(name, [])) | set(types))
            for name, types in node.get_service_names_and_types():
                services[name] = sorted(set(services.get(name, [])) | set(types))
            nodes.update(f"{ns.rstrip('/')}/{n}" for n, ns in node.get_node_names_and_namespaces())
        return {"topics": topics, "services": services, "nodes": sorted(nodes)}

    def stamp(self, header: Any) -> None:
        header.stamp = self.node.get_clock().now().to_msg()

    def call(self, service: str, type_name: str, request: Any, attempts: int, attempt_timeout: float) -> Any:
        with self._lock:
            client = self._clients.get(service)
            if client is None:
                client = self.node.create_client(self.resolve(type_name), service)
                self._clients[service] = client
        if not client.wait_for_service(timeout_sec=max(2.0, attempt_timeout)):
            raise TimeoutError(f"service {service} is not available")
        # Cross-host ROS services drop requests, so retry like the AimDK examples do.
        for _ in range(attempts):
            _stamp_request(self, request)
            done = threading.Event()
            future = client.call_async(request)
            future.add_done_callback(lambda _f, ev=done: ev.set())
            if done.wait(attempt_timeout):
                return future.result()
            future.cancel()
        raise TimeoutError(f"no answer from {service} after {attempts} tries")


def _stamp_request(backend: Any, request: Any) -> None:
    for path in (("request", "header"), ("header",)):
        obj = request
        try:
            for p in path:
                obj = getattr(obj, p)
            backend.stamp(obj)
            return
        except AttributeError:
            continue


_lock = threading.Lock()
_backend: Any = None


def backend() -> Any:
    global _backend
    with _lock:
        if _backend is None:
            _backend = RclpyBackend()
        return _backend


def reset_for_tests(fake: Any = None) -> None:
    global _backend
    with _lock:
        _backend = fake


def new(type_name: str) -> Any:
    return backend().new(type_name)


def environment() -> Dict[str, Any]:
    """What the module process sees of ROS and the AimDK, for diagnosing setup."""
    keys = (
        "ROS_DISTRO",
        "ROS_DOMAIN_ID",
        "RMW_IMPLEMENTATION",
        "CYCLONEDDS_URI",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "ROS_LOCALHOST_ONLY",
        "ROS_DISCOVERY_SERVER",
        "AMENT_PREFIX_PATH",
        "AIMDK_SETUP_FOUND",
        "AIMDK_SETUP_CANDIDATES",
        "HOME",
        "USER",
    )
    env: Dict[str, Any] = {k: os.environ.get(k, "") for k in keys}
    try:
        importlib.import_module("aimdk_msgs.msg")
        env["aimdk_msgs"] = "importable"
    except ImportError as e:
        env["aimdk_msgs"] = f"not importable: {e}"
    return env


def publish(topic: str, type_name: str, msg: Any) -> None:
    backend().publish(topic, type_name, msg)


def stamp(header: Any) -> None:
    """Set header.stamp to now. Motion control drops commands whose stamp is too old,
    which includes a zero stamp, so every command stream must carry the current time."""
    backend().stamp(header)


def peek(topic: str, type_name: str, max_age: Optional[float] = None) -> Optional[Any]:
    """The latest message on ``topic`` without waiting, or None. Subscribes on first use."""
    b = backend()
    b.subscribe(topic, type_name)
    got = b.latest(topic)
    if got is None:
        return None
    msg, at = got
    if max_age is not None and time.monotonic() - at > max_age:
        return None
    return msg


def wait_latest(topic: str, type_name: str, timeout: float = 2.0, max_age: Optional[float] = None) -> Any:
    """The latest message on ``topic``, waiting up to ``timeout`` seconds for one (blocking)."""
    deadline = time.monotonic() + timeout
    while True:
        msg = peek(topic, type_name, max_age)
        if msg is not None:
            return msg
        if time.monotonic() >= deadline:
            age = "" if max_age is None else f" newer than {max_age:.1f}s"
            raise TimeoutError(f"no message{age} on {topic} within {timeout:.1f}s; is the robot publishing it?")
        time.sleep(0.02)


async def latest(topic: str, type_name: str, timeout: float = 2.0, max_age: Optional[float] = None) -> Any:
    msg = peek(topic, type_name, max_age)
    if msg is not None:
        return msg
    return await asyncio.to_thread(wait_latest, topic, type_name, timeout, max_age)


def call_sync(service: str, type_name: str, build: Callable[[Any], None], attempts: int = 8, attempt_timeout: float = 0.5) -> Any:
    b = backend()
    req = b.new(type_name + ".Request")
    build(req)
    return b.call(service, type_name, req, attempts, attempt_timeout)


async def call(service: str, type_name: str, build: Callable[[Any], None], attempts: int = 8, attempt_timeout: float = 0.5) -> Any:
    return await asyncio.to_thread(call_sync, service, type_name, build, attempts, attempt_timeout)


def to_plain(obj: Any, depth: int = 0) -> Any:
    """Convert a ROS message into JSON-friendly values."""
    if depth > 8:
        return str(obj)
    if obj is None or isinstance(obj, (bool, int, float, str)):
        return obj
    if isinstance(obj, (bytes, bytearray)):
        return f"<{len(obj)} bytes>"
    if isinstance(obj, dict):
        return {str(k): to_plain(v, depth + 1) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)) or type(obj).__name__ in ("array", "ndarray"):
        return [to_plain(v, depth + 1) for v in list(obj)]
    fields = getattr(obj, "get_fields_and_field_types", None)
    names = list(fields().keys()) if callable(fields) else [k for k in vars(obj) if not k.startswith("_")]
    return {n: to_plain(getattr(obj, n, None), depth + 1) for n in names}
