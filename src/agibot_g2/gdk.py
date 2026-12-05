"""Shared access to the AgiBot GDK (``agibot_gdk``).

The GDK talks DDS to the robot's controllers. Each interface object
(``RobotBody``, ``MotionControl``, ``Camera``...) needs a moment after
construction before it has data, so this module creates each one once per
process, on first use, and every component shares it.

GDK calls block, so components call them through :func:`call`, which runs them
in a worker thread.
"""

import asyncio
import importlib
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional

from viam.logging import getLogger

LOGGER = getLogger(__name__)

# Seconds to wait after constructing each interface, per the GDK docs.
_INIT_WAIT = {
    "RobotBody": 1.0,
    "MotionControl": 1.0,
    "Imu": 2.0,
    "Camera": 3.0,
    "Lidar": 1.0,
    "Slam": 1.0,
    "Pnc": 1.0,
    "Map": 1.0,
}

_lock = threading.Lock()
_module: Any = None
_interfaces: Dict[str, Any] = {}


class GdkUnavailableError(RuntimeError):
    pass


def sdk() -> Any:
    """Return the ``agibot_gdk`` module, importing it on first use."""
    global _module
    if _module is None:
        name = os.environ.get("AGIBOT_GDK_MODULE", "agibot_gdk")
        try:
            _module = importlib.import_module(name)
        except ImportError as e:
            raise GdkUnavailableError(
                f"cannot import {name}: {e}. Run the module on the G2 (or a PC with the GDK installed) "
                "and make sure the GDK env.sh is found; see the README."
            ) from e
    return _module


def interface(name: str) -> Any:
    """Return the shared GDK interface object ``agibot_gdk.<name>()``."""
    with _lock:
        obj = _interfaces.get(name)
        if obj is None:
            mod = sdk()
            LOGGER.info("creating agibot_gdk.%s", name)
            obj = getattr(mod, name)()
            wait = float(os.environ.get("AGIBOT_GDK_INIT_WAIT", _INIT_WAIT.get(name, 1.0)))
            if wait > 0:
                time.sleep(wait)
            _interfaces[name] = obj
        return obj


async def call(name: str, method: str, *args: Any) -> Any:
    """Call ``agibot_gdk.<name>().<method>(*args)`` in a worker thread."""

    def run() -> Any:
        return getattr(interface(name), method)(*args)

    return await asyncio.to_thread(run)


async def run(fn: Callable[[], Any]) -> Any:
    return await asyncio.to_thread(fn)


def reset_for_tests(module: Optional[Any] = None) -> None:
    global _module
    with _lock:
        _interfaces.clear()
        _module = module


def get(obj: Any, key: str, default: Any = None) -> Any:
    """Read ``key`` from a GDK result that may be a dict or an object."""
    if obj is None:
        return default
    if isinstance(obj, dict):
        return obj.get(key, default)
    return getattr(obj, key, default)


def to_plain(obj: Any, depth: int = 0) -> Any:
    """Convert a GDK result (dicts, pybind objects, lists) into JSON-friendly values."""
    if depth > 8:
        return str(obj)
    if obj is None or isinstance(obj, (bool, int, float, str)):
        return obj
    if isinstance(obj, (bytes, bytearray)):
        return f"<{len(obj)} bytes>"
    if isinstance(obj, dict):
        return {str(k): to_plain(v, depth + 1) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_plain(v, depth + 1) for v in obj]
    if hasattr(obj, "name") and hasattr(obj, "value") and type(obj).__name__.endswith("Type"):
        return str(obj.name)
    attrs = [a for a in dir(obj) if not a.startswith("_")]
    out = {}
    for a in attrs:
        try:
            v = getattr(obj, a)
        except Exception:  # noqa: BLE001 - pybind properties can throw
            continue
        if callable(v):
            continue
        out[a] = to_plain(v, depth + 1)
    if not out:
        return str(obj)
    return out


def joint_states(state: Any) -> Dict[str, Dict[str, float]]:
    """Parse ``RobotBody.get_state("body_joint_states")`` into ``{name: {position, velocity, effort}}``.

    The GDK returns ``{"nums": n, "states": [{"name", "position", "velocity", "effort"}, ...]}``.
    A ROS-style ``{"name": [...], "position": [...]}`` layout is accepted too.
    """
    out: Dict[str, Dict[str, float]] = {}
    states = get(state, "states")
    if states is not None:
        for s in states:
            name = get(s, "name")
            if name is None:
                continue
            out[str(name)] = {
                "position": float(get(s, "position", 0.0) or 0.0),
                "velocity": float(get(s, "velocity", 0.0) or 0.0),
                "effort": float(get(s, "effort", 0.0) or 0.0),
            }
        return out
    names: List[Any] = get(state, "name") or []
    for i, name in enumerate(names):
        row = {}
        for key in ("position", "velocity", "effort"):
            values = get(state, key) or []
            row[key] = float(values[i]) if i < len(values) else 0.0
        out[str(name)] = row
    return out


async def read_joint_states() -> Dict[str, Dict[str, float]]:
    return joint_states(await call("RobotBody", "get_state", "body_joint_states"))


def enum(enum_name: str, member: str) -> Any:
    """Return ``agibot_gdk.<enum_name>.<member>``."""
    e = getattr(sdk(), enum_name)
    try:
        return getattr(e, member)
    except AttributeError as err:
        valid = [m for m in dir(e) if m.startswith("k")]
        raise ValueError(f"unknown {enum_name} {member!r}; valid: {valid}") from err
