"""Helpers for the GDK's planning and control (``Pnc``) navigation tasks."""

import asyncio
import math
import time
from typing import Any, Dict, Optional

from . import gdk

# PNCTaskState.state values from the GDK docs.
TASK_STATES: Dict[int, str] = {
    0: "idle",
    1: "starting",
    2: "running",
    3: "pausing",
    4: "paused",
    5: "restoring",
    6: "canceling",
    7: "cancelled",
    8: "failure",
    9: "success",
}
ACTIVE_STATES = {1, 2, 3, 4, 5, 6}
# States Pnc.cancel_task accepts: running and paused.
CANCELLABLE_STATES = {2, 4}
TASK_TYPES = {0: "idle", 1: "normal_navigation", 2: "remote_control"}


def yaw_quat(yaw_rad: float) -> Dict[str, float]:
    return {"x": 0.0, "y": 0.0, "z": math.sin(yaw_rad / 2), "w": math.cos(yaw_rad / 2)}


def quat_yaw(q: Any) -> float:
    x, y, z, w = (float(gdk.get(q, k, 0.0 if k != "w" else 1.0) or 0.0) for k in ("x", "y", "z", "w"))
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def navi_req(x: float, y: float, z: float, orientation: Dict[str, float]) -> Any:
    req = gdk.sdk().NaviReq()
    req.target.position.x = float(x)
    req.target.position.y = float(y)
    req.target.position.z = float(z)
    req.target.orientation.x = float(orientation["x"])
    req.target.orientation.y = float(orientation["y"])
    req.target.orientation.z = float(orientation["z"])
    req.target.orientation.w = float(orientation["w"])
    if hasattr(req, "timestamp_ns"):
        req.timestamp_ns = time.time_ns()
    return req


async def task_state() -> Dict[str, Any]:
    st = await gdk.call("Pnc", "get_task_state")
    state = int(gdk.get(st, "state", 0) or 0)
    task_type = gdk.get(st, "type")
    return {
        "task_id": gdk.get(st, "task_id", gdk.get(st, "id")),
        "state": state,
        "state_name": TASK_STATES.get(state, "unknown"),
        "type": task_type,
        "type_name": TASK_TYPES.get(int(task_type), "unknown") if isinstance(task_type, int) else None,
        "message": gdk.get(st, "message", ""),
    }


async def relative_move(dx: float, dy: float, dyaw: float) -> None:
    """Start a move by (dx, dy) meters and dyaw radians in the robot's own frame.

    Uses ``Pnc.relative_move`` when the GDK has it; otherwise turns the offset into
    a target in the odometry frame and uses ``Pnc.normal_navi``.
    """
    pnc = gdk.interface("Pnc")
    if hasattr(pnc, "relative_move"):
        await gdk.call("Pnc", "relative_move", navi_req(dx, dy, 0.0, yaw_quat(dyaw)))
        return
    odom = await gdk.call("Slam", "get_odom_info")
    pose = gdk.get(gdk.get(odom, "pose"), "pose") or gdk.get(odom, "pose")
    pos = gdk.get(pose, "position")
    yaw = quat_yaw(gdk.get(pose, "orientation"))
    x = float(gdk.get(pos, "x", 0.0)) + dx * math.cos(yaw) - dy * math.sin(yaw)
    y = float(gdk.get(pos, "y", 0.0)) + dx * math.sin(yaw) + dy * math.cos(yaw)
    await gdk.call("Pnc", "normal_navi", navi_req(x, y, float(gdk.get(pos, "z", 0.0)), yaw_quat(yaw + dyaw)))


async def wait_for_task(
    timeout_s: float,
    previous: Optional[Dict[str, Any]] = None,
    start_timeout_s: float = 5.0,
    poll_s: float = 0.2,
    cancelled: Optional[Any] = None,
) -> Dict[str, Any]:
    """Wait for the navigation task started after ``previous`` (a task_state()) to finish.

    Raises if it fails or is cancelled.
    """
    start = time.monotonic()
    seen_active = False
    while True:
        st = await task_state()
        stale = (
            not seen_active
            and previous is not None
            and st["task_id"] is not None
            and st["task_id"] == previous.get("task_id")
            and st["state"] == previous.get("state")
        )
        if stale:
            pass
        elif st["state"] in ACTIVE_STATES:
            seen_active = True
        elif st["state"] == 9:
            return st
        elif st["state"] in (7, 8):
            raise RuntimeError(f"navigation task {st['state_name']}: {st['message']}")
        elif st["state"] == 0 and seen_active:
            return st
        elapsed = time.monotonic() - start
        if not seen_active and elapsed > start_timeout_s:
            raise RuntimeError(f"navigation task never started (state {st['state_name']}: {st['message']})")
        if elapsed > timeout_s:
            raise TimeoutError(f"navigation task did not finish in {timeout_s:.0f}s")
        if cancelled is not None and cancelled():
            raise RuntimeError("move interrupted by stop")
        await asyncio.sleep(poll_s)
