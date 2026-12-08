"""The newest message of each subscribed topic, kept as the bytes it arrived in.

The ROS backend puts a message here when it takes one from the middleware, which it does when a
component asks for the topic. The message is turned into a Python object once, on that first
ask, and whoever asks again before the next message arrives gets that same object. The X2's
lidar sends 800 kB clouds and several clients read it at once, so the object is worth sharing.
"""

import threading
from typing import Any, Callable, Dict, Optional, Tuple


class _Entry:
    __slots__ = ("raw", "at", "msg")

    def __init__(self, raw: Any, at: float, msg: Any = None):
        self.raw = raw
        self.at = at
        self.msg = msg


class _Count:
    __slots__ = ("messages", "bytes", "decoded", "by_source", "mark_messages", "mark_at")

    def __init__(self, now: float):
        self.messages = 0
        self.bytes = 0
        self.decoded = 0
        self.by_source: Dict[str, int] = {}
        self.mark_messages = 0
        self.mark_at = now


class LatestMessages:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._entries: Dict[str, _Entry] = {}
        self._counts: Dict[str, _Count] = {}

    def store(self, topic: str, raw: Any, now: float, source: str = "", decoded: bool = False) -> None:
        """Keep ``raw`` as the newest message on ``topic``. With ``decoded`` the value is the message object itself."""
        entry = _Entry(raw, now, raw if decoded else None)
        with self._lock:
            self._entries[topic] = entry
            count = self._counts.get(topic)
            if count is None:
                count = self._counts[topic] = _Count(now)
            count.messages += 1
            count.by_source[source] = count.by_source.get(source, 0) + 1
            if not decoded:
                count.bytes += len(raw)

    def latest(self, topic: str, decode: Callable[[Any], Any]) -> Optional[Tuple[Any, float]]:
        """The newest message on ``topic`` as an object and when it arrived, or None before the first.

        Every caller gets the same object for the same message, so a caller may compare two results
        with ``is`` to tell whether a new message has arrived.
        """
        with self._lock:
            entry = self._entries.get(topic)
            if entry is None:
                return None
            if entry.msg is not None:
                return entry.msg, entry.at
        # decoded outside the lock, since a cloud takes milliseconds and store() must not wait for it
        msg = decode(entry.raw)
        with self._lock:
            if entry.msg is None:
                entry.msg = msg
                self._counts[topic].decoded += 1
            return entry.msg, entry.at

    def stats(self, now: float) -> Dict[str, Dict[str, Any]]:
        """For each topic: messages stored a second since the last call (or since the first), how many
        in all and through which node, their mean size, and how many were turned into objects."""
        out: Dict[str, Dict[str, Any]] = {}
        with self._lock:
            for topic, c in self._counts.items():
                seconds = max(now - c.mark_at, 1e-9)
                out[topic] = {
                    "per_s": round((c.messages - c.mark_messages) / seconds, 2),
                    "seconds": round(seconds, 2),
                    "messages": c.messages,
                    "decoded": c.decoded,
                    "mean_bytes": round(c.bytes / c.messages) if c.messages else 0,
                    "by_node": dict(c.by_source),
                }
                c.mark_messages = c.messages
                c.mark_at = now
        return out
