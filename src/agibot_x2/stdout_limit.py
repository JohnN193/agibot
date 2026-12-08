"""Keeps a native library from flooding the module's stdout with one repeated line.

viam-server logs every line a module prints. The X2's DDS library prints a warning for each piece
of a large message from a publisher it has not discovered, which on a robot was 250 lines a second
of ``RTPS_MSG_IN ... received DATA_FRAG from unknown writer``. Writing those down kept rsyslogd,
journald and viam-server busy for most of two cores, and pushed real lines out of the cloud logs.

The library writes to file descriptor 1 from C++, so Python's logging can't filter it. We put a
pipe in the way instead: everything written to stdout, by Python or by a library, goes through a
thread that lets the first few lines of each kind through and counts the rest.
"""

import os
import select
import threading
import time
from typing import Dict, List, Optional, Tuple

# Digits are what differ between two lines that say the same thing: a time, a process id, a
# counter. Taking them out is done by the C code behind str.translate, since this runs for every
# line of a flood. A regular expression here held the interpreter for a tenth of the time it was
# held at all.
_NO_DIGITS = {ord(d): None for d in "0123456789"}


class LineLimiter:
    """Lets ``burst`` lines of each kind through per ``window`` seconds and counts the rest.

    Two lines are of the same kind when they are equal once their digits are taken out. Each
    window that held lines back ends with one line saying how many.
    """

    # past this many kinds we stop tracking new ones and pass their lines through, so a library
    # that never repeats itself can't grow the table without bound
    MAX_KINDS = 512

    def __init__(self, burst: int = 3, window: float = 60.0):
        self.burst = burst
        self.window = window
        # kind -> (start of its window, lines seen in it, the last line held back)
        self._kinds: Dict[str, Tuple[float, int, str]] = {}

    def feed(self, line: str, now: float) -> List[str]:
        """The lines to print for ``line`` arriving at ``now``: none, the line, or a count and the line."""
        kind = line.translate(_NO_DIGITS)
        entry = self._kinds.get(kind)
        if entry is None:
            if len(self._kinds) >= self.MAX_KINDS:
                return [line]
            self._kinds[kind] = (now, 1, "")
            return [line]
        start, seen, held = entry
        if now - start >= self.window:
            out = self._summary(seen, held)
            self._kinds[kind] = (now, 1, "")
            return out + [line]
        self._kinds[kind] = (start, seen + 1, line if seen >= self.burst else held)
        return [line] if seen < self.burst else []

    def flush(self, now: float) -> List[str]:
        """Counts for the windows that have ended, so a flood that stops still gets its last count."""
        out: List[str] = []
        for kind, (start, seen, held) in list(self._kinds.items()):
            if now - start >= self.window:
                out += self._summary(seen, held)
                del self._kinds[kind]
        return out

    def _summary(self, seen: int, held: str) -> List[str]:
        if seen <= self.burst:
            return []
        return [f"held back {seen - self.burst} more lines like this one in {self.window:.0f}s: {held}"]


def forward_limited(read_fd: int, write_fd: int, limiter: Optional[LineLimiter] = None) -> None:
    """Copy lines from ``read_fd`` to ``write_fd`` through a limiter until ``read_fd`` closes."""
    limiter = limiter or LineLimiter()
    pending = b""

    def emit(lines: List[str]) -> None:
        if lines:
            os.write(write_fd, ("\n".join(lines) + "\n").encode("utf-8", "replace"))

    while True:
        # the timeout is what gets a count printed after a flood has stopped
        ready, _, _ = select.select([read_fd], [], [], 5.0)
        now = time.monotonic()
        if ready:
            # in a flood a line arrives every millisecond or so. Waking for each one means taking
            # the interpreter from the threads that serve requests that often, so we let a few
            # arrive and take them together. The pipe holds far more than builds up in this time.
            time.sleep(0.05)
            chunk = os.read(read_fd, 65536)
            if not chunk:
                break
            pending += chunk
            *lines, pending = pending.split(b"\n")
            for raw in lines:
                emit(limiter.feed(raw.decode("utf-8", "replace"), now))
        emit(limiter.flush(now))
    if pending:
        emit(limiter.feed(pending.decode("utf-8", "replace"), time.monotonic()))


_started = False
_lock = threading.Lock()


def limit_stdout() -> bool:
    """Route this process's stdout through a limiter, once. Returns whether it did.

    Set ``AIMDK_STDOUT=all`` on the module to leave stdout alone, for when the repeated lines are
    the thing being looked at.
    """
    global _started
    with _lock:
        if _started or os.environ.get("AIMDK_STDOUT", "").lower() == "all":
            return False
        real = os.dup(1)
        read_fd, write_fd = os.pipe()
        os.dup2(write_fd, 1)
        os.close(write_fd)

        def run() -> None:
            try:
                forward_limited(read_fd, real)
            finally:
                # with nobody reading the pipe, whoever prints next would block once it filled
                os.dup2(real, 1)

        # a daemon, since nothing closes fd 1 while the process lives
        threading.Thread(target=run, name="stdout-limit", daemon=True).start()
        _started = True
        return True
