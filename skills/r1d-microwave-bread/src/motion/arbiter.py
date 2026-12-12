"""One motion at a time (a lease), and a stop that gets through while it runs.
The MCP host can send calls in parallel, so the serialization happens here."""
from __future__ import annotations

import threading
from contextlib import contextmanager
from typing import Iterator, Optional

from robot.hal import Tick


class MotionBusy(RuntimeError):
    pass


class MotionAborted(RuntimeError):
    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


class MotionArbiter:
    def __init__(self) -> None:
        self._lease = threading.Lock()
        self._stop = threading.Event()
        self._stop_reason = "stop"
        self.current: Optional[str] = None
        # A stop ends only the motion in progress, so a step of many motions compares this count with its start.
        self.stops = 0

    def tick(self) -> None:
        if self._stop.is_set():
            raise MotionAborted(self._stop_reason)

    def stop(self, reason: str = "stop") -> None:
        self._stop_reason = reason
        self.stops += 1
        self._stop.set()

    @contextmanager
    def motion(self, name: str) -> Iterator[Tick]:
        if not self._lease.acquire(blocking=False):
            raise MotionBusy(self.current or "motion")
        try:
            self._stop.clear()  # a stop applies to the motion in progress, not to future requests
            self.current = name
            self.tick()
            yield self.tick
        finally:
            self.current = None
            self._lease.release()
