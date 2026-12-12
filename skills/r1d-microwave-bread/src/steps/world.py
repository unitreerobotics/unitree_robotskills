"""Records of what the task has measured, and whether each still holds after the base has moved.

Positions are in the odometry frame (m, z up, yaw 0 along +x, origin where the service started).
"""
from __future__ import annotations

import json
import math
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from steps.runtime import Fail

SOURCES = ("head", "left_wrist", "right_wrist", "touch", "hand", "tape", "pixels", "memory")
# The point of each kind of thing that a record's pos gives; shown to the agent with every record.
POINT = {"microwave": "the middle of its front (the shut door's outer face), on the floor below it; its opening, bar and "
                      "hinge lie from there by the lengths in config/scene.yaml",
         "plate": "the centre of the circle its rim's upper side lies on"}


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Record:
    """One measured thing: pos is the point POINT names for its kind; yaw (rad, world) points INTO a thing's front."""
    name: str
    kind: str
    pos: Tuple[float, float, float]
    yaw: Optional[float] = None
    size: Dict[str, float] = field(default_factory=dict)
    source: str = "head"
    err_m: Optional[float] = None           # position error the measurement estimates (m)
    frame_id: Optional[str] = None
    t: float = 0.0                           # robot clock at measurement (s)
    base: Optional[Tuple[float, float, float]] = None   # base pose (x, y, yaw) at measurement; None without a base
    path_m: float = 0.0                      # total base driving in this task at measurement (m)
    turned_rad: float = 0.0                  # total base turning in this task at measurement (rad)
    extra: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        out = {"name": self.name, "kind": self.kind, "pos": [round(float(v), 4) for v in self.pos], "source": self.source,
               "t": round(self.t, 2)}
        if self.yaw is not None:
            out["yaw_deg"] = round(math.degrees(self.yaw), 2)
        if self.size:
            out["size"] = {k: round(float(v), 4) for k, v in self.size.items()}
        if self.err_m is not None:
            out["err_m"] = round(float(self.err_m), 4)
        if self.frame_id:
            out["frame_id"] = self.frame_id
        if self.base is not None:
            out["base"] = [round(self.base[0], 3), round(self.base[1], 3), round(math.degrees(self.base[2]), 1)]
        if self.extra:
            out["extra"] = self.extra
        return out


class Stale(Fail):
    """Fail "stale": a record is missing or no longer holds, so measure again from where the base stands."""

    def __init__(self, name: str, why: str):
        super().__init__("stale", f"{name}: {why}", record=name)
        self.name = name


class WorldState:
    """The records of one task, thread-safe because tools run in worker threads."""

    def __init__(self, now: Callable[[], float], sink: Optional[Callable[[Dict[str, Any]], None]] = None,
                 pose: Optional[Callable[[], Optional[Sequence[float]]]] = None):
        self._now = now
        self.sink = sink
        self._pose = pose
        self._lock = threading.RLock()
        self._records: Dict[str, Record] = {}
        self._last_pose: Optional[Tuple[float, float, float]] = None
        self.path_m = 0.0
        self.turned_rad = 0.0
        self.history: List[Dict[str, Any]] = []   # every write, oldest first, to trace a failure back

    # ---- what the base did ---------------------------------------------------------------------
    def note_pose(self, pose: Optional[Sequence[float]], drove: bool = True, start: Optional[Sequence[float]] = None) -> None:
        """Note the base pose after a tool call; only driving calls add to path_m and turned_rad, not jitter."""
        if pose is None:
            return
        p = (float(pose[0]), float(pose[1]), float(pose[2]))
        with self._lock:
            was = self._last_pose if start is None else tuple(float(v) for v in start)
            if drove and was is not None:
                self.path_m += math.hypot(p[0] - was[0], p[1] - was[1])
                self.turned_rad += abs(_wrap(p[2] - was[2]))
            self._last_pose = p

    # ---- records -------------------------------------------------------------------------------
    def put(self, name: str, kind: str, pos: Sequence[float], *, yaw: Optional[float] = None, size: Optional[Dict[str, float]] = None,
            source: str = "head", err_m: Optional[float] = None, frame_id: Optional[str] = None,
            base: Optional[Sequence[float]] = None, extra: Optional[Dict[str, Any]] = None) -> Record:
        """Write a record, replacing one of the same name; base defaults to where the base stands now."""
        if source not in SOURCES:
            raise ValueError(f"source must be one of {SOURCES}, got {source!r}")
        if len(pos) != 3 or not all(math.isfinite(float(v)) for v in pos):
            raise ValueError(f"{name}: pos must be three finite numbers")
        with self._lock:
            stood = tuple(float(v) for v in base) if base is not None else self._where()
            rec = Record(name=name, kind=kind, pos=tuple(float(v) for v in pos), yaw=None if yaw is None else _wrap(float(yaw)),
                         size=dict(size or {}), source=source, err_m=None if err_m is None else float(err_m), frame_id=frame_id,
                         t=self._now(), base=stood,
                         path_m=self.path_m, turned_rad=self.turned_rad, extra=dict(extra or {}))
            self._records[name] = rec
            self._log({"event": "put", **rec.to_dict()})
            return rec

    def forget(self, name: str) -> None:
        with self._lock:
            if self._records.pop(name, None) is not None:
                self._log({"event": "forget", "name": name, "t": round(self._now(), 2)})

    def get(self, name: str) -> Optional[Record]:
        with self._lock:
            return self._records.get(name)

    def names(self) -> List[str]:
        with self._lock:
            return list(self._records)

    def _where(self) -> Optional[Tuple[float, float, float]]:
        """The base pose now from the robot, else the last noted one."""
        if self._pose is not None:
            try:
                p = self._pose()
                if p is not None:
                    return (float(p[0]), float(p[1]), float(p[2]))
            except Exception:
                pass
        return self._last_pose

    def since(self, rec: Record) -> Dict[str, Any]:
        """What changed since a record was measured: age, base driving summed (drove/turned), net pose change (off)."""
        at = self._where()
        with self._lock:
            out = {"age_s": round(self._now() - rec.t, 1), "base_drove_m": round(self.path_m - rec.path_m, 3),
                   "base_turned_deg": round(math.degrees(self.turned_rad - rec.turned_rad), 1)}
            if rec.base is not None and at is not None:
                out["base_off_m"] = round(math.hypot(at[0] - rec.base[0], at[1] - rec.base[1]), 3)
                out["base_off_deg"] = round(abs(math.degrees(_wrap(at[2] - rec.base[2]))), 1)
            return out

    def stale(self, rec: Record, drove_m: float = 0.02, turned_deg: float = 1.0) -> Optional[str]:
        """Why a record no longer holds for a fine step (the base drove, turned or drifted too far since), or None."""
        s = self.since(rec)
        if s["base_drove_m"] > drove_m or s["base_turned_deg"] > turned_deg:
            return (f"the base drove {s['base_drove_m']:.2f} m and turned {s['base_turned_deg']:.0f} degrees since it was "
                    "measured")
        if s.get("base_off_m", 0.0) > drove_m or s.get("base_off_deg", 0.0) > turned_deg:
            return (f"the base stands {s['base_off_m'] * 100:.0f} cm and {s['base_off_deg']:.1f} degrees from where it stood "
                    "when it was measured, though nothing drove it")
        return None

    def need(self, name: str, drove_m: float = 0.02, turned_deg: float = 1.0) -> Record:
        """Return the record for a fine step; raise Stale if it is missing or no longer holds."""
        rec = self.get(name)
        if rec is None:
            raise Stale(name, "not measured in this task")
        if (why := self.stale(rec, drove_m, turned_deg)) is not None:
            raise Stale(name, why)
        return rec

    def view(self, pose: Optional[Sequence[float]]) -> List[Dict[str, Any]]:
        """Every record as the model gets it, with its place relative to the base now and what changed since."""
        out = []
        with self._lock:
            for rec in self._records.values():
                entry = rec.to_dict()
                entry.pop("base", None)
                entry.pop("t", None)
                if rec.kind in POINT:
                    entry["point"] = POINT[rec.kind]
                if pose is not None:
                    ahead, side = in_base(rec.pos, pose)
                    entry["in_base"] = {"ahead": round(ahead, 3), "side": round(side, 3), "z": round(rec.pos[2], 3)}
                    if rec.yaw is not None:
                        entry["in_base"]["facing_deg"] = round(math.degrees(_wrap(rec.yaw - float(pose[2]))), 1)
                entry.update(self.since(rec))
                if (why := self.stale(rec)) is not None:
                    entry["stale"] = why
                out.append(entry)
        return out

    def _log(self, line: Dict[str, Any]) -> None:
        self.history.append(line)
        if len(self.history) > 2000:
            del self.history[:-2000]
        if self.sink is not None:
            try:
                self.sink(line)
            except Exception:  # logging must never stop the task
                pass


def in_base(point: Sequence[float], pose: Sequence[float]) -> Tuple[float, float]:
    """A world point as the base sees it: ahead of its turning centre, and to its side (left positive)."""
    dx, dy = float(point[0]) - float(pose[0]), float(point[1]) - float(pose[1])
    c, s = math.cos(float(pose[2])), math.sin(float(pose[2]))
    return c * dx + s * dy, -s * dx + c * dy


def from_base(ahead: float, side: float, pose: Sequence[float]) -> Tuple[float, float]:
    """The world point that lies ahead and to the side (left positive) of a base at pose."""
    c, s = math.cos(float(pose[2])), math.sin(float(pose[2]))
    return float(pose[0]) + c * ahead - s * side, float(pose[1]) + s * ahead + c * side


def file_sink(path: Path) -> Callable[[Dict[str, Any]], None]:
    """A sink that appends each write to a file, one JSON object per line."""
    lock = threading.Lock()

    def write(line: Dict[str, Any]) -> None:
        with lock:
            with Path(path).open("a", encoding="utf-8") as f:
                # numpy values as lists, anything else as text: a line the encoder refused would be lost silently
                f.write(json.dumps(line, ensure_ascii=False, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)) + "\n")
    return write
