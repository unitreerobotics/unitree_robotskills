"""One result shape for every tool: compact JSON plus JPEG image blocks. Base64 never enters the text."""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

OK = "OK"
BAD_ARGS = "BAD_ARGS"
BUSY = "BUSY"
CONTACT = "CONTACT"
FAULT = "FAULT"
LIMIT = "LIMIT"
NEEDS_CONFIRMATION = "NEEDS_CONFIRMATION"
NO_FRAME = "NO_FRAME"
NOT_SUPPORTED = "NOT_SUPPORTED"
SKILL_FAILED = "SKILL_FAILED"  # a step ended without doing what it was asked; measured.reason says why
STALE_FRAME = "STALE_FRAME"
STOPPED = "STOPPED"
UNREACHABLE = "UNREACHABLE"


@dataclass
class ToolResult:
    code: str
    ok: bool
    reasons: List[str] = field(default_factory=list)
    frame_id: Optional[str] = None
    commanded: Dict[str, Any] = field(default_factory=dict)
    measured: Dict[str, Any] = field(default_factory=dict)
    images: List[bytes] = field(default_factory=list)
    audit_only: Dict[str, Any] = field(default_factory=dict)  # logged, never shown to the model

    def payload(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {"code": self.code, "ok": self.ok}
        if self.reasons:
            out["reasons"] = self.reasons
        if self.frame_id:
            out["frame_id"] = self.frame_id
        if self.commanded:
            out["commanded"] = self.commanded
        if self.measured:
            out["measured"] = self.measured
        return out

    def text(self) -> str:
        return json.dumps(self.payload(), ensure_ascii=False, separators=(",", ":"), default=_jsonable)


def _jsonable(o: Any) -> Any:
    if hasattr(o, "tolist"):
        return o.tolist()
    if hasattr(o, "__dict__"):
        return o.__dict__
    return str(o)


def success(**kw: Any) -> ToolResult:
    return ToolResult(code=OK, ok=True, **kw)


def failure(code: str, *reasons: str, **kw: Any) -> ToolResult:
    return ToolResult(code=code, ok=False, reasons=list(reasons), **kw)


def rounded(values: Dict[str, Any], digits: int = 3) -> Dict[str, Any]:
    """Keep measured values short: long floats waste model tokens."""
    out: Dict[str, Any] = {}
    for k, v in values.items():
        if isinstance(v, float):
            out[k] = round(v, digits)
        elif isinstance(v, (list, tuple)) and v and all(isinstance(x, (int, float)) for x in v):
            out[k] = [round(float(x), digits) for x in v]
        else:
            out[k] = v
    return out
