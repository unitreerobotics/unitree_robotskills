"""Load the per-robot calibration files from R1D_CALIBRATION (default ~/.config/agentlib/calibration).

  r1d_<camera>.json (head, left_wrist, right_wrist): {"camera", "link", "K": 3x3,
      "dist": {"model": "fisheye" | "pinhole", "coeffs": [...]}, "T_link_cam": 4x4 (OpenCV camera axes), ...}
  r1d_joint_offsets.json: {"offsets_rad": {joint: rad}}; true angle = encoder reading + offset
  r1d_base_tilt.json: the robot's standing tilt, {"imu_offset_rad" | "fixed_rad": {"roll", "pitch"}} (load_base_tilt)
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Dict, Optional

CAL_DIR = Path(os.environ.get("R1D_CALIBRATION", "~/.config/agentlib/calibration")).expanduser()


def load_calibration(model: str, camera: str = "head") -> Optional[Dict[str, Any]]:
    p = CAL_DIR / f"{model}_{camera}.json"
    if not p.is_file():
        return None
    data = json.loads(p.read_text(encoding="utf-8"))
    for key in ("K", "dist", "T_link_cam", "link"):
        if key not in data:
            raise ValueError(f"{p} lacks {key}")
    return data


def load_joint_offsets(model: str) -> Dict[str, float]:
    """Joint angle offsets (joint -> rad); empty when the file is missing."""
    p = CAL_DIR / f"{model}_joint_offsets.json"
    if not p.is_file():
        return {}
    data = json.loads(p.read_text(encoding="utf-8"))
    offsets = data.get("offsets_rad", data)
    if not all(isinstance(v, (int, float)) and abs(v) < 0.2 for v in offsets.values()):
        raise ValueError(f"{p}: offsets must be numbers below 0.2 rad")
    return {str(k): float(v) for k, v in offsets.items()}


def load_base_tilt(model: str) -> Optional[Dict[str, Any]]:
    """The standing tilt as {"mode": "imu" | "fixed", "roll", "pitch"} (rad), or None without a file (model level).

    imu_offset_rad: the IMU's mounting offset, in its own frame above the waist; fixed_rad: a tilt in the base frame."""
    p = CAL_DIR / f"{model}_base_tilt.json"
    if not p.is_file():
        return None
    data = json.loads(p.read_text(encoding="utf-8"))
    modes = [m for m in ("imu_offset_rad", "fixed_rad") if m in data]
    if len(modes) != 1:
        raise ValueError(f"{p}: give exactly one of imu_offset_rad and fixed_rad")
    values = data[modes[0]]
    roll, pitch = values.get("roll", 0.0), values.get("pitch", 0.0)
    if not all(isinstance(v, (int, float)) and abs(v) < 0.1 for v in (roll, pitch)):
        raise ValueError(f"{p}: {modes[0]} roll and pitch must be numbers below 0.1 rad")
    return {"mode": "imu" if modes[0] == "imu_offset_rad" else "fixed", "roll": float(roll), "pitch": float(pitch)}
