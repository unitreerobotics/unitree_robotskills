"""The skill's configuration files (config/*.yaml): the robot, the scene's lengths and each step's tuned values."""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any, Dict

import yaml

CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"


@lru_cache(maxsize=None)
def load(name: str) -> Dict[str, Any]:
    """config/<name>.yaml as a dict."""
    path = CONFIG_DIR / f"{name}.yaml"
    if not path.is_file():
        raise ValueError(f"no configuration file {path}")
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


@dataclass(frozen=True)
class Profile:
    model: str
    data: Dict[str, Any]

    def get(self, dotted: str, default: Any = None) -> Any:
        node: Any = self.data
        for key in dotted.split("."):
            if not isinstance(node, dict) or key not in node:
                return default
            node = node[key]
        return node


def load_profile(model: str = "r1d") -> Profile:
    """The robot's facts (config/robot.yaml). Only the R1-D is supported."""
    if model != "r1d":
        raise ValueError(f"unsupported robot model: {model}")
    return Profile(model=model, data=load("robot"))


def params(skill: str) -> Dict[str, Any]:
    """A step's tuned values (config/steps.yaml, section `skill`)."""
    values = load("steps").get(skill)
    if values is None:
        raise KeyError(f"config/steps.yaml has no section {skill!r}")
    return values
