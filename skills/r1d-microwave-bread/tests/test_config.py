"""Every tuned value the code reads is in config/steps.yaml, and every value there is read."""
import ast
from pathlib import Path

import pytest

from robot.config import load

SRC = Path(__file__).resolve().parents[1] / "src"
# helper -> the steps.yaml section it reads (steps/microwave.py, steps/plate.py)
HELPERS = {"microwave.py": {"_p": "open-microwave-door", "_q": "close-microwave-door", "_t": "touch-microwave-panel"},
           "plate.py": {"_t": "take-plate", "_i": "insert-plate"}}
FIT_SECTIONS = ("locate-microwave", "locate-plate")   # perception/measure.py reads one of them as `tuned`


def _literal(node):
    return node.value if isinstance(node, ast.Constant) and isinstance(node.value, str) else None


def _reads():
    """(section or the fit sections, key, where) for every tuned value the code reads by a literal name."""
    out = []
    for name, helpers in HELPERS.items():
        tree = ast.parse((SRC / "steps" / name).read_text())
        for n in ast.walk(tree):
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in helpers and len(n.args) == 2:
                if (key := _literal(n.args[1])) is not None:
                    out.append(((helpers[n.func.id],), key, f"{name}:{n.lineno}"))
    for path in (SRC / "steps").glob("*.py"):
        for n in ast.walk(ast.parse(path.read_text())):    # ctx.param("key", skill=P.TAKE) and the like
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "param" and n.args:
                if (key := _literal(n.args[0])) is not None:
                    out.append((("take-plate", "insert-plate", "open-microwave-door", "close-microwave-door",
                                 "touch-microwave-panel"), key, f"{path.name}:{n.lineno}"))
    tree = ast.parse((SRC / "perception" / "measure.py").read_text())
    for n in ast.walk(tree):
        if isinstance(n, ast.Subscript) and isinstance(n.value, ast.Name) and n.value.id == "tuned":
            if (key := _literal(n.slice)) is not None:
                out.append((FIT_SECTIONS, key, f"measure.py:{n.lineno}"))
    return out


def test_every_read_value_is_there():
    cfg = load("steps")
    missing = [(where, key) for sections, key, where in _reads() if not any(key in cfg[s] for s in sections)]
    assert not missing


@pytest.mark.parametrize("section", sorted(load("steps")))
def test_every_value_is_read(section):
    names = set()
    for path in SRC.rglob("*.py"):
        names |= {n.value for n in ast.walk(ast.parse(path.read_text()))
                  if isinstance(n, ast.Constant) and isinstance(n.value, str)}
    assert [k for k in load("steps")[section] if k not in names] == []
