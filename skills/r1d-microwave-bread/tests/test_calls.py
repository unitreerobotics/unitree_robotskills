"""Every tool call in the steps names an allowed tool with arguments it takes, checked from the source."""
import ast
import inspect
from pathlib import Path

from steps.runtime import TOOLS
from motion.toolbox import ToolBox

SRC = Path(__file__).resolve().parents[1] / "src"
# ctx.call / ctx.must, and the steps' wrappers that pass a tool's name and arguments on
CALLERS = {"call", "must", "drive", "run", "_drive_free", "_drive"}
NOT_TOOL_ARGS = {"_reason"}   # ctx.must's own


def _tool_calls():
    for path in sorted((SRC / "steps").glob("*.py")) + [SRC / "perception" / "measure.py"]:
        for n in ast.walk(ast.parse(path.read_text())):
            if not isinstance(n, ast.Call):
                continue
            name = n.func.attr if isinstance(n.func, ast.Attribute) else getattr(n.func, "id", None)
            if name not in CALLERS:
                continue
            tools = [a.value for a in n.args if isinstance(a, ast.Constant) and isinstance(a.value, str)]
            if tools:
                yield f"{path.name}:{n.lineno}", tools[0], [k.arg for k in n.keywords if k.arg is not None]


def test_calls_match_the_tools():
    calls = list(_tool_calls())
    assert len(calls) > 50          # the walk finds the calls at all
    bad = []
    for where, tool, kwargs in calls:
        if tool not in TOOLS:
            bad.append((where, tool, "not in TOOLS"))
            continue
        params = inspect.signature(getattr(ToolBox, tool)).parameters
        bad += [(where, tool, k) for k in kwargs if k not in params and k not in NOT_TOOL_ARGS]
    assert bad == []


def test_every_tool_is_there():
    assert [t for t in TOOLS if not callable(getattr(ToolBox, t, None))] == []
