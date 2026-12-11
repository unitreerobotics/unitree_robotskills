"""Observe the robot or issue one named household action."""
import argparse
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.action import Refused, require
from src.fixture import fixture
from src.tools import TOOLS
from src.transport import PROTOCOL, exchange


def parser():
    root = argparse.ArgumentParser(description=__doc__)
    backend = root.add_mutually_exclusive_group()
    backend.add_argument("--socket", help="Local controller socket, defaults to R17A_CONTROLLER_SOCKET")
    backend.add_argument("--fixture", type=Path, help="Absolute directory for an offline tool run")
    tools = root.add_subparsers(dest="operation", required=True)
    for name in ("check", "observe", "stop"):
        tools.add_parser(name)
    project = tools.add_parser("project", help="Read a calibrated point at a pixel in the observed frame")
    project.add_argument("--observation", required=True)
    project.add_argument("--camera", choices=("head", "left_wrist", "right_wrist"), required=True)
    project.add_argument("--pixel", type=int, nargs=2, required=True)
    for name in ("preview", "execute"):
        step = tools.add_parser(name)
        step.add_argument("tool", choices=sorted(TOOLS))
        step.add_argument("--observation", required=True)
        step.add_argument("--args", default="{}", help="JSON object of action arguments")
        if name == "execute":
            step.add_argument("--preview", required=True)
    return root


def call(options):
    request = {"protocol": PROTOCOL, "skill": ROOT.name, "operation": options.operation}
    if options.operation in ("preview", "execute"):
        args = json.loads(options.args)
        require(isinstance(args, dict), "action_arguments_must_be_an_object")
        request.update(tool=options.tool, observation_id=options.observation, motion=TOOLS[options.tool](args))
        if options.operation == "execute":
            request["preview_id"] = options.preview
    elif options.operation == "project":
        require(all(0 <= pixel < 8192 for pixel in options.pixel), "invalid_pixel")
        request.update(observation_id=options.observation, camera=options.camera, pixel=options.pixel)
    if options.fixture:
        return fixture(options.fixture, request, ROOT / "assets" / "preview.webp")
    path = options.socket or os.environ.get("R17A_CONTROLLER_SOCKET")
    require(path, "set_R17A_CONTROLLER_SOCKET_or_use_fixture")
    try:
        return exchange(path, request)
    except (OSError, ValueError):
        if options.operation == "execute":
            return {"status": "unknown", "reason": "execution_result_missing_observe_before_any_retry"}
        raise


def main():
    try:
        result = call(parser().parse_args())
    except (OSError, Refused, ValueError) as error:
        result = {"status": "blocked", "reason": str(error)}
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result.get("status") in {"ready", "observed", "projected", "previewed", "executed",
                                        "simulated", "stopped"} else 2


if __name__ == "__main__":
    sys.exit(main())
