"""Read one round of table detections or calibrated image paths as JSON Lines."""

import json
import sys
from pathlib import Path
import argparse

import cv2

from . import Camera, Game


def step(game, event):
    op = event.pop("op", "observe")
    if op == "frame":
        path = Path(event.pop("image"))
        if not path.is_file():
            raise ValueError("Missing image")
        return game.frame(bgr=cv2.imread(str(path)), **event)
    calls = {
        "observe": game.observe,
        "evidence": game.evidence,
        "select": game.select,
        "reveal": game.reveal,
        "answered": game.answered,
    }
    if op not in calls:
        raise ValueError("Unknown operation")
    return calls[op](**event)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--camera", type=Path, help="JSON file containing K and optional dist for frame input"
    )
    args = parser.parse_args()
    try:
        camera = Camera(**json.loads(args.camera.read_text())) if args.camera else None
        game = Game(camera)
    except (ValueError, OSError, TypeError, cv2.error) as exc:
        parser.exit(1, json.dumps({"error": str(exc)}) + "\n")
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            event = json.loads(line)
            if not isinstance(event, dict):
                raise ValueError("Expected a JSON object")
            result = json.dumps(step(game, event), allow_nan=False)
        except (ValueError, KeyError, OSError, TypeError, OverflowError, cv2.error) as exc:
            result = json.dumps({"error": str(exc)})
        print(result, flush=True)


if __name__ == "__main__":
    main()
