"""offline stand-in for selfcal cams: the head stereo pair of the captured set tests/cap0"""
import os

import cv2

CAP = os.environ["MR_CAP"]          # the captured set (tests/cap0)


def head_frames(side, n=3, tries=4):
    # 2026-12-21: what the real module does when it has no frames: src/cams.py raises RuntimeError("head <side>: no raw
    # frames ..."). cv2.imread returns None for a missing file instead, so a wrong MR_CAP or a typo'd side used to give
    # a list of None and a cryptic error later. The frames are also separate arrays now (the real ones are).
    # A side the real module does not know is a KeyError there (PORT[side] / PKT_PER_FRAME[side]).
    if side not in ("left", "right"):
        raise KeyError(side)
    im = cv2.imread(f"{CAP}/head_{side}.png")
    if im is None:
        raise RuntimeError(f"head {side}: no picture {CAP}/head_{side}.png in the captured set")
    return [im.copy() for _ in range(n)]
