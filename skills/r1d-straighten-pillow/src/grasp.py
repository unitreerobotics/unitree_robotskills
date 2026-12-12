"""Straighten the pillow using one grasp action."""

from .action import grip


def command(args):
    return grip(args, ("left", "right"), 0.0)
