"""Straighten the pillow using one release action."""

from .action import grip


def command(args):
    return grip(args, ("left", "right"), 0.041, allow_individual=False)
