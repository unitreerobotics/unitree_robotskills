"""Straighten the pillow using one lift action."""

from .action import eef


def command(args):
    return eef(args, ("left", "right"))
