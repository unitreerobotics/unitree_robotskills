"""Tidy the quilt using one grasp action."""

from .action import grip


def command(args):
    return grip(args, ("right",), 0.0)
