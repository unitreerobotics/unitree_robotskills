"""Tidy the quilt using one approach action."""

from .action import eef


def command(args):
    return eef(args, ("right",))
