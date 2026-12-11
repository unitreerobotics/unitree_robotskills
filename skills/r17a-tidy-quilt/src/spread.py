"""Tidy the quilt using one spread action."""

from .action import eef


def command(args):
    return eef(args, ("right",))
