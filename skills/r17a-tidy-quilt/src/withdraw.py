"""Tidy the quilt using one withdraw action."""

from .action import eef


def command(args):
    return eef(args, ("right",))
