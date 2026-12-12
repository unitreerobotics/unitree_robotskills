"""Put shoes on the rack using one approach action."""

from .action import eef


def command(args):
    return eef(args, ("left", "right"))
