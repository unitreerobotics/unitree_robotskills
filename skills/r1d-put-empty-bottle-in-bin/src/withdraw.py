"""Put an empty bottle in the bin using one withdraw action."""

from .action import eef


def command(args):
    return eef(args, ("right",))
