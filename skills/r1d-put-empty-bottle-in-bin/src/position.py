"""Put an empty bottle in the bin using one position action."""

from .action import eef


def command(args):
    return eef(args, ("right",))
