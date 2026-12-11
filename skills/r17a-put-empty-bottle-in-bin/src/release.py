"""Put an empty bottle in the bin using one release action."""

from .action import grip


def command(args):
    return grip(args, ("right",), 0.041)
