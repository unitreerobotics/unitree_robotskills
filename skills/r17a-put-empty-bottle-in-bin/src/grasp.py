"""Put an empty bottle in the bin using one grasp action."""

from .action import grip


def command(args):
    return grip(args, ("right",), 0.015)
