"""Put laundry in the hamper using one grasp action."""

from .action import grip


def command(args):
    return grip(args, ("left",), 0.0)
