"""Put laundry in the hamper using one release action."""

from .action import grip


def command(args):
    return grip(args, ("left",), 0.041)
