"""Put laundry in the hamper using one position action."""

from .action import eef


def command(args):
    return eef(args, ("left",))
