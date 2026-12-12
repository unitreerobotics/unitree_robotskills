"""Put laundry in the hamper using one withdraw action."""

from .action import eef


def command(args):
    return eef(args, ("left",))
