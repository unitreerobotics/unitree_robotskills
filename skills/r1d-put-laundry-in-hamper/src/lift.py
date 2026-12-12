"""Put laundry in the hamper using one lift action."""

from .action import lift as primitive


def command(args):
    return primitive(args)
