"""Put shoes on the rack using one lift action."""

from .action import lift as primitive


def command(args):
    return primitive(args)
