"""Open the curtain using one pull action."""

from .action import pull as primitive


def command(args):
    return primitive(args)
