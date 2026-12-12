"""Put shoes on the rack using one carry action."""

from .action import navigate


def command(args):
    return navigate(args, "shoe_rack")
