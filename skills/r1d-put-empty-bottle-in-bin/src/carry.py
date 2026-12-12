"""Put an empty bottle in the bin using one carry action."""

from .action import navigate


def command(args):
    return navigate(args, "trash_bin")
