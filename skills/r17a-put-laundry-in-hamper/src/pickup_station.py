"""Put laundry in the hamper using one pickup-station action."""

from .action import navigate


def command(args):
    return navigate(args, "dirty_clothes")
