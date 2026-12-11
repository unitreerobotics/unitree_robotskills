"""Put laundry in the hamper using one carry action."""

from .action import navigate


def command(args):
    return navigate(args, "laundry_basket")
