"""Commands exposed to the Agent for this task."""

from .action import base_adjust, grip, lift
from .approach import command as approach
from .grasp import command as grasp
from .pull import command as pull
from .release import command as release
from .withdraw import command as withdraw

TOOLS = {
    "base-adjust": base_adjust,
    "set-lift": lift,
    "open-gripper": lambda args: grip(args, ("left",), 0.041),
    "approach": approach,
    "grasp": grasp,
    "pull": pull,
    "release": release,
    "withdraw": withdraw,
}
