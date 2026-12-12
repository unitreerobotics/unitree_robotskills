"""Commands exposed to the Agent for this task."""

from .action import base_adjust, grip, lift as set_lift
from .approach import command as approach
from .grasp import command as grasp
from .lift import command as lift
from .carry import command as carry
from .position import command as position
from .release import command as release
from .withdraw import command as withdraw

TOOLS = {
    "base-adjust": base_adjust,
    "set-lift": set_lift,
    "open-gripper": lambda args: grip(args, ("left", "right"), 0.041),
    "approach": approach,
    "grasp": grasp,
    "lift": lift,
    "carry": carry,
    "position": position,
    "release": release,
    "withdraw": withdraw,
}
