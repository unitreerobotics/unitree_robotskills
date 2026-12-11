"""Validate one bounded action and translate it to controller primitives."""
import math


class Refused(ValueError):
    pass


def require(condition, reason):
    if not condition:
        raise Refused(reason)


def number(value, lower, upper, label):
    require(type(value) in (int, float) and math.isfinite(value) and lower <= value <= upper, label)
    return float(value)


def vector(value, size, lower, upper, label):
    require(isinstance(value, list) and len(value) == size, label)
    return [number(item, lower, upper, label) for item in value]


def eef(args, hands):
    require(set(args) == {"targets"}, "expected_targets")
    targets = args["targets"]
    require(isinstance(targets, dict) and set(targets) == set(hands), "unexpected_hands")
    command = {}
    for hand, pose in targets.items():
        require(isinstance(pose, dict) and set(pose) == {"xyz_m", "rpy_rad"}, "expected_xyz_and_rpy")
        command[hand] = {
            "xyz_m": vector(pose["xyz_m"], 3, -2.0, 2.0, "invalid_position"),
            "rpy_rad": vector(pose["rpy_rad"], 3, -math.pi, math.pi, "invalid_orientation"),
        }
    return {"primitive": "eef", "frame": "base_link", "targets": command}


def grip(args, hands, opening, *, allow_individual=True):
    require(set(args) <= {"hand"}, "unexpected_gripper_arguments")
    if "hand" in args:
        require(allow_individual, "both_grippers_required")
        require(args["hand"] in hands, "unexpected_hand")
        hands = (args["hand"],)
    return {"primitive": "gripper", "targets": {side: opening for side in hands}}


def lift(args):
    require(set(args) == {"height_m"}, "expected_height_m")
    return {"primitive": "lift", "height_m": number(args["height_m"], 0.0, 0.84, "invalid_lift_height")}


def pull(args):
    require(set(args) == {"forward_m", "left_m"}, "expected_planar_displacement")
    xy = [number(args[key], -0.25, 0.25, "invalid_pull_distance") for key in ("forward_m", "left_m")]
    require(0.01 <= math.hypot(*xy) <= 0.25, "pull_out_of_bounds")
    return {"primitive": "base_delta", "frame": "base_link", "xy_m": xy,
            "hold_gripper": "left"}


def navigate(args, station):
    require(not args, "unexpected_navigation_arguments")
    return {"primitive": "navigate", "station": station}


def base_adjust(args):
    require(set(args) == {"forward_m", "left_m"}, "expected_planar_displacement")
    xy = [number(args[key], -0.10, 0.10, "invalid_base_displacement") for key in ("forward_m", "left_m")]
    require(0.01 <= math.hypot(*xy) <= 0.10, "base_adjust_out_of_bounds")
    return {"primitive": "base_delta", "frame": "base_link", "xy_m": xy}
