"""The R1-D's MuJoCo kinematic model from Unitree's URDF: IK, hand and camera poses, gravity torques, self-clearance.

Nothing is simulated. Dex1 fingers collide as pad boxes: the convex hull of the L-shaped finger mesh fills the gap.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Tuple

from robot import assets

ARM_JOINTS = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
HEAD_FOVY = 90.0
WRIST_FOVY = 90.0
PAD_FRICTION = 1.0


@dataclass(frozen=True)
class RobotSpec:
    name: str
    base_z: float                      # base link origin above the floor (m)
    frozen: Tuple[str, ...]            # joints whose name contains one of these are removed
    lift: Tuple[str, ...]              # prismatic lift stages, moved together
    waist_yaw: str
    head: Dict[str, str]               # head part joint name -> model joint
    end_link: str                      # "{side}" is replaced; carries the tcp and tip sites
    tcp: str
    tip: str
    head_camera: Tuple[str, str, float]  # body, position, downward tilt in degrees
    wrist_camera: Tuple[str, float]      # position in the end link, tilt in degrees


R1D = RobotSpec(
    name="r1d", base_z=0.155, frozen=("Wheel", "caster"), lift=("lift_stage1_joint", "lift_stage2_joint"),
    waist_yaw="waist_yaw_joint", head={"head_pitch": "head_pitch_joint", "head_yaw": "head_yaw_joint"},
    end_link="{side}_dex1_base_link", tcp="0.125 0 0", tip="0.1433 0 0",
    head_camera=("head_yaw_Link", "0.09 0 0.03", 8.0), wrist_camera=("0.0687 0 0.0475", 30.0))


def spec(name: str = "r1d") -> RobotSpec:
    if name != "r1d":
        raise ValueError(f"no kinematic model for {name!r}: only the R1-D is supported")
    return R1D


def _urdf_efforts() -> Dict[str, float]:
    root = ET.parse(assets.ensure_r1d() / "r1d.urdf").getroot()
    return {j.get("name"): float(j.find("limit").get("effort")) for j in root.findall("joint") if j.find("limit") is not None}


def _xyaxes_forward(tilt: float) -> str:
    """Camera axes for a camera looking along +x, tilted down, in a link whose +z is up."""
    s, c = math.sin(tilt), math.cos(tilt)
    return f"0 -1 0 {s:.5f} 0 {c:.5f}"


def robot_parts() -> Dict[str, str]:
    rs = R1D
    root = ET.parse(assets.r1d_base_mjcf()).getroot()
    world = root.find("worldbody")
    head_body, head_pos, head_tilt = rs.head_camera
    for body in world.iter("body"):
        body.set("gravcomp", "1")
        name = body.get("name", "")
        for joint in list(body.findall("joint")):
            if any(k in joint.get("name") for k in rs.frozen):
                body.remove(joint)
        for geom in list(body.findall("geom")):
            if geom.get("contype") == "0" or geom.get("group") == "1":
                geom.set("contype", "0")
                geom.set("conaffinity", "0")
                geom.set("group", "1")
            elif "Wheel" in name or "caster" in name or "camera" in name.lower() or "finger" in name:
                body.remove(geom)
            else:
                geom.set("contype", "2")
                geom.set("conaffinity", "1")
        if name.endswith("dex1_finger_link_1") or name.endswith("dex1_finger_link_2"):
            s = -1 if name.endswith("_1") else 1
            ET.SubElement(body, "geom", dict(name=f"{name}_pad", type="box", pos=f"0.052 {s * 0.030} {s * 0.0105}",
                                             size="0.028 0.006 0.0145", contype="2", conaffinity="1",
                                             friction=f"{PAD_FRICTION} 0.02 0.002", solref="0.004 1", condim="4",
                                             rgba="0.1 0.1 0.1 1", group="0", mass="0"))
        for side in ("left", "right"):
            if name == rs.end_link.format(side=side):
                ET.SubElement(body, "site", dict(name=f"{side}_tcp", pos=rs.tcp, size="0.004", rgba="1 0 0 1", group="3"))
                ET.SubElement(body, "site", dict(name=f"{side}_tip", pos=rs.tip, size="0.003", rgba="0 1 0 1", group="3"))
                ET.SubElement(body, "camera", dict(name=f"{side}_wrist", pos=rs.wrist_camera[0],
                                                   xyaxes=_xyaxes_forward(math.radians(rs.wrist_camera[1])), fovy=str(WRIST_FOVY)))
        if name == head_body:
            ET.SubElement(body, "camera", dict(name="head", pos=head_pos, xyaxes=_xyaxes_forward(math.radians(head_tilt)),
                                               fovy=str(HEAD_FOVY)))
    # The base pose as three joints, so one model state also holds where the robot stands.
    wrapper = ET.Element("body", dict(name="base", pos=f"0 0 {rs.base_z}", gravcomp="1"))
    for jname, jtype, axis in (("base_x", "slide", "1 0 0"), ("base_y", "slide", "0 1 0"), ("base_yaw", "hinge", "0 0 1")):
        ET.SubElement(wrapper, "joint", dict(name=jname, type=jtype, axis=axis, damping="50"))
    ET.SubElement(wrapper, "inertial", dict(pos="0 0 0", mass="1", diaginertia="1 1 1"))
    wrapper.append(world.find("body"))

    eff = _urdf_efforts()
    acts: List[str] = []

    def pos(joint: str, kp: float, frc: float, inherit: bool = True) -> None:
        extra = ' inheritrange="1"' if inherit else ""
        acts.append(f'<position name="{joint}" joint="{joint}" kp="{kp}" dampratio="1" forcerange="{-frc} {frc}"{extra}/>')
    for j in ("base_x", "base_y", "base_yaw"):
        pos(j, 8000, 4000, inherit=False)
    for j in rs.lift:
        pos(j, 30000, 3000)
    pos(rs.waist_yaw, 800, eff.get(rs.waist_yaw, 100))
    for side in ("left", "right"):
        for k in ARM_JOINTS:
            j = f"{side}_{k}_joint"
            pos(j, 40 if "wrist" in k else 200, eff.get(j, 20))
        for f in ("1", "2"):
            j = f"{side}_dex1_finger_joint_{f}"
            pos(j, 4000, eff.get(j, 20))
    for j in rs.head.values():
        pos(j, 30, eff.get(j, 5))
    return {"asset": ET.tostring(root.find("asset"), encoding="unicode"), "robot": ET.tostring(wrapper, encoding="unicode"),
            "actuators": "\n".join(acts), "meshdir": root.find("compiler").get("meshdir")}


def build_xml() -> str:
    """The R1-D alone, as MJCF."""
    p = robot_parts()
    return f'''<mujoco model="r1d">
<compiler angle="radian" meshdir="{p['meshdir']}" autolimits="true"/>
<option timestep="0.002" integrator="implicitfast" solver="Newton" cone="elliptic" iterations="50" tolerance="1e-7"/>
{p['asset']}
<worldbody>
{p['robot']}
</worldbody>
<actuator>
{p['actuators']}
</actuator>
</mujoco>'''
