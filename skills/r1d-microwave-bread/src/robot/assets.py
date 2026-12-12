"""Fetch the R1-D's URDF and meshes from Unitree's unitree_ros at a pinned commit, checked by checksum.

They go to R1D_ASSETS (default ~/.cache/agentlib/assets); a robot without internet needs that directory copied over.
"""
from __future__ import annotations

import hashlib
import os
import re
import subprocess
from pathlib import Path

UNITREE_ROS = "https://github.com/unitreerobotics/unitree_ros.git"
UNITREE_ROS_COMMIT = "4005a1b0c3f464f515f380be4145cc617fbca725"  # has the R1-D's lift limits and mimic joints
R1D_URDF_SHA256 = "39ad1a206c34c3deecd33745ccda0c0c94ece4195f674dfbaf950f567f08809c"


def asset_root() -> Path:
    return Path(os.environ.get("R1D_ASSETS", "~/.cache/agentlib/assets")).expanduser()


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ensure_r1d() -> Path:
    """The r1d_description directory of the pinned unitree_ros commit, fetched if missing."""
    desc_name, urdf_name = "r1d_description", "r1d.urdf"
    repo = asset_root() / "unitree_ros"
    desc = repo / "robots" / desc_name
    if not (desc / urdf_name).is_file():
        if not (repo / ".git").is_dir():
            repo.mkdir(parents=True, exist_ok=True)
            for cmd in (["init", "-q"], ["remote", "add", "origin", UNITREE_ROS], ["sparse-checkout", "set", f"robots/{desc_name}"],
                        ["fetch", "-q", "--depth", "1", "--filter=blob:none", "origin", UNITREE_ROS_COMMIT],
                        ["checkout", "-q", "FETCH_HEAD"]):
                subprocess.run(["git", "-C", str(repo), *cmd], check=True, timeout=300)
        else:
            subprocess.run(["git", "-C", str(repo), "sparse-checkout", "add", f"robots/{desc_name}"], check=True, timeout=300)
    actual = _sha256(desc / urdf_name)
    if actual != R1D_URDF_SHA256:
        raise RuntimeError(f"{urdf_name} checksum {actual} does not match the pinned {R1D_URDF_SHA256}")
    return desc


def r1d_base_mjcf() -> Path:
    """Convert the URDF to MJCF once and cache it; the file is replaced atomically since two processes may race."""
    desc = ensure_r1d()
    gen = asset_root() / "gen"
    gen.mkdir(parents=True, exist_ok=True)
    out = gen / f"r1d_base_{R1D_URDF_SHA256[:12]}.xml"
    if out.is_file():
        return out
    block = (f'<mujoco><compiler meshdir="{desc}/meshes" strippath="true" discardvisual="false" balanceinertia="true" '
             'fusestatic="false"/></mujoco>')
    urdf = (desc / "r1d.urdf").read_text()
    if re.search(r"<mujoco>.*?</mujoco>", urdf, flags=re.S):
        urdf = re.sub(r"<mujoco>.*?</mujoco>", block, urdf, count=1, flags=re.S)
    else:
        urdf = re.sub(r"(<robot[^>]*>)", r"\1" + block, urdf, count=1)
    pid = os.getpid()
    tmp = gen / f"r1d.{pid}.urdf"
    tmp.write_text(urdf)
    import mujoco
    model = mujoco.MjModel.from_xml_path(str(tmp))
    mujoco.mj_saveLastXML(f"{out}.{pid}", model)
    os.replace(f"{out}.{pid}", out)
    tmp.unlink()
    return out
