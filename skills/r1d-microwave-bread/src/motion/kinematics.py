"""Inverse kinematics on a robot-only model. It needs no scene, so it also works for the real robot."""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from typing import Dict, Optional, Sequence

import mujoco
import numpy as np

# The null-space posture goal of solve(rest=...), per iteration:
REST_GAIN = 0.15      # share of the way to the rest posture
LIMIT_GAIN = 0.2      # most push away from a joint limit (rad)
LIMIT_BAND_RAD = 0.25 # band next to a joint limit where that push acts (rad)
REST_TOL_RAD = 1e-3   # posture step that ends the solve once the task is met (rad)


@dataclass
class IkSolution:
    q: Dict[str, float]
    error_m: float
    tilt_deg: Optional[float]


# Whole-robot tilt, not model joints (rad, base frame): roll left side up positive, pitch forward down positive.
TILT = ("base_roll", "base_pitch")


def tilt_matrix(yaw: float, roll: float, pitch: float) -> np.ndarray:
    """The world rotation that tilts a robot heading `yaw` by `roll` and `pitch` in its own frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return Rz @ Ry @ Rx @ Rz.T


class Kinematics:
    def __init__(self, xml: str):
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        # Held from set_state to the last read of d, so no other thread's state leaks in; a holder may call solve().
        self.lock = threading.RLock()
        # Name lookups once: each MuJoCo call gives up the interpreter lock, which is slow in a busy service.
        self._jids: Dict[str, int] = {}
        self._qadr: Dict[str, int] = {}
        # The body that carries the base's joints, and where it stands untilted (TILT).
        self._base = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "base")
        if self._base >= 0:
            self._base_pos0 = self.m.body_pos[self._base].copy()
            self._base_quat0 = self.m.body_quat[self._base].copy()
        self.tilt = (0.0, 0.0)

    def _jid(self, name: str) -> int:
        j = self._jids.get(name)
        if j is None:
            j = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, name)
            if j < 0:
                raise ValueError(f"unknown joint {name}")
            self._jids[name] = j
            self._qadr[name] = int(self.m.jnt_qposadr[j])
        return j

    def set_state(self, state: Dict[str, float]) -> None:
        """Set joint values in d; a state with base_x also sets the tilt (level if none is given)."""
        qpos, qadr = self.d.qpos, self._qadr
        if "base_x" in state and self._base >= 0:
            self._set_tilt(float(state["base_x"]), float(state["base_y"]), float(state["base_yaw"]),
                           float(state.get("base_roll", 0.0)), float(state.get("base_pitch", 0.0)))
        for name, v in state.items():
            if name in TILT:
                continue
            a = qadr.get(name)
            if a is None:
                self._jid(name)
                a = qadr[name]
            qpos[a] = v

    def _set_tilt(self, x: float, y: float, yaw: float, roll: float, pitch: float) -> None:
        """Tilt the base's carrier body by roll and pitch (rad) about the floor point (x, y) below the base."""
        if (roll, pitch) == self.tilt == (0.0, 0.0):
            return
        self.tilt = (roll, pitch)
        M = tilt_matrix(yaw, roll, pitch)
        P = np.array([x, y, 0.0])
        self.m.body_pos[self._base] = P + M @ (self._base_pos0 - P)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, M.reshape(-1))
        out = np.zeros(4)
        mujoco.mju_mulQuat(out, q, self._base_quat0)
        self.m.body_quat[self._base] = out

    def body_pose(self, name: str) -> np.ndarray:
        """4x4 world pose of a body at the current state."""
        mujoco.mj_kinematics(self.m, self.d)
        b = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, name)
        if b < 0:
            raise ValueError(f"unknown body {name}")
        T = np.eye(4)
        T[:3, :3] = self.d.xmat[b].reshape(3, 3)
        T[:3, 3] = self.d.xpos[b]
        return T

    def gravity_torque(self, joints: Sequence[str]) -> np.ndarray:
        """Joint torques that hold the current state still against gravity (N m), from the model's masses."""
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        self.d.qvel[:] = 0.0
        mujoco.mj_comVel(self.m, self.d)
        out = np.zeros(self.m.nv)
        mujoco.mj_rne(self.m, self.d, 0, out)
        return np.array([out[self.m.jnt_dofadr[self._jid(j)]] for j in joints])

    def site(self, name: str) -> np.ndarray:
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, name)].copy()

    def restrict(self, name: str, lo: float, hi: float) -> None:
        """Narrow a joint's range to what the robot can be commanded to, so no solution lies where the arm clamps."""
        r = self.m.jnt_range[self._jid(name)]
        r[0], r[1] = max(float(r[0]), lo), min(float(r[1]), hi)

    def solve(self, site: str, pos: Sequence[float], free: Sequence[str], state: Dict[str, float], approach: Optional[Sequence[float]] = None,
              iters: int = 200, lam: float = 0.02, w_rot: float = 0.35, tol: float = 1.5e-3, close: Optional[Sequence[float]] = None,
              rot_tol: float = 0.02, rest: Optional[Dict[str, float]] = None, weights: Optional[Sequence[float]] = None,
              strict_close: bool = False) -> IkSolution:
        """Damped least squares from `state` for the site at pos (world, m): `approach` sets the site's x axis (finger
        direction), `close` its y axis (closing direction, either sign unless strict_close), `rest` pulls the posture
        toward it in the task's null space, and `weights` make a free joint costly to move."""
        with self.lock:  # one MjData: no other thread may set a state in it until this solve is done
            m, d = self.m, self.d
            self.set_state(state)
            sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, site)
            ids = [self._jid(n) for n in free]
            dofs = [int(m.jnt_dofadr[j]) for j in ids]
            adrs = [int(m.jnt_qposadr[j]) for j in ids]
            jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            target = np.asarray(pos, float)
            axis = None if approach is None else np.asarray(approach, float) / np.linalg.norm(approach)
            close_axis = None if close is None else np.asarray(close, float) / np.linalg.norm(close)
            winv = None if weights is None else 1.0 / np.asarray(weights, float)
            q_rest = None if rest is None else np.array([rest.get(n, float(d.qpos[a])) for n, a in zip(free, adrs, strict=False)])
            q_lo = np.array([m.jnt_range[j][0] if m.jnt_limited[j] else -np.inf for j in ids])
            q_hi = np.array([m.jnt_range[j][1] if m.jnt_limited[j] else np.inf for j in ids])
            for _ in range(iters):
                mujoco.mj_kinematics(m, d)
                mujoco.mj_comPos(m, d)
                mujoco.mj_jacSite(m, d, jp, jr, sid)
                ep = target - d.site_xpos[sid]
                J, e = jp[:, dofs], ep
                rot = 0.0
                if axis is not None:
                    cur = d.site_xmat[sid].reshape(3, 3)[:, 0]
                    rot = math.acos(float(np.clip(cur @ axis, -1, 1)))
                    J = np.vstack([J, w_rot * jr[:, dofs]])
                    e = np.r_[ep, w_rot * np.cross(cur, axis)]
                if close_axis is not None:
                    cy = d.site_xmat[sid].reshape(3, 3)[:, 1]
                    want = close_axis if strict_close or cy @ close_axis >= 0 else -close_axis
                    J = np.vstack([J, w_rot * jr[:, dofs]])
                    e = np.r_[e, w_rot * np.cross(cy, want)]
                    # Count closing toward done: a turn about the fingers moves neither the tip nor the finger axis.
                    rot = max(rot, math.acos(float(np.clip(cy @ want, -1, 1))))
                done = np.linalg.norm(ep) < tol and rot < rot_tol
                if q_rest is None and winv is None:
                    if done:
                        break
                    dq = np.clip(J.T @ np.linalg.solve(J @ J.T + lam * np.eye(J.shape[0]), e), -0.08, 0.08)
                else:
                    Jw = J * (winv if winv is not None else 1.0)  # J W^-1
                    dq = Jw.T @ np.linalg.solve(Jw @ J.T + lam * np.eye(J.shape[0]), e)
                    if q_rest is not None:
                        q = np.array([d.qpos[a] for a in adrs])
                        grad = REST_GAIN * (q_rest - q)
                        # Inside LIMIT_BAND_RAD of a limit, push away, harder the closer.
                        grad += LIMIT_GAIN * (np.clip((q_lo + LIMIT_BAND_RAD - q) / LIMIT_BAND_RAD, 0, 1) ** 2
                                              - np.clip((q - q_hi + LIMIT_BAND_RAD) / LIMIT_BAND_RAD, 0, 1) ** 2)
                        if winv is not None:
                            grad = grad * winv
                        # Nearly undamped projector: a damped one leaks the posture step into the task, off target.
                        N = np.eye(len(free)) - Jw.T @ np.linalg.solve(Jw @ J.T + 1e-6 * np.eye(J.shape[0]), J)
                        null = N @ grad
                        if done and np.max(np.abs(null)) < REST_TOL_RAD:
                            break
                        dq = dq + null
                    elif done:
                        break
                    dq = np.clip(dq, -0.08, 0.08)
                for a, step, j in zip(adrs, dq, ids, strict=False):
                    lo, hi = m.jnt_range[j]
                    d.qpos[a] = float(np.clip(d.qpos[a] + step, lo + 0.005, hi - 0.005)) if m.jnt_limited[j] else d.qpos[a] + step
            mujoco.mj_kinematics(m, d)
            tilt = None
            if axis is not None:
                tilt = math.degrees(math.acos(float(np.clip(d.site_xmat[sid].reshape(3, 3)[:, 0] @ axis, -1, 1))))
            return IkSolution(q={n: float(d.qpos[a]) for n, a in zip(free, adrs, strict=False)}, error_m=float(np.linalg.norm(target - d.site_xpos[sid])), tilt_deg=tilt)
