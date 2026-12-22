"""armff - arm gravity (+ optional friction) feed-forward for the R1 A7D, numpy only.

Source of the numbers: link <inertial> mass / COM of a URDF; default models/r1d_calibrated.urdf
(sha256 ba882868..., = r1_d1 v5m, fitted on ANOTHER R1 unit on 2026-11-11). The stock URDF (r1d.urdf in this
directory, sha256 39ad1a20...) has no fitted inertia: ArmGravity() only reads it when it is asked for by name.
Our own code - nothing is imported from r1_d1.

Model assumptions (state them wherever this is used):
  * gravity is -z of the torso/manip frame: the lift is a vertical prismatic stage and the waist only yaws about a
    vertical axis, so neither changes the arm joint torques; the base is assumed level (measured IMU roll -0.57 deg,
    pitch +1.4 deg -> <= 2.5 % torque error);
  * each chain body lumps every link rigidly carried by it (gripper base, camera, fingers AT ZERO TRAVEL);
  * no payload, no inertial (acceleration) term - arm speeds <= ~0.5 rad/s;
  * the result is the HOLDING torque the motor must supply (same sign convention as lowstate tau_est / LowCmd tau);
  * optional per-joint scale (fine-tune, from t2_gravity) and friction table (from t3_friction) JSON files.

  g = ArmGravity()                       # calibrated URDF
  g.torque("left", q7)                   # (7,) Nm
  g.torque_batch("right", Q)             # (N, 7)
  g.friction("left", tau_g, direction, velocity)   # Coulomb (const + load * |g|) * direction + viscous * velocity
"""
import hashlib
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CAL_URDF = os.path.join(HERE, "models", "r1d_calibrated.urdf")
STOCK_URDF = os.path.join(HERE, "r1d.urdf")             # the vendor model next to this file, not below models/
CAL_SHA = "ba8828685a366053620b720657ae1bdb2f10c72cda7c77150cdf53919618bc7d"
STOCK_SHA = "39ad1a206c34c3deecd33745ccda0c0c94ece4195f674dfbaf950f567f08809c"
ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")
SIDES = ("left", "right")
G_VEC = np.array([0.0, 0.0, -9.81])
TAU_LIM = np.array([20.0, 20.0, 12.0, 12.0, 12.0, 4.0, 4.0])   # Nm, well inside the URDF effort limits (60/33/10)


def _vec(s):
    return np.array([float(v) for v in (s or "0 0 0").split()])


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axang_batch(a, t):
    """(N,3,3) rotations about unit axis a by angles t (N,)."""
    a = np.asarray(a, float) / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    s, c = np.sin(t)[:, None, None], np.cos(t)[:, None, None]
    return np.eye(3)[None] + s * K[None] + (1 - c) * (K @ K)[None]


def sha256(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


class ArmGravity:
    def __init__(self, urdf=CAL_URDF, scales=None, friction_table=None, expect_sha=None):
        self.path = urdf
        self.sha = sha256(urdf)
        if expect_sha is not None and self.sha != expect_sha:
            raise RuntimeError(f"armff: {urdf} sha256 {self.sha[:12]} != expected {expect_sha[:12]}")
        root = ET.parse(urdf).getroot()
        self.J, inert = {}, {}
        for j in root.findall("joint"):
            o = j.find("origin")
            a = j.find("axis")
            d = j.find("dynamics")
            self.J[j.get("name")] = dict(
                type=j.get("type"), parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                xyz=_vec(o.get("xyz") if o is not None else None), R=_rpy(*_vec(o.get("rpy") if o is not None else None)),
                axis=_vec(a.get("xyz")) if a is not None else np.array([1.0, 0, 0]),
                dyn={k: float(v) for k, v in (d.attrib.items() if d is not None else ())})
        for link in root.findall("link"):
            i = link.find("inertial")
            if i is not None:
                o = i.find("origin")
                inert[link.get("name")] = (float(i.find("mass").get("value")), _vec(o.get("xyz") if o is not None else None))
        self.chain = {}
        for side in SIDES:
            names = [f"{side}_{a}_joint" for a in ARM]
            links = [self.J[n]["child"] for n in names]
            # orientation of the shoulder-pitch parent frame in the torso frame (only fixed / prismatic / yaw joints above)
            Rb = self._root_rotation(self.J[names[0]]["parent"])
            bodies = []
            for link in links:
                m, h = 0.0, np.zeros(3)
                for name, off, Rl in self._attached(link, set(links)):
                    if name in inert:
                        mm, com = inert[name]
                        m += mm
                        h += mm * (off + Rl @ com)
                bodies.append((m, h))
            self.chain[side] = dict(names=names, Rb=Rb, bodies=bodies,
                                    xyz=[self.J[n]["xyz"] for n in names], R=[self.J[n]["R"] for n in names],
                                    axis=[self.J[n]["axis"] / np.linalg.norm(self.J[n]["axis"]) for n in names],
                                    coulomb=np.array([self.J[n]["dyn"].get("friction", 0.0) for n in names]),
                                    viscous=np.array([self.J[n]["dyn"].get("damping", 0.0) for n in names]),
                                    load=np.array([self.J[n]["dyn"].get("load_friction", 0.0) for n in names]))
        self.scales = {s: np.ones(7) for s in SIDES}
        if scales:
            sc = json.load(open(scales)) if isinstance(scales, str) else scales
            for s in SIDES:
                v = np.asarray(sc[s], float)
                if v.shape != (7,) or not np.all((v > 0.5) & (v < 2.0)):
                    raise ValueError(f"armff: implausible gravity scales for {s}: {v}")
                self.scales[s] = v
        if friction_table:
            ft = json.load(open(friction_table)) if isinstance(friction_table, str) else friction_table
            for s in SIDES:
                c = np.asarray(ft[s]["coulomb"], float)
                if c.shape != (7,) or np.any(c < 0) or np.any(c > 3.0):
                    raise ValueError(f"armff: implausible friction table for {s}: {c}")
                self.chain[s]["coulomb"] = c
                self.chain[s]["load"] = np.asarray(ft[s].get("load", np.zeros(7)), float)
                self.chain[s]["viscous"] = np.asarray(ft[s].get("viscous", np.zeros(7)), float)

    def _root_rotation(self, link):
        R = np.eye(3)
        path = []
        while True:
            par = [n for n, j in self.J.items() if j["child"] == link]
            if not par:
                break
            path.append(par[0])
            link = self.J[par[0]]["parent"]
        for n in reversed(path):
            j = self.J[n]
            if j["type"] == "revolute" and abs(abs(j["axis"][2]) - 1.0) > 1e-9:
                raise RuntimeError(f"armff: non-vertical revolute joint {n} above the arm - gravity assumption broken")
            R = R @ j["R"]               # revolute joints above the arm are vertical (waist yaw) -> taken at 0
        return R

    def _attached(self, link, chain_links):
        out = [(link, np.zeros(3), np.eye(3))]
        for n, j in self.J.items():
            if j["parent"] != link or j["child"] in chain_links:
                continue
            for name, p, Rl in self._attached(j["child"], chain_links):
                out.append((name, j["xyz"] + j["R"] @ p, j["R"] @ Rl))   # fingers / camera at zero joint value
        return out

    def torque_batch(self, side, Q, scaled=True):
        Q = np.atleast_2d(np.asarray(Q, float))
        N = len(Q)
        ch = self.chain[side]
        R = np.repeat(ch["Rb"][None], N, 0)
        p = np.zeros((N, 3))
        P, Rs, A = [], [], []
        for k in range(7):
            p = p + np.einsum("nij,j->ni", R, ch["xyz"][k])
            R = R @ ch["R"][k]
            A.append(np.einsum("nij,j->ni", R, ch["axis"][k]))
            R = R @ _axang_batch(ch["axis"][k], Q[:, k])
            P.append(p.copy())
            Rs.append(R.copy())
        tau = np.zeros((N, 7))
        # moment of body k about joint j: ((p_k - p_j) m_k + R_k h_k) x g ; holding torque = -axis_j . sum
        W = [P[k] * ch["bodies"][k][0] + np.einsum("nij,j->ni", Rs[k], ch["bodies"][k][1]) for k in range(7)]
        M = [ch["bodies"][k][0] for k in range(7)]
        for j in range(7):
            s = np.zeros((N, 3))
            for k in range(j, 7):
                s += W[k] - M[k] * P[j]
            tau[:, j] = -np.einsum("ni,ni->n", A[j], np.cross(s, G_VEC))
        if scaled:
            tau = tau * self.scales[side]
        return tau

    def torque(self, side, q, scaled=True):
        return self.torque_batch(side, q, scaled)[0]

    def friction(self, side, tau_g, direction=None, velocity=None):
        ch = self.chain[side]
        out = np.zeros(7)
        if direction is not None:
            out += (ch["coulomb"] + ch["load"] * np.abs(tau_g)) * np.asarray(direction, float)
        if velocity is not None:
            out += ch["viscous"] * np.asarray(velocity, float)
        return out

    def feedforward(self, side, q, scale=1.0):
        """scale * gravity, clipped to TAU_LIM (what r1ctl_ff sends)."""
        return np.clip(scale * self.torque(side, q), -TAU_LIM, TAU_LIM)


if __name__ == "__main__":
    import sys
    g = ArmGravity(sys.argv[1] if len(sys.argv) > 1 else CAL_URDF)
    print("urdf", g.path, g.sha[:12])
    for side, q in (("left", [0.0] * 7), ("left", [0.06, 0.10, 0.0, 1.40, 0.0, 0.09, 0.0]),
                    ("left", [-0.1985, 0.6207, -0.4117, 0.0445, 0.9356, -0.1666, -0.431])):
        print(side, q, np.round(g.torque(side, q), 3).tolist())
