#!/usr/bin/env python3
"""livox_cap - record Livox Mid-360 points (+ IMU) arriving at the NX to an .npz.   python3 livox_cap.py OUT.npz [SECONDS=2.0]

Livox SDK2 UDP: points -> :56301 (36-byte header, data_type 1 = int32 x, y, z in mm + reflectivity u8 + tag u8,
96 points per packet), IMU -> :56401 (36-byte header + 6 float32: gyro xyz rad/s, acc xyz g).
Header: version u8, length u16, time_interval u16 (0.1 us), dot_num u16, udp_cnt u16, frame_cnt u8, data_type u8,
time_type u8, reserved 12, crc32 u32, timestamp u64 (ns).
Output arrays: xyz (N,3) float32 metres in the LIDAR frame, refl (N,) u8, tag (N,) u8, t (N,) float64 device seconds,
imu (M,7) = t, gx, gy, gz, ax, ay, az; t_host0 / t_host1 = host wall time of the first / last packet.
Works with python 3.8 + numpy 1.17 (system python) and the venv."""
import socket
import struct
import sys
import time

import numpy as np

HDR = 36


def capture(seconds=2.0, want_imu=True):
    sp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
    sp.bind(("", 56301)); sp.setblocking(False)
    si = None
    if want_imu:
        si = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        si.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        si.bind(("", 56401)); si.setblocking(False)
    pk, ik = [], []
    t0 = time.time(); th0 = th1 = None
    while time.time() - t0 < seconds + 0.05:
        got = False
        try:
            while True:
                d = sp.recv(2048); got = True
                th1 = time.time()
                if th0 is None: th0 = th1
                pk.append(d)
        except BlockingIOError:
            pass
        if si is not None:
            try:
                while True:
                    ik.append(si.recv(256)); got = True
            except BlockingIOError:
                pass
        if not got:
            time.sleep(0.0005)
    sp.close()
    if si is not None: si.close()
    xyz, refl, tag, ts = [], [], [], []
    dt_pt = np.dtype([("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("r", "u1"), ("g", "u1")])
    for d in pk:
        if len(d) < HDR or d[10] != 1:
            continue
        n = struct.unpack_from("<H", d, 5)[0]
        tint = struct.unpack_from("<H", d, 3)[0] * 1e-7          # 0.1 us units -> s (duration of this packet)
        t = struct.unpack_from("<Q", d, 28)[0] * 1e-9
        a = np.frombuffer(d, dt_pt, count=n, offset=HDR)
        xyz.append(np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float32) / 1000.0)
        refl.append(a["r"].copy()); tag.append(a["g"].copy())
        ts.append(t + np.arange(n) * (tint / max(n, 1)))
    imu = []
    for d in ik:
        if len(d) >= HDR + 24:
            imu.append((struct.unpack_from("<Q", d, 28)[0] * 1e-9,) + struct.unpack_from("<6f", d, HDR))
    out = {"xyz": np.concatenate(xyz) if xyz else np.zeros((0, 3), np.float32),
           "refl": np.concatenate(refl) if refl else np.zeros(0, np.uint8),
           "tag": np.concatenate(tag) if tag else np.zeros(0, np.uint8),
           "t": np.concatenate(ts) if ts else np.zeros(0),
           "imu": np.array(imu, float).reshape(-1, 7), "t_host0": th0 or 0.0, "t_host1": th1 or 0.0, "npk": len(pk)}
    return out


if __name__ == "__main__":
    out_f = sys.argv[1]
    sec = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
    o = capture(sec)
    np.savez_compressed(out_f, **o)
    v = o["xyz"]; ok = np.abs(v).sum(1) > 0
    print("livox: packets %d points %d (non-zero %d) imu %d | acc mean (g) %s" % (
        o["npk"], len(v), int(ok.sum()), len(o["imu"]), np.round(o["imu"][:, 4:7].mean(0), 4).tolist() if len(o["imu"]) else None), flush=True)
