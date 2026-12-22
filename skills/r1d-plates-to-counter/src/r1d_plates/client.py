"""client - tiny JSON-line client for the controller daemon (controller/r1ctl_ff.py, TCP 127.0.0.1:7777 on the NX; was r1c.py).

One request per line: {"cmd": ..., **args} -> {"ok": true, ...} or {"ok": false, "err": ...} (raised as RuntimeError).
See the controller module docstring for the protocol. Port: $R1CTL_PORT (the controller reads the same variable), default 7777."""
import json
import math
import os
import socket
import time


class BaseStall(RuntimeError):
    """the base did not move as commanded (blocked / slipping): the caller must not continue a relative sequence."""


class R1C:
    def __init__(self, host="127.0.0.1", port=None, timeout=30.0):
        port = int(os.environ.get("R1CTL_PORT", "7777")) if port is None else port
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.f = self.s.makefile("rw", buffering=1)

    def call(self, cmd, **kw):
        self.f.write(json.dumps({"cmd": cmd, **kw}) + "\n")
        rep = json.loads(self.f.readline())
        if not rep.get("ok"):
            raise RuntimeError(f"r1ctl {cmd}: {rep.get('err')}")
        return rep

    def state(self):
        return self.call("state")

    def wait(self, what=("arm", "base", "lift"), timeout=30.0, poll=0.1):
        """Block (pinging r1ctl so its client-silence guard stays happy) until the listed actions are done."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            b = self.call("busy")
            if not any(b[w] for w in what):
                return True
            time.sleep(poll)
        self.call("stop")
        raise TimeoutError(f"r1ctl {what} still busy after {timeout} s (stopped)")

    def move(self, T=None, wait=True, **targets):
        r = self.call("move", targets=targets, T=T)
        if wait:
            self.wait(("arm",), timeout=r["T"] + 10)
        return r["T"]

    def engage(self): return self.call("engage")
    def release(self): return self.call("release")
    def hold(self): return self.call("hold")
    def stop(self): return self.call("stop")

    def turn(self, rad, w=0.25, wait=True):
        """closed-loop IMU turn. Raises BaseStall when the heading does not follow: 2026-11-13 a left turn spun the
        wheels for 17 s (state_vel -0.15 rad/s) with the IMU yaw unchanged, r1ctl timed out silently and the script
        drove on in the wrong direction."""
        y0 = self.state()["odom"][2]          # UNWRAPPED heading (r1ctl odom yaw); "yaw" is the raw IMU angle in +-pi
        self.call("turn", rad=rad, w=w)
        if not wait:
            return
        t0, tmo = time.time(), 10 + abs(rad) / max(w, 0.05) * 3
        while True:
            if not self.call("busy")["base"]:
                break
            el = time.time() - t0
            if el > tmo:
                self.call("stop")
                raise TimeoutError(f"r1ctl turn still busy after {tmo:.0f} s (stopped)")
            if el > 3.0 and abs(rad) > 0.12 and abs(self.state()["odom"][2] - y0) < 0.02:
                self.call("stop")
                raise BaseStall(f"turn {rad:+.2f} rad: wheels driven for 3 s but the heading did not change "
                                f"(base blocked or wheels slipping) - stopped")
            time.sleep(0.1)
        if True:
            # final HEADING modulo 2 pi: r1ctl turns by the shortest path to yaw + rad, so turn(pi) (and turn_to(pi + a
            # small correction)) may go either way (harness: -179 deg for +180) - same heading, symmetric sweep. The raw
            # +-pi "yaw" also read every turn across +-pi as ~2 pi off. Both gave a false BaseStall with the plate held.
            dy = self.state()["odom"][2] - y0
            if abs(math.atan2(math.sin(dy - rad), math.cos(dy - rad))) > max(0.10, 0.15 * min(abs(rad), math.pi)):
                raise BaseStall(f"turn {rad:+.2f} rad ended at {dy:+.2f} rad")

    def drive(self, m, v=0.1, wait=True):
        self.call("drive", m=m, v=v)
        if wait: self.wait(("base",), timeout=10 + abs(m) / max(v, 0.03) * 3)

    def lift(self, z, rate=25.0, wait=True):
        self.call("lift", z=z, rate=rate)
        if wait: self.wait(("lift",), timeout=60)

    def base(self, vx=0.0, wz=0.0, ttl=0.3):
        return self.call("base", vx=vx, wz=wz, ttl=ttl)
