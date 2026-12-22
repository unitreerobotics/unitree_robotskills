"""fake_ctl - a deterministic stand-in for the controller daemon (JSON lines over TCP) plus a tiny HTTP stub for the
dashboard (rec/status, events, snapshots), for offline equivalence tests. Never talks to a robot.

Physics is trivial and deterministic: arm / head / waist targets are reached at once (q = set), drive / turn / lift
move the odometry / lift exactly, a gripper commanded below HOLD_AT stalls at HOLD_AT (a plate between the jaws).
Every non-polling command (everything but state / busy) is appended to .log as received."""
import http.server
import json
import math
import socket
import socketserver
import threading

HOLD_AT = 0.66


class FakeCtl:
    def __init__(self, init_left, init_right, height=530.0):
        self.q = {"left": list(init_left), "right": list(init_right), "waist": [0.0], "head": [0.35, 0.0],
                  "grip_left": [0.5], "grip_right": [0.5]}
        self.height, self.odom, self.active, self.log = float(height), [0.0, 0.0, 0.0], True, []
        self.lock = threading.Lock()
        self.srv = socketserver.ThreadingTCPServer(("127.0.0.1", 0), self._handler())
        self.srv.daemon_threads = True
        self.port = self.srv.server_address[1]
        self.http = http.server.ThreadingHTTPServer(("127.0.0.1", 0), self._http_handler())
        self.http.daemon_threads = True
        self.url = f"http://127.0.0.1:{self.http.server_address[1]}"
        for s in (self.srv, self.http):
            threading.Thread(target=s.serve_forever, daemon=True).start()

    def close(self):
        for s in (self.srv, self.http):
            s.shutdown()
            s.server_close()

    # ------------------------------------------------------------------ controller protocol
    def state(self):
        return {"ok": True, "active": self.active, "q": json.loads(json.dumps(self.q)), "set": json.loads(json.dumps(self.q)),
                "height": self.height, "odom": list(self.odom), "yaw": self.odom[2], "events": [], "ls_age": 0.005}

    def handle(self, m):
        cmd = m.get("cmd")
        with self.lock:
            if cmd not in ("state", "busy"):
                self.log.append(m)
            if cmd == "state":
                return self.state()
            if cmd == "busy":
                return {"ok": True, "arm": False, "base": False, "lift": False}
            if cmd == "move":
                # 2026-12-21: the fake refuses what the real controller refuses (r1ctl_ff.py move(): an unknown group
                # is a KeyError, a wrong number of values or a target outside the limits is a ValueError). Before, any
                # key it did not know was accepted with {"ok": True}, so a misspelled joint in the packaged code
                # looked successful against the fake.
                for k, v in (m.get("targets") or {}).items():
                    if k in ("grip_left", "grip_right"):
                        v = float(v[0] if isinstance(v, list) else v)
                        self.q[k] = [HOLD_AT if v < HOLD_AT else v]
                    elif k in self.q:
                        vals = [float(x) for x in v] if isinstance(v, (list, tuple)) else [float(v)]
                        if len(vals) != len(self.q[k]):
                            return {"ok": False, "err": f"ValueError: {k}: need {len(self.q[k])} values"}
                        self.q[k] = vals
                    else:
                        return {"ok": False, "err": f"KeyError: {k!r}"}
                return {"ok": True, "T": float(m.get("T") or 1.0)}
            if cmd == "drive":
                y = self.odom[2]
                self.odom[0] += float(m["m"]) * math.cos(y)
                self.odom[1] += float(m["m"]) * math.sin(y)
                return {"ok": True}
            if cmd == "turn":
                self.odom[2] += float(m["rad"])
                return {"ok": True}
            if cmd == "lift":
                self.height = float(m["z"])
                return {"ok": True}
            if cmd == "release":
                self.active = False
                return {"ok": True}
            if cmd == "engage":
                self.active = True
                return {"ok": True}
            if cmd in ("hold", "stop", "base"):
                return {"ok": True}
            return {"ok": False, "err": f"fake: unknown {cmd}"}

    def _handler(self):
        fake = self

        class H(socketserver.StreamRequestHandler):
            def handle(self):
                for line in self.rfile:
                    if not line.strip():
                        continue
                    rep = fake.handle(json.loads(line))
                    self.wfile.write((json.dumps(rep) + "\n").encode())
                    self.wfile.flush()
        return H

    def _http_handler(self):
        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body=b"", ctype="application/json"):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path.startswith("/rec/status"):
                    return self._send(200, json.dumps({"recording": True, "name": "test"}).encode())
                return self._send(404)

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                self.rfile.read(n)
                return self._send(200, b"{}")
        return H


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p
