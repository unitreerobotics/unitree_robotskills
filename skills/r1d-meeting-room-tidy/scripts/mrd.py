"""mrd.py - keeps ONE ssh connection to the NX open, so that a command does not pay for starting Python, importing
paramiko and logging in again (measured 2026-11-30: 6.2 s per command, 13.1 s per picture copy).

Started on the laptop by scripts/mrd_start.sh; listens on 127.0.0.1:8096 (MRD_PORT).
  GET  /ping              -> "mrd ok <host>"
  POST /run?t=SECONDS     -> body = a shell script; runs it on the NX (bash -s); answers stdout, "[stderr]" block, "[rc=N]"
  GET  /pics?dst=REL_DIR  -> copies $R1_NX_MR_HOME/peek/*.jpg that CHANGED since the last copy into <skill root>/REL_DIR;
                             prints one "get <path>" line per file
mr.sh uses it when /ping answers and falls back to the plain SSH path (nxs.sh / nx_get.py) when it does not.
Settings come from the environment (scripts/_nx_common.sh, .env): R1_NX_HOST, R1_SSH_USER, R1_SSH_PW, R1_NX_MAC,
R1_NX_IFACE, R1_NX_MR_HOME. The robot is recognised by the MAC of R1_NX_IFACE, never by the SSH host key.
No motion logic lives here. A robot command is never sent a second time.
"""
import os
import re
import shlex
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import paramiko

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_lock = threading.Lock()
_conn = {"host": None, "c": None, "sftp": None}
_seen = {}                      # remote picture path -> (mtime, size) at the last copy


def _host():
    h = os.environ.get("R1_NX_HOST")
    if h:
        return h.strip()
    f = os.environ.get("R1_NX_HOST_FILE")
    if f:
        if f.startswith("~/"):                     # a laptop file: "~" is the laptop user's home
            f = os.path.join(os.path.expanduser("~"), f[2:])
        if os.path.exists(f):
            return open(f).read().strip()
    raise RuntimeError("R1_NX_HOST is not set (see .env.example)")


_peek_path = []


def _peek():
    """the robot's picture directory as an ABSOLUTE path. R1_NX_MR_HOME may start with "~" (the robot's home):
    os.path.expanduser here would give the laptop user's home and the picture copy would silently find nothing,
    so the "~" is expanded by the robot's own shell. 2026-12-21: that shell command has to leave the "~"
    unquoted - shlex.quote(h) quoted it, the robot printed the literal "~/mr" and SFTP (which does not expand
    a "~" either) listed nothing: with the default setting the picture copy through this keeper copied no
    picture. The same rule as r1_quote: a leading "~/" stays expandable, nothing else the shell could expand is.
    """
    if not _peek_path:
        h = os.environ.get("R1_NX_MR_HOME", "~/mr")
        if h.startswith("~"):
            q = "~/" + shlex.quote(h[2:]) if h.startswith("~/") else shlex.quote(h)
            _, o, _ = client().exec_command("printf %s " + q, timeout=10)
            h = o.read().decode().strip()
        _peek_path.append(h.rstrip("/") + "/peek")
    return _peek_path[0]


def client():
    """the open connection (a new one when the address changed or the old one died)"""
    with _lock:
        host, c = _host(), _conn["c"]
        alive = c is not None and c.get_transport() is not None and c.get_transport().is_active()
        if alive and _conn["host"] == host:
            try:                                     # a connection that died quietly (Wi-Fi drop) shows here, BEFORE anything is sent
                c.get_transport().send_ignore()
                return c
            except Exception:
                pass
        if c is not None:
            try:
                c.close()
            except Exception:
                pass
        want = (os.environ.get("R1_NX_MAC") or "").strip().lower()
        iface = os.environ.get("R1_NX_IFACE") or "eth10"
        if not want:
            raise RuntimeError("R1_NX_MAC is not set: the robot cannot be identified, refusing")
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", iface):      # 2026-12-21: as in nx.py - the name reaches the NX shell
            raise RuntimeError(f"bad R1_NX_IFACE {iface!r}")
        c = paramiko.SSHClient(); c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        c.connect(host, username=os.environ.get("R1_SSH_USER", "unitree"), password=os.environ["R1_SSH_PW"], timeout=10,
                  allow_agent=False, look_for_keys=False)
        c.get_transport().set_keepalive(15)
        _, o, _ = c.exec_command(f"cat /sys/class/net/{iface}/address", timeout=10)
        mac = o.read().decode().strip().lower()
        if mac != want:
            c.close()
            raise RuntimeError(f"{iface} MAC {mac!r} != R1_NX_MAC: NOT OUR NX, refusing")
        _conn.update(host=host, c=c, sftp=None)
        _seen.clear()
        return c


def run(script, t):
    c = client()
    i, o, e = c.exec_command("bash -s", timeout=float(t), get_pty=False)
    i.write(script); i.channel.shutdown_write()
    out = o.read().decode("utf-8", "replace"); err = e.read().decode("utf-8", "replace")
    rc = o.channel.recv_exit_status()
    # no masking of the login here: a short password would turn every number that contains it into ***
    return out + (("\n[stderr]\n" + err) if err else "") + "\n[rc=%d]\n" % rc


def pics(dst):
    c = client()
    with _lock:
        if _conn["sftp"] is None:
            _conn["sftp"] = c.open_sftp()
        s = _conn["sftp"]
    peek = _peek()
    d = os.path.join(ROOT, dst); os.makedirs(d, exist_ok=True)
    lines = []
    for a in s.listdir_attr(peek):
        if not a.filename.endswith(".jpg"):
            continue
        rp, key = peek + "/" + a.filename, (a.st_mtime, a.st_size)
        lp = os.path.join(d, a.filename)
        if _seen.get(rp) == key and os.path.exists(lp):
            continue
        s.get(rp, lp); _seen[rp] = key
        lines.append("get " + rp)
    return "\n".join(lines) + ("\n" if lines else "")


class H(BaseHTTPRequestHandler):
    def _send(self, code, text):
        b = text.encode("utf-8", "replace")
        self.send_response(code); self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

    def _do(self, fn, again=False):
        try:
            self._send(200, fn())
        except Exception as ex:
            with _lock:
                _conn["c"] = None; _conn["sftp"] = None
            if not again:                            # a robot command is NEVER sent a second time (it may have started moving)
                return self._send(500, "MRD ERROR: %s: %s\n" % (type(ex).__name__, ex))
            try:
                self._send(200, fn())
            except Exception as ex2:
                self._send(500, "MRD ERROR: %s: %s\n" % (type(ex2).__name__, ex2))

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/ping":
            try:
                self._send(200, "mrd ok %s\n" % _host())
            except Exception as ex:
                self._send(500, "MRD ERROR: %s: %s\n" % (type(ex).__name__, ex))
        elif u.path == "/pics":
            dst = (parse_qs(u.query).get("dst") or ["peek"])[0]
            self._do(lambda: pics(dst), again=True)   # pictures only: a retry cannot move anything
        else:
            self._send(404, "not found\n")

    def do_POST(self):
        u = urlparse(self.path)
        if u.path != "/run":
            return self._send(404, "not found\n")
        t = float((parse_qs(u.query).get("t") or ["120"])[0])
        body = self.rfile.read(int(self.headers.get("Content-Length", "0"))).decode("utf-8", "replace")
        self._do(lambda: run(body, t))

    def log_message(self, *a):
        pass


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", int(os.environ.get("MRD_PORT", "8096"))), H).serve_forever()
