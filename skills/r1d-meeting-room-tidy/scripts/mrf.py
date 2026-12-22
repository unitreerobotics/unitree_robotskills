"""mrf.py - the FAST PATH for mr.sh robot verbs (2026-12-01; operator: "把传输链路和命令延时这种压缩到极致").

Started on the laptop by scripts/mrf_start.sh; listens on 127.0.0.1:8094 (MRF_PORT).
  POST /verb   body = lines: who (MR_WHO), the verb, its arguments (one per line; a `dry` line first for a dry run)
               -> runs the verb on the robot exactly as mr.sh does, copies the pictures that changed, writes the
                  cmd_live.log line; answers the verb's output
With MR_FAST=1 (or the file runs/fast_on) mr.sh sends every robot verb as ONE request to this service instead of
starting about twenty programs per verb (each costs 0.1 s in git-bash). When the service is not there at all mr.sh
takes the plain path; a verb that was sent is never sent twice.
The connection code (address, MAC check, the kept-open connection) is mrd.py's - imported, not copied.
The per-verb timeouts and the list of verbs that copy no pictures are the ones in mr.sh: change both together.
No motion logic lives here.
"""
import os
import re
import shlex
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mrd  # noqa: E402  (client(): the kept-open, MAC-checked connection; _lock, _conn)

ROOT = mrd.ROOT
RUNS = os.path.join(ROOT, "runs")
PEEK_L = os.path.join(ROOT, "peek")
MARK = "__MRF_PEEK_LIST__"
T_VERB = {"patrol": 330, "stand": 220, "start": 260, "shift": 260, "around": 260, "goto": 260, "back": 260, "go": 260, "door": 260, "scan": 200, "inspect": 200, "drop": 200}
NO_PICS = {"status", "bin", "point", "todo", "mark", "here", "thing", "nogo"}
RES = re.compile(r" (DONE|FAILED)|STOPPED BY OPERATOR|MOTOR FAULT|Traceback")
RES_DRY = re.compile(r" (DONE|FAILED)|Traceback")
DROP = re.compile(r"^\[rc=\d+\]$|^\s*$")
_sftp_lock = threading.Lock()
_log_lock = threading.Lock()


ROBOT_ENV = ("R1CTL_IFACE", "R1D_URDF", "R1D_MODEL", "R1D_SELF_DATA", "R1D_FLOOR_CACHE", "R1CTL_REST_FILE",
             "R1D_POV_EVENTS", "MR_NO_REC")     # optional robot-side settings, exported only when .env sets them


def _q(v):
    """shell-quote a robot-side value; a leading "~/" stays unquoted so that the NX shell expands it to the login's
    home (shlex.quote would quote the "~" and the path would reach Python as a literal; same rule as r1_quote in
    _nx_common.sh)"""
    return "~/" + shlex.quote(v[2:]) if v.startswith("~/") else shlex.quote(v)


def _hdr():
    """the robot-side header, the same as r1_hdr() in _nx_common.sh: the vendor environment only when R1_NX_ENV_SH names
    one (an empty value means the NX environment is ready as it is - then there is no `source` line at all), then the
    optional robot-side settings that are set. 2026-12-18: every value goes through _q (they used to be pasted raw
    into the header, so a value with a space, ;, $ or ` was executed by the NX shell)"""
    env_sh = os.environ.get("R1_NX_ENV_SH", "")
    s = ("source %s >/dev/null; unset R1D_ARM_LOWCMD\n" % _q(env_sh)) if env_sh else ""
    s += "export R1D_PKG=%s R1D_CTL_HOME=%s R1D_MR_HOME=%s R1D_POV_URL=%s R1_NX_ENV_SH=%s\n" % (
        _q(os.environ.get("R1_NX_PKG", "~/r1d_tidy")),
        _q(os.environ.get("R1_NX_CTL_HOME", "~/r1ctl")), _q(os.environ.get("R1_NX_MR_HOME", "~/mr")),
        _q(os.environ.get("R1_NX_POV_URL", "http://127.0.0.1:8099")), _q(env_sh))
    for v in ROBOT_ENV:
        if os.environ.get(v):
            s += "export %s=%s\n" % (v, _q(os.environ[v]))
    return s + "cd %s\n" % _q(os.environ.get("R1_NX_CTL_HOME", "~/r1ctl"))


def _touch(name):
    try:
        os.makedirs(RUNS, exist_ok=True)
        open(os.path.join(RUNS, name), "w").close()
    except OSError:
        pass


def _fetch(listing):
    """listing = lines "mtime size path" of the robot's peek pictures -> number copied (only those that differ from the laptop's)"""
    want = []
    for ln in listing:
        p = ln.split(None, 2)
        if len(p) != 3 or not p[2].endswith(".jpg"):
            continue
        mt, sz, rp = int(p[0]), int(p[1]), p[2]
        lp = os.path.join(PEEK_L, os.path.basename(rp))
        try:
            st = os.stat(lp)
            if st.st_size == sz and int(st.st_mtime) == mt:
                continue
        except OSError:
            pass
        want.append((rp, lp, mt))
    if not want:
        return 0
    os.makedirs(PEEK_L, exist_ok=True)
    c = mrd.client()
    with _sftp_lock:
        with mrd._lock:
            if mrd._conn["sftp"] is None:
                mrd._conn["sftp"] = c.open_sftp()
            s = mrd._conn["sftp"]
        for rp, lp, mt in want:
            s.get(rp, lp)
            os.utime(lp, (mt, mt))
    return len(want)


def verb(lines):
    # 2026-12-21: the log line, the busy file and the cmd_seen mark all carry the RAW MR_WHO, like mr.sh writes them
    # (mr.sh: `| ${MR_WHO:-main} |` in cmd_live.log and cmd_busy_$$). Sanitizing `who` here used to make the watcher
    # (scripts/watch_job.sh) fail to match a job name with a hyphen, a blank or Chinese characters on this path while
    # it matched on the plain one - and the mark file name is the sanitized form on both paths (mr.sh: WHOF=...).
    who = (lines[0] if lines else "") or "main"
    mark = re.sub(r"[^A-Za-z0-9_]", "_", who)
    args = [a for a in lines[1:]]
    if not args or not re.fullmatch(r"[a-z][a-z0-9_-]*", args[0]):
        return 400, "mr.sh: no verb\n"
    dry = args[0] == "dry"
    if dry:
        args = args[1:]
        if not args:
            return 400, "mr.sh: dry VERB [args]\n"
    v, rest = args[0], args[1:]
    qa = "".join(" " + shlex.quote(a) for a in rest)
    pkg = os.environ.get("R1_NX_PKG", "~/r1d_tidy")
    qpkg = _q(pkg)          # 2026-12-21: the package path is a robot-side setting like the ones of the header (mr.sh: r1_quote)
    if dry:
        T, cmd = 230, "MR_DRY=1 timeout 200 python %s/src/mr.py %s%s 2>&1 | grep -vE '^EV'" % (qpkg, shlex.quote(v), qa)
    else:
        T = T_VERB.get(v, 150)
        cmd = "timeout %d python %s/src/d4run.py %s/src/mr.py %s%s 2>&1 | grep -vE '^EV|dry move'" % (T, qpkg, qpkg, shlex.quote(v), qa)
        T += 10
    with_pics = (not dry) and v not in NO_PICS
    script = _hdr() + cmd + "\n"
    if with_pics:
        # 2026-12-21: the directory is quoted like the ones of the header (nx_get.py got the same on the plain path). A
        # robot home with a blank used to be split by the NX shell here: stat looked at two paths, the listing came back
        # empty and the pictures were silently not copied ("pictures copied: 0").
        script += "echo %s; stat -c '%%Y %%s %%n' \"$R1D_MR_HOME\"/peek/*.jpg 2>/dev/null\n" % MARK
    shown = ("dry " if dry else "") + v + " " + " ".join(rest)
    t0 = time.time()
    _touch("cmd_seen_" + mark)
    busy = os.path.join(RUNS, "cmd_busy_f%d_%d" % (os.getpid(), threading.get_ident()))
    out, sent, err = "", False, None
    try:
        if not dry:
            try:
                with open(busy, "w") as f:
                    f.write("%d %d %s %s\n" % (int(t0), T + 100, who, shown))
            except OSError:
                pass
        c = mrd.client()                                    # reconnects here when the old connection has died: nothing sent yet
        i, o, e = c.exec_command("bash -s", timeout=float(T + 25), get_pty=False)
        sent = True
        i.write(script); i.channel.shutdown_write()
        out = o.read().decode("utf-8", "replace")
        er = e.read().decode("utf-8", "replace")
        o.channel.recv_exit_status()
        if er:
            out += "\n[stderr]\n" + er
    except Exception as ex:  # noqa: BLE001
        err = "%s: %s" % (type(ex).__name__, ex)
        with mrd._lock:
            mrd._conn["c"] = None; mrd._conn["sftp"] = None
    body, _, listing = out.partition(MARK)
    keep = [ln for ln in body.replace("\r", "").split("\n") if not DROP.match(ln)]
    if err:
        keep.append("MRF ERROR %s: %s" % ("- CONNECTION LOST while the command was running, it may still be running on the robot (it is NOT sent again)" if sent
                                          else "- the command was NOT sent (no connection to the robot)", err))
    text = "\n".join(keep) + ("\n" if keep else "")
    if with_pics and not err:
        try:
            n = _fetch([ln for ln in listing.replace("\r", "").split("\n") if ln.strip()])
            text += "pictures copied: %d\npictures: %s/  (head view scan_top scan_zoom scan_cam floor_top search check inspect_* gather grasp into sw_deep wrist_* door_down door_push door_pushed door_swept door_pull door_grip door_latch way_ahead way_out way2_ahead way2_out map stops)\n" % (n, PEEK_L)
        except Exception as ex:  # noqa: BLE001
            text += "pictures NOT copied (%s: %s) - mr.sh pics\n" % (type(ex).__name__, ex)
            with mrd._lock:
                mrd._conn["sftp"] = None
    res = None
    for ln in keep:
        if (RES_DRY if dry else RES).search(ln):
            res = ln
    line = "%s | %s | %ds | %s | %s\n" % (time.strftime("%m-%d %H:%M:%S"), who, int(round(time.time() - t0)), shown,
                                          (res[:260] if res else "NO RESULT LINE (timeout / connection / blocked?)"))
    with _log_lock:
        try:
            with open(os.path.join(RUNS, "cmd_live.log"), "a", encoding="utf-8", newline="\n") as f:
                f.write(line)
        except OSError:
            pass
    try:
        os.remove(busy)
    except OSError:
        pass
    _touch("cmd_seen_" + mark)
    return 200, text


class H(BaseHTTPRequestHandler):
    def _send(self, code, text):
        b = text.encode("utf-8", "replace")
        self.send_response(code); self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

    def do_GET(self):
        if self.path.startswith("/ping"):
            try:
                self._send(200, "mrf ok %s\n" % mrd._host())
            except Exception as ex:
                self._send(500, "MRF ERROR %s: %s\n" % (type(ex).__name__, ex))
        else:
            self._send(404, "not found\n")

    def do_POST(self):
        if not self.path.startswith("/verb"):
            return self._send(404, "not found\n")
        raw = self.rfile.read(int(self.headers.get("Content-Length", "0"))).decode("utf-8", "replace").replace("\r", "")
        lines = raw.split("\n")
        while lines and lines[-1] == "":
            lines.pop()
        try:
            code, text = verb(lines)
        except Exception as ex:  # noqa: BLE001
            code, text = 500, "MRF ERROR %s: %s\n" % (type(ex).__name__, ex)
        self._send(code, text)

    def log_message(self, *a):
        pass


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", int(os.environ.get("MRF_PORT", "8094"))), H).serve_forever()
