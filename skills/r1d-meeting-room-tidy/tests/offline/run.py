"""Dry-run launcher (no robot, no network):   python -I tests/offline/run.py VERB [args]

Loads the stand-ins next to this file (answers from the captured set tests/cap0) into sys.modules under the names
`r1c`, `cams`, `ev`, `sc` and `livox_cap`, BEFORE src/mr.py runs: `import r1c` / `import cams` / `from ev import ev` /
`import sc` / `import livox_cap` then find them instead of the real controller client, the live head-camera capture,
the event poster that would POST to the camera snapshot service, the HTTP helpers of selfcal (sc: /rec/status and
/snap/<name>.jpg) and the lidar recorder (livox_cap: two UDP sockets), whatever the sys.path order is. Every other
module is the real one from src/. Works under `python -I` (isolated: PYTHONPATH is ignored there), so dry.sh needs no
environment tricks.

Nothing a dry run does opens a socket: on top of the stand-ins this launcher replaces socket.socket,
socket.create_connection, socket.getaddrinfo and socket.gethostbyname by functions that raise a RuntimeError with
`offline` in the message.
A future code path that reaches for the network (a new helper in src/, a library that opens a connection by itself)
therefore fails loudly with that line instead of quietly talking to a live service on this machine. The replacement is
done in this process only; nothing outside the dry run is affected."""
import os
import runpy
import socket
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
MR = os.path.join(ROOT, "src", "mr.py")


_MSG = "offline run: this dry run may not open a socket (offline launcher tests/offline/run.py)"


def _no_socket(*a, **k):
    raise RuntimeError(_MSG)


class _NoSocket(socket.socket):
    """2026-12-21: socket.socket stays a CLASS (a module imported later that subclasses it or checks it with isinstance -
    ssl, socketserver, http.client - keeps working); only building one / connecting fails, with the launcher's message."""

    def __init__(self, *a, **k):
        raise RuntimeError(_MSG)

    def connect(self, *a, **k):
        raise RuntimeError(_MSG)


socket.socket = _NoSocket
for _n in ("create_connection", "getaddrinfo", "gethostbyname"):
    setattr(socket, _n, _no_socket)

sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, HERE)
import cams  # noqa: E402,F401
import ev  # noqa: E402,F401
import livox_cap  # noqa: E402,F401
import r1c  # noqa: E402,F401
import sc  # noqa: E402,F401
sys.argv = [MR] + sys.argv[1:]
runpy.run_path(MR, run_name="__main__")
