"""Transport for the independently deployed local robot controller."""
import json
from pathlib import Path
import socket

from .action import require


PROTOCOL = "r17a-motion-v1"
MAX_MESSAGE = 1_048_576


def exchange(path, request):
    require(Path(path).is_absolute(), "controller_socket_must_be_absolute")
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(60)
        client.connect(path)
        client.sendall((json.dumps(request, allow_nan=False) + "\n").encode())
        with client.makefile("rb") as stream:
            line = stream.readline(MAX_MESSAGE + 1)
    require(0 < len(line) <= MAX_MESSAGE and line.endswith(b"\n"), "invalid_controller_response")
    reply = json.loads(line)
    require(isinstance(reply, dict) and reply.get("protocol") == PROTOCOL and
            isinstance(reply.get("status"), str), "invalid_controller_response")
    return reply
