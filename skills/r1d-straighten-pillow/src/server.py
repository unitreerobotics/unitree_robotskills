"""Serve calibrated robot primitives through an operator-provided hardware driver."""
import argparse
import importlib
import json
import os
import secrets
import socketserver
import threading
import time
from pathlib import Path

from .action import Refused, require
from .transport import MAX_MESSAGE, PROTOCOL


class Controller:
    def __init__(self, driver):
        self.driver = driver
        self.lock = threading.Lock()
        self.observation = None
        self.plan = None
        self.busy = False
        self.stopped = False

    def handle(self, request):
        require(isinstance(request, dict) and request.get("protocol") == PROTOCOL, "invalid_protocol")
        operation = request.get("operation")
        require(isinstance(request.get("skill"), str), "missing_skill")
        if operation == "stop":
            with self.lock:
                self.stopped = True
                self.plan = None
                self.observation = None
            self.driver.stop()
            return {"status": "stopped"}
        with self.lock:
            require(not self.busy, "motion_in_progress")
            if operation == "check":
                ready = not self.stopped and self.driver.ready() is True
                return {"status": "ready" if ready else "blocked", "robot_ready": ready}
            if operation == "observe":
                self.plan = None
                self.observation = None
                snapshot, evidence = self.driver.observe()
                require(isinstance(evidence, dict) and bool(evidence.get("images")), "missing_images")
                token = secrets.token_hex(16)
                self.observation = (token, time.monotonic(), snapshot)
                return {**evidence, "status": "observed", "observation_id": token}
            require(not self.stopped, "stop_latched")
            require(self.observation is not None, "observe_first")
            token, captured, snapshot = self.observation
            require(request.get("observation_id") == token and time.monotonic() - captured < 90,
                    "stale_observation")
            if operation == "project":
                point = self.driver.project(snapshot, request["camera"], request["pixel"])
                if point is None:
                    return {"status": "unavailable", "reason": "no_calibrated_depth"}
                return {"status": "projected", "frame": "base_link", "xyz_m": point}
            owner = (request["skill"], request.get("tool"), request.get("motion"))
            if operation == "preview":
                require(self.driver.ready() is True, "robot_not_ready")
                self.plan = None
                plan, details = self.driver.preview(snapshot, request["motion"])
                if plan is None:
                    return {"status": "blocked", "reason": "controller_refused_preview", "details": details}
                preview_id = secrets.token_hex(16)
                self.plan = (preview_id, owner, plan)
                return {"status": "previewed", "preview_id": preview_id, "details": details}
            require(operation == "execute", "unknown_operation")
            require(self.plan is not None and request.get("preview_id") == self.plan[0]
                    and self.plan[1] == owner, "preview_mismatch")
            require(self.driver.ready() is True, "robot_not_ready")
            plan = self.plan[2]
            self.plan = None
            self.observation = None
            self.busy = True
        try:
            outcome = self.driver.execute(snapshot, plan)
            require(isinstance(outcome, dict) and outcome.get("status") in
                    {"executed", "blocked", "stopped", "unknown"}, "invalid_driver_outcome")
            with self.lock:
                return {"status": "stopped"} if self.stopped else outcome
        except Exception:
            return {"status": "unknown", "reason": "driver_outcome_unavailable"}
        finally:
            with self.lock:
                self.busy = False


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            self.request.settimeout(5)
            line = self.rfile.readline(MAX_MESSAGE + 1)
            require(len(line) <= MAX_MESSAGE and line.endswith(b"\n"), "invalid_request")
            reply = self.server.controller.handle(json.loads(line))
            data = json.dumps({**reply, "protocol": PROTOCOL}, allow_nan=False).encode()
        except (Refused, KeyError, TypeError, ValueError, OSError) as error:
            data = json.dumps({"protocol": PROTOCOL, "status": "blocked", "reason": str(error)}).encode()
        self.wfile.write(data + b"\n")


class Server(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True, type=Path)
    parser.add_argument("--driver", required=True, help="Importable module:factory for the site controller")
    options = parser.parse_args()
    require(options.socket.is_absolute(), "socket_path_must_be_absolute")
    info = options.socket.parent.stat()
    require(info.st_uid == os.getuid() and info.st_mode & 0o077 == 0, "socket_directory_must_be_private")
    module, name = options.driver.rsplit(":", 1)
    driver = getattr(importlib.import_module(module), name)()
    with Server(str(options.socket), Handler) as server:
        try:
            os.chmod(options.socket, 0o600)
            server.controller = Controller(driver)
            server.serve_forever()
        finally:
            try:
                driver.stop()
            finally:
                options.socket.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
