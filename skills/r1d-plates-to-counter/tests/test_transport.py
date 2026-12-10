"""Laptop transport without a robot: nxs.sh / r1.sh build the right SSH helper call (the helper is replaced by `echo`,
so nothing is sent), refuse without a complete login, and nx.py refuses a machine with the wrong MAC (fake SSH)."""
import base64
import os
import re
import subprocess
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402

SCRIPTS = os.path.join(U.ROOT, "scripts")


def _env(**kw):
    env = {k: v for k, v in os.environ.items() if not k.startswith(("R1_", "R1D_", "R1CTL_", "NOTE_"))}
    env.update(R1_NX_HOST="192.0.2.1", R1_SSH_PW="pw-test", R1_NX_MAC="02:00:00:00:00:01", R1_PYRUN="echo", R1_PY="python3")
    env.update(kw)
    return env


def _b64_payload(out):
    m = re.search(r"nx\.py 192\.0\.2\.1 echo ([A-Za-z0-9+/=]+) \| base64 -d > (/tmp/r1d_step_\d+_\d+\.sh) && bash \2 && rm -f \2", out)
    assert m, out
    return base64.b64decode(m.group(1)).decode("utf-8")


def test_nxs_sends_the_script_unchanged():
    d = U.tmpdir("nxs")
    try:
        p = os.path.join(d, "x.sh")
        body = "echo 'hello $HOME'\nfor i in 1 2; do echo \"$i\"; done\n"
        open(p, "w", newline="\n").write(body)
        r = subprocess.run(["bash", os.path.join(SCRIPTS, "nxs.sh"), p, "33"], env=_env(), capture_output=True, text=True, timeout=60)
        assert r.returncode == 0, r.stderr
        assert "R1_SSH_PW=pw-test" in r.stdout and "R1_NX_MAC=02:00:00:00:00:01" in r.stdout and "NX_TIMEOUT=33" in r.stdout
        assert _b64_payload(r.stdout) == body
    finally:
        U.rmtree(d)


def test_r1sh_sends_exactly_the_dry_script():
    for verb in (["status"], ["nudge", "both", "0", "0", "7"], ["go", "2"]):
        dry = subprocess.run(["bash", os.path.join(SCRIPTS, "r1.sh")] + verb, env=_env(R1_DRY="1"), capture_output=True, text=True, timeout=60)
        real = subprocess.run(["bash", os.path.join(SCRIPTS, "r1.sh")] + verb, env=_env(), capture_output=True, text=True, timeout=60)
        assert real.returncode == 0, real.stderr
        assert _b64_payload(real.stdout) == dry.stdout, verb


def test_refuses_without_login():
    for missing in ("R1_NX_HOST", "R1_SSH_PW", "R1_NX_MAC"):
        env = _env()
        env.pop(missing)
        r = subprocess.run(["bash", os.path.join(SCRIPTS, "r1.sh"), "status"], env=env, capture_output=True, text=True, timeout=60)
        assert r.returncode == 2 and missing in r.stderr and "nx.py" not in r.stdout, (missing, r.stdout, r.stderr)


def test_nx_py_checks_the_mac():
    mac = {"v": "02:00:00:00:00:01\n"}

    class Chan:
        def recv_exit_status(self):
            return 0

    class Out:
        def __init__(self, s):
            self.s, self.channel = s, Chan()

        def read(self):
            return self.s.encode()

    class Client:
        ran = []

        def set_missing_host_key_policy(self, p):
            pass

        def connect(self, host, **kw):
            assert host == "192.0.2.1" and kw["username"] == "unitree" and kw["password"] == "pw-test"

        def exec_command(self, cmd, **kw):
            Client.ran.append(cmd)
            return None, Out(mac["v"] if "/sys/class/net/" in cmd else "ok pw-test\n"), Out("")

    fake = types.ModuleType("paramiko")
    fake.SSHClient, fake.AutoAddPolicy = Client, (lambda: None)
    saved = sys.modules.get("paramiko")
    sys.modules["paramiko"] = fake
    sys.path.insert(0, SCRIPTS)
    old_env = dict(os.environ)
    try:
        import importlib
        nx = importlib.import_module("nx")
        os.environ.update(R1_SSH_PW="pw-test", R1_NX_MAC="02:00:00:00:00:01", R1_NX_IFACE="eth10")
        nx.connect("192.0.2.1")
        assert Client.ran == ["cat /sys/class/net/eth10/address"]
        mac["v"] = "02:00:00:00:00:02\n"
        Client.ran.clear()
        try:
            nx.connect("192.0.2.1")
            raise AssertionError("wrong MAC accepted")
        except SystemExit as e:
            assert "NOT OUR NX" in str(e)
        assert Client.ran == ["cat /sys/class/net/eth10/address"]        # nothing else was run
        os.environ["R1_NX_MAC"] = ""
        try:
            nx.connect("192.0.2.1")
            raise AssertionError("no MAC accepted")
        except SystemExit as e:
            assert "R1_NX_MAC" in str(e)
    finally:
        os.environ.clear()
        os.environ.update(old_env)
        sys.path.remove(SCRIPTS)
        sys.modules.pop("nx", None)
        if saved is None:
            sys.modules.pop("paramiko", None)
        else:
            sys.modules["paramiko"] = saved


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
