"""Every module imports / compiles without hardware; the launchers keep the 2026-11-14 file names; the controller is the
2026-11-14 one (gripper speed cap 4.0) and imports nothing from the package; the operator-stop watch of d4run.py works."""
import ast
import contextlib
import difflib
import importlib
import importlib.util
import io
import os
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402

MODULES = ["paths", "client", "events", "kinematics", "guard", "grasp", "stages", "counter", "startpark", "edge_cam",
           "recover", "perception.see"]


def test_compile_everything():
    for base in ("src", "scripts", "tests"):
        for dp, _, fs in os.walk(os.path.join(U.ROOT, base)):
            for f in fs:
                if f.endswith(".py"):
                    p = os.path.join(dp, f)
                    compile(open(p, encoding="utf-8").read(), p, "exec")      # syntax check, writes nothing


def test_import_task_modules():
    for m in MODULES:
        importlib.import_module("r1d_plates." + m)


def test_see_main_builds_its_arguments():
    """perception/see.py main() must get past argument parsing (a local `paths` once shadowed the module there and
    raised UnboundLocalError before any frame was read); --help exits 0 without touching a camera"""
    see = importlib.import_module("r1d_plates.perception.see")
    argv = sys.argv
    try:
        sys.argv = ["see.py", "--help"]
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                see.main()
        except SystemExit as e:
            assert e.code in (0, None), e.code
        else:
            raise AssertionError("--help did not exit")
    finally:
        sys.argv = argv


def test_launchers_keep_the_original_names():
    """the dashboard stop button (pov.py STOP_SCRIPTS) matches these basenames; recover via stop_recover.py"""
    stop_scripts = {"run2.py", "sidepick.py", "kitchen.py", "d4step.py", "stop_recover.py"}
    have = {f for f in os.listdir(os.path.join(U.PKG, "bin")) if f.endswith(".py")}
    assert stop_scripts <= have, have
    r1sh = open(os.path.join(U.ROOT, "scripts", "r1.sh"), encoding="utf-8").read()
    for f in ("run2.py", "sidepick.py", "kitchen.py", "d4step.py"):
        assert f"$B/{f}" in r1sh
    assert "-m r1d_plates" not in r1sh            # a -m module would not be found by the stop button
    st = open(os.path.join(U.PKG, "stages.py"), encoding="utf-8").read()
    assert 'f"{paths.BIN_DIR}/sidepick.py"' in st and 'f"{paths.BIN_DIR}/kitchen.py"' in st   # child processes too


def _stub_sdk():
    names = ["unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.core.channel", "unitree_sdk2py.idl",
             "unitree_sdk2py.idl.default", "unitree_sdk2py.idl.geometry_msgs", "unitree_sdk2py.idl.geometry_msgs.msg",
             "unitree_sdk2py.idl.geometry_msgs.msg.dds_", "unitree_sdk2py.idl.unitree_go", "unitree_sdk2py.idl.unitree_go.msg",
             "unitree_sdk2py.idl.unitree_go.msg.dds_", "unitree_sdk2py.idl.unitree_hg", "unitree_sdk2py.idl.unitree_hg.msg",
             "unitree_sdk2py.idl.unitree_hg.msg.dds_", "unitree_sdk2py.utils", "unitree_sdk2py.utils.crc"]
    saved = {n: sys.modules.get(n) for n in names}
    for n in names:
        m = types.ModuleType(n)
        for a in ("ChannelFactoryInitialize", "ChannelPublisher", "ChannelSubscriber", "geometry_msgs_msg_dds__Twist_",
                  "unitree_hg_msg_dds__LowCmd_", "Point32_", "Twist_", "Error_", "IMUState_", "LowCmd_", "LowState_", "CRC"):
            setattr(m, a, object)
        sys.modules[n] = m
    return saved


def _code_lines(src):
    """the source lines that carry behaviour: no comment-only lines, no docstring lines."""
    tree = ast.parse(src)
    doc = set()
    for n in ast.walk(tree):
        if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and n.body \
                and isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant) \
                and isinstance(n.body[0].value.value, str):
            e = n.body[0].value
            doc.update(range(e.lineno, (e.end_lineno or e.lineno) + 1))
    return [ln for i, ln in enumerate(src.splitlines(), 1) if i not in doc and not ln.lstrip().startswith("#")]


def test_controller_is_the_2026_11_14_version():
    saved = _stub_sdk()
    try:
        spec = importlib.util.spec_from_file_location("r1ctl_ff_test", os.path.join(U.PKG, "controller", "r1ctl_ff.py"))
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
    finally:
        for n, v in saved.items():
            if v is None:
                sys.modules.pop(n, None)
            else:
                sys.modules[n] = v
    assert m.VMAX[31] == 4.0 and m.VMAX[33] == 4.0 and m.VMAX[13] == 0.4 and m.PORT == 7777 and m.FF_SCALE == 0.0
    assert m.ARMFF is None and "armff" not in sys.modules      # default start: no feed-forward, armff not imported
    if U.HAVE_ORIG:   # vs the copy in _src_1114 (modified 2026-11-20): only the gripper cap line + URDF fallback in the code
        # (comments and the module docstring are not compared: the package's docstring names no robot serial number)
        a = _code_lines(open(os.path.join(U.ORIG, "controller", "r1ctl_ff.py"), encoding="utf-8").read())
        b = _code_lines(open(os.path.join(U.PKG, "controller", "r1ctl_ff.py"), encoding="utf-8").read())
        changed = []
        for op, i1, i2, j1, j2 in difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes():
            if op == "equal":
                continue
            if op == "insert":
                ins = b[j1:j2]
                assert all("fresh NX without the old asset tree" in ln
                           or ln.strip().startswith('URDF = os.path.join(os.path.dirname(os.path.dirname(') for ln in ins), ins
                continue
            changed.append((a[i1:i2], [ln for ln in b[j1:j2] if not ln.lstrip().startswith("#")]))
        assert changed == [(["VMAX.update({13: 0.4, 29: 0.8, 30: 0.8, 31: 1000.0, 33: 1000.0})      # grippers: no speed cap (operator 2026-11-20); the motor's own speed is the limit"],
                            ["VMAX.update({13: 0.4, 29: 0.8, 30: 0.8, 31: 4.0, 33: 4.0})"])], changed


def test_armff_finds_its_models():
    spec = importlib.util.spec_from_file_location("armff_test", os.path.join(U.PKG, "controller", "armff.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    g = m.ArmGravity(m.CAL_URDF, expect_sha=m.CAL_SHA)     # raises if the file or its hash is wrong
    assert g is not None and os.path.exists(m.STOCK_URDF)


def test_stop_watch_of_d4run():
    from r1d_plates import client, startpark
    sent = []

    def fake_call(self, cmd, **kw):
        sent.append(cmd)
        return {"ok": True, "events": self.events}
    orig = client.R1C.call
    try:
        client.R1C.call = fake_call
        startpark.install_stop_watch(t0=100.0)
        c = client.R1C.__new__(client.R1C)
        c.events = [{"what": "hold", "why": "client", "t": 99.0}]          # older than this process: ignored
        c.call("move", targets={})
        c.events = [{"what": "hold", "why": "watchdog", "t": 101.0}]       # not the stop button: ignored
        c.call("drive", m=0.1)
        c.call("state")
        c.events = [{"what": "hold", "why": "client", "t": 101.0}]         # stop button after the start
        try:
            c.call("lift", z=500)
            raise AssertionError("motion command not refused after the stop button")
        except SystemExit as e:
            assert "STOPPED BY OPERATOR" in str(e)
        c.call("state")                                                    # non-motion commands still pass
        assert sent == ["state", "move", "state", "drive", "state", "state", "state"], sent
    finally:
        client.R1C.call = orig


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
