"""The verb chain of 2026-11-14 against a fake controller: the original scripts and the package must send the SAME
commands (move targets, drives, turns, lifts, grippers, release ...), in the same order, with the same results.

Covered (everything r1.sh runs that does not need live perception): go x4 (ready, above, pre, insert), nudge, grasp
(close, lift, retract, carry plan in child processes), carry (lift, back off, 90 + 90 turn, square-up attempt, leg),
leg, shift, waist, place, ret, abort, head, back, init, park. Not covered: look / dock / start's engage (they wait for
fresh perception results) - their code paths are compared only through the shared modules (guard, kinematics, grasp).
The perception file is absent here, so carry finds no counter edge and drives no leg - the same in both versions.
Runs ~3-6 min (real sleeps in the scripts)."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _util as U  # noqa: E402
import fake_ctl  # noqa: E402

POSES = json.load(open(os.path.join(U.ROOT, "config", "poses.json")))
# (original argv, packaged argv, state injection before the step)
STEPS = [
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["sidepick.py", "nudge", "both", "0", "0", "7"], ["sidepick.py", "nudge", "both", "0", "0", "7"]),
    (["sidepick.py", "nudge", "left", "0", "-3.5", "0"], ["sidepick.py", "nudge", "left", "0", "-3.5", "0"]),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),                      # at insert: next is close -> r1.sh would refuse; the script itself closes
    (["sidepick.py", "abort"], ["sidepick.py", "abort"]),
    ("reset_session", None),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["sidepick.py", "go"], ["sidepick.py", "go"]),
    (["run2.py", "grasp"], ["run2.py", "grasp"]),
    (["run2.py", "carry", "--side", "0"], ["run2.py", "carry", "--side", "0"]),
    (["run2.py", "leg", "0.05"], ["run2.py", "leg", "0.05"]),
    (["run2.py", "leg", "-0.03"], ["run2.py", "leg", "-0.03"]),
    (["kitchen.py", "shift", "--by=0,0.02"], ["kitchen.py", "shift", "--by=0,0.02"]),
    (["kitchen.py", "waist", "--to=0.2"], ["kitchen.py", "waist", "--to=0.2"]),
    (["run2.py", "turn", "0.05"], ["run2.py", "turn", "0.05"]),
    (["kitchen.py", "place", "--target", "counter"], ["kitchen.py", "place", "--target", "counter"]),
    (["run2.py", "ret", "--side", "0"], ["run2.py", "ret", "--side", "0"]),
    (["d4run.py", "d4step.py", "head", "0.35", "0"], ["d4step.py", "head", "0.35", "0"]),
    (["d4run.py", "d4step.py", "back", "0.10"], ["d4step.py", "back", "0.10"]),
    (["d4run.py", "d4step.py", "init", "530"], ["d4step.py", "init", "530"]),
    (["d4run.py", "d4step.py", "park", "0.30"], ["d4step.py", "park", "0.30"]),
]


def _seed(home, plan_path):
    """runtime state as `r1.sh start` + `dock blue` leave it (plate straight ahead, base at the plan's edge distance)."""
    r = os.path.join(home, "r1ctl")
    json.dump({"desk_h": 0.755, "edge_x": 0.347, "edge_yaw": 0.0, "margin": 0.02, "odom": [0.0, 0.0, 0.0], "t": 0.0,
               "src": "test", "rear_free": 0.6, "rear_odom": [0.0, 0.0, 0.0], "rear_src": "test"}, open(os.path.join(r, "desk.json"), "w"))
    _session(home, plan_path)
    json.dump({}, open(os.path.join(r, "kitchen_state.json"), "w"))


def _session(home, plan_path):
    json.dump({"plan": plan_path, "i": 0, "holding": False, "carried": False,
               "nudge": {"left": [0.005, 0.035, 0.030], "right": [0.005, -0.035, 0.037]}, "waist": 0.0, "docked": "blue",
               "plate_xy": [0.548, 0.0], "edge": [0.347, 0.0], "dock_resid": 0.0},
              open(os.path.join(home, "r1ctl", "sidepick_state.json"), "w"), indent=1)


def _round(x):
    if isinstance(x, float):
        return round(x, 9)
    if isinstance(x, list):
        return [_round(v) for v in x]
    if isinstance(x, dict):
        return {k: _round(v) for k, v in x.items()}
    return x


def _chain(kind):
    home = U.tmpdir("chain_" + kind)
    fake = fake_ctl.FakeCtl(POSES["init_left"], POSES["init_right"])
    try:
        if kind == "orig":
            U.orig_tree(home, port=fake.port, pov_url=fake.url)
            env = U.orig_env({"R1D_POV_EVENTS": fake.url + "/events"})
            plan = os.path.join(home, "r1ctl", "side_blue.json")
            exe = lambda a: [sys.executable, a[0]] + a[1:]                       # noqa: E731  (cwd ~/r1ctl, as r1.sh did)
        else:
            env = U.new_env(home, port=fake.port, extra={"R1D_POV_URL": fake.url, "R1D_POV_EVENTS": fake.url + "/events"})
            plan = os.path.join(U.ROOT, "config", "plans", "side_blue.json")
            exe = lambda a: [sys.executable, os.path.join(U.PKG, "bin", a[0])] + a[1:]   # noqa: E731
        _seed(home, plan)
        out = []
        for st in STEPS:
            if st[0] == "reset_session":
                _session(home, plan)
                fake.log.append({"cmd": "#reset_session"})
                continue
            argv = st[0] if kind == "orig" else st[1]
            rc, so, se = U.run(exe(argv), env, cwd=os.path.join(home, "r1ctl"), timeout=400)
            tail = [ln for ln in (so + se).splitlines() if ln.strip()][-3:]
            fake.log.append({"cmd": "#step", "argv": st[1], "rc": rc})
            out.append((st[1], rc, tail))
        return _round(fake.log), out, json.load(open(os.path.join(home, "r1ctl", "kitchen_state.json")))
    finally:
        fake.close()
        U.rmtree(home)


def test_chain_sends_the_same_commands():
    U.need_orig()
    log0, out0, ks0 = _chain("orig")
    log1, out1, ks1 = _chain("new")
    if os.environ.get("R1D_TEST_VERBOSE"):
        for (a, rc, tail), (_, rc1, tail1) in zip(out0, out1):
            print("STEP", " ".join(a), "rc", rc, rc1, "|", " / ".join(tail)[-300:], "||", " / ".join(tail1)[-300:])
        print("COMMANDS", len(log0), len(log1), {c: sum(1 for m in log0 if m["cmd"] == c) for c in {m["cmd"] for m in log0}})
    rcs0, rcs1 = [(a, rc) for a, rc, _ in out0], [(a, rc) for a, rc, _ in out1]
    assert rcs0 == rcs1, (rcs0, rcs1)
    if log0 != log1:
        for i, (a, b) in enumerate(zip(log0, log1)):
            if a != b:
                raise AssertionError(f"command {i} differs:\n orig {a}\n new  {b}\nsteps orig {out0}\nsteps new {out1}")
        raise AssertionError(f"different number of commands: {len(log0)} vs {len(log1)}")
    p0, p1 = _round(ks0.get("plan")), _round(ks1.get("plan"))
    assert p0 == p1 and p0 and p0["ok"], (p0, p1)   # the carry plan (back-off, sweep radius, lifts) is the same
    # the steps did what they should (not just "the same failure"): every step exits 0, and the chain really moved
    assert all(rc == 0 for _, rc in rcs0), out0
    moving = [m for m in log0 if m["cmd"] in ("move", "drive", "turn", "lift", "release")]
    assert len(moving) > 60, len(moving)


if __name__ == "__main__":
    import run_all
    run_all.main([os.path.abspath(__file__)])
