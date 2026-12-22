"""Plain-script test runner (pytest is optional):  python tests/run_all.py [test files...]

Runs every test_* function of tests/test_*.py, prints PASS / FAIL / SKIP per test and exits 1 on any failure.
Run it with `python -B` (or PYTHONDONTWRITEBYTECODE=1): importing the test modules and r1d_plates would otherwise write
__pycache__ into src/ and tests/, and the package's own layout check then reports "local state or build output"."""
import glob
import importlib.util
import os
import sys
import time
import traceback

sys.dont_write_bytecode = True          # no __pycache__ in the package, however the runner was started

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import _util as U  # noqa: E402


def main(files=None):
    files = files or sorted(glob.glob(os.path.join(HERE, "test_*.py")))
    n = {"PASS": 0, "FAIL": 0, "SKIP": 0}
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0]
        spec = importlib.util.spec_from_file_location(name, f)
        mod = importlib.util.module_from_spec(spec)
        try:
            spec.loader.exec_module(mod)
        except Exception:  # noqa: BLE001
            print(f"FAIL {name} (import)\n{traceback.format_exc()}", flush=True)
            n["FAIL"] += 1
            continue
        for t in [k for k in dir(mod) if k.startswith("test_") and callable(getattr(mod, k))]:
            t0 = time.time()
            try:
                getattr(mod, t)()
                res, msg = "PASS", ""
            except U.Skip as e:
                res, msg = "SKIP", f" ({e})"
            except Exception:  # noqa: BLE001
                res, msg = "FAIL", "\n" + traceback.format_exc()
            except BaseException as e:  # noqa: BLE001
                # 2026-12-21: pytest.skip() raises _pytest.outcomes.Skipped, which derives from BaseException, not from
                # Exception - with pytest installed and the 11-14 originals missing, need_orig()'s skip ended the whole
                # run with a traceback (the `type(e).__name__ == "Skipped"` test below never ran: it was inside the
                # `except Exception` clause). KeyboardInterrupt is let through.
                if type(e).__name__ != "Skipped":
                    raise
                res, msg = "SKIP", f" ({e})"
            n[res] += 1
            print(f"{res} {name}.{t} [{time.time() - t0:.1f} s]{msg}", flush=True)
    print(f"== {n['PASS']} passed, {n['FAIL']} failed, {n['SKIP']} skipped", flush=True)
    if n["FAIL"]:
        sys.exit(1)


if __name__ == "__main__":
    main([os.path.abspath(a) for a in sys.argv[1:]] or None)
