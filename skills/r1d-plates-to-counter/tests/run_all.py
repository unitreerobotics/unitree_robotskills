"""Plain-script test runner (pytest is optional):  python tests/run_all.py [test files...]

Runs every test_* function of tests/test_*.py, prints PASS / FAIL / SKIP per test and exits 1 on any failure."""
import glob
import importlib.util
import os
import sys
import time
import traceback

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
            except Exception as e:  # noqa: BLE001
                if type(e).__name__ == "Skipped":          # pytest.skip used inside a test
                    res, msg = "SKIP", f" ({e})"
                else:
                    res, msg = "FAIL", "\n" + traceback.format_exc()
            n[res] += 1
            print(f"{res} {name}.{t} [{time.time() - t0:.1f} s]{msg}", flush=True)
    print(f"== {n['PASS']} passed, {n['FAIL']} failed, {n['SKIP']} skipped", flush=True)
    if n["FAIL"]:
        sys.exit(1)


if __name__ == "__main__":
    main([os.path.abspath(a) for a in sys.argv[1:]] or None)
