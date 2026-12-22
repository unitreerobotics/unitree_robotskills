"""Offline checks of this skill package (no robot, no network, no camera):   python tests/run_all.py [--quick]

Runs tests/check_package.py and prints its result. Exit code 0 = everything that could run passed.
Passing this does not replace a run on the real robot."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    r = subprocess.run([sys.executable, "-I", os.path.join(HERE, "check_package.py")] + sys.argv[1:])
    return r.returncode


if __name__ == "__main__":
    sys.exit(main())
