"""nx_get.py - fetch files from the NX over SFTP (MAC-checked like nx.py; laptop side).

    nx_get.py HOST REMOTE_GLOB [REMOTE_GLOB ...] LOCAL_DIR        (remote paths with "~" start at the login's home)
Prints one "get <remote path>" line per file, like mrd's picture copy; a glob that matches nothing is skipped.
"""
import os
import shlex
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I does not add the script dir
from nx import connect  # noqa: E402


def main():
    host, dst = sys.argv[1], sys.argv[-1]
    os.makedirs(dst, exist_ok=True)
    c = connect(host)
    s = c.open_sftp()
    for pat in sys.argv[2:-1]:
        # The pattern is a GLOB on purpose (`.../peek/*.jpg`): the file part has to reach the NX shell unquoted or
        # nothing matches and the copy silently fetches no picture. 2026-12-21: the directory part is quoted all the
        # same, with a leading "~/" left expandable (the rule of r1_quote): a space, ; or $ in the robot-side home
        # used to reach the shell as written and `ls` then listed two paths. The callers pass the home without its
        # "~" (r1_nxrel), so the pattern is relative to the login's home.
        head, _, base = pat.rpartition("/")
        qh = ("~/" + shlex.quote(head[2:])) if head.startswith("~/") else shlex.quote(head)
        q = (qh + "/" if head else "") + (base if any(c in base for c in "*?[") else shlex.quote(base))
        _, o, _ = c.exec_command("ls -1 -- " + q + " 2>/dev/null")
        # one line per file: `ls -1` prints the whole path; .split() would cut a path with a blank into pieces
        for rf in [ln for ln in o.read().decode().splitlines() if ln.strip()]:
            s.get(rf, os.path.join(dst, os.path.basename(rf)))
            print("get", rf)


if __name__ == "__main__":
    main()
