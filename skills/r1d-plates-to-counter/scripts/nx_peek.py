"""nx_peek.py - fetch the guided-run snapshots (head, wrist_left, wrist_right) from the NX (MAC-checked, laptop side).

    nx_peek.py HOST DEST_DIR [prefix=g_]
Environment: as nx.py, plus R1_NX_PEEK_DIR = snapshot directory on the NX (default r1_survey/peek, relative to the
login's home; "~/" is accepted). Prints one "get NAME SIZE MTIME" line per file (r1.sh counts them).
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I does not add the script dir
from nx import connect  # noqa: E402


def main():
    host, dst = sys.argv[1], sys.argv[2]
    pre = sys.argv[3] if len(sys.argv) > 3 else "g_"
    remote = os.environ.get("R1_NX_PEEK_DIR") or "r1_survey/peek"
    remote = remote[2:] if remote.startswith("~/") else remote          # SFTP paths without "/" start at the home dir
    os.makedirs(dst, exist_ok=True)
    s = connect(host).open_sftp()
    for n in ("head", "wrist_left", "wrist_right"):
        f = f"{remote}/{pre}{n}.jpg"
        try:
            st = s.stat(f)
            s.get(f, os.path.join(dst, f"{pre}{n}.jpg"))
            print("get", n, st.st_size, int(st.st_mtime))
        except IOError as e:
            print("MISSING", n, e)


if __name__ == "__main__":
    main()
