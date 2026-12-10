"""nx_put.py - copy one file to the NX over SFTP (MAC-checked like nx.py; laptop side).

    nx_put.py HOST LOCAL_FILE REMOTE_PATH        (REMOTE_PATH absolute, or relative to the login's home)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I does not add the script dir
from nx import connect  # noqa: E402


def main():
    host, local, remote = sys.argv[1], sys.argv[2], sys.argv[3]
    s = connect(host).open_sftp()
    s.put(local, remote)
    print("put", os.path.getsize(local), remote)


if __name__ == "__main__":
    main()
