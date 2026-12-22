"""nx.py - run one shell snippet on the NX over SSH and print its output (laptop side; needs paramiko).

    nx.py HOST 'command'
Environment: R1_SSH_PW (never printed; masked in the output), R1_SSH_USER (default unitree), R1_NX_MAC (required),
R1_NX_IFACE (default eth10), NX_TIMEOUT (s, default 120).
The robot is identified by the MAC of R1_NX_IFACE, not by the SSH host key (Unitree images share the same host keys):
a different MAC -> nothing is run.
"""
import os
import re
import sys

import paramiko


def connect(host):
    """SSH client connected to host and verified by MAC; exits (nothing run) if it is not the expected robot."""
    want = (os.environ.get("R1_NX_MAC") or "").strip().lower()
    iface = os.environ.get("R1_NX_IFACE") or "eth10"
    if not want:
        sys.exit("R1_NX_MAC is not set: the robot cannot be identified, refusing")
    if not re.fullmatch(r"[A-Za-z0-9_.-]+", iface):
        sys.exit(f"bad R1_NX_IFACE {iface!r}")
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(host, username=os.environ.get("R1_SSH_USER", "unitree"), password=os.environ["R1_SSH_PW"], timeout=10,
              allow_agent=False, look_for_keys=False)
    _, o, _ = c.exec_command(f"cat /sys/class/net/{iface}/address")
    mac = o.read().decode().strip().lower()
    if mac != want:
        sys.exit(f"{iface} MAC {mac!r} != R1_NX_MAC: NOT OUR NX, refusing")
    return c


def main():
    host, cmd = sys.argv[1], sys.argv[2]
    c = connect(host)
    _, o, e = c.exec_command(cmd, timeout=float(os.environ.get("NX_TIMEOUT", "120")), get_pty=False)
    out = o.read().decode("utf-8", "replace"); err = e.read().decode("utf-8", "replace")
    rc = o.channel.recv_exit_status()
    pw = os.environ["R1_SSH_PW"]
    # same threshold as 2026-11-14: a password of 1-2 characters is not masked (it would turn digits in the output into ***)
    sys.stdout.write(out.replace(pw, "***") if len(pw) > 2 else out)
    if err:
        sys.stdout.write("\n[stderr]\n" + err)
    print(f"\n[rc={rc}]")


if __name__ == "__main__":
    main()
