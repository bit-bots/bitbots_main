"""Prints the CPU time (s) used by the process matching argv[1] (exact comm or cmdline substring) over argv[2] seconds."""

import os
import sys
import time


def find(pattern):
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode()
        except OSError:
            continue
        if pattern in cmd and "cpu.py" not in cmd and not cmd.startswith(("/bin/zsh", "bash", "timeout", "pixi")):
            return int(pid)


def cpu(pid):
    f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
    return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")


pid = find(sys.argv[1])
assert pid, sys.argv[1]
c0, t0 = cpu(pid), time.monotonic()
time.sleep(float(sys.argv[2]))
c1, t1 = cpu(pid), time.monotonic()
print(
    f"{sys.argv[1]}: pid {pid} cpu {c1 - c0:.2f} s in {t1 - t0:.1f} s ({100 * (c1 - c0) / (t1 - t0):.1f} % of one core)"
)
