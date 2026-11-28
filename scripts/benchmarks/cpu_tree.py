"""Prints the CPU usage of every descendant process of the process whose cmdline contains argv[1] over argv[2] s."""

import os
import sys
import time


def procs():
    out = {}
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            stat = open(f"/proc/{pid}/stat").read()
            cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode().strip()
        except OSError:
            continue
        f = stat.rsplit(")", 1)[1].split()
        out[int(pid)] = (int(f[1]), cmd, (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK"))
    return out


def label(cmd):
    parts = cmd.split()
    for i, p in enumerate(parts):
        if p in ("-m", "--name", "__node:=") and i + 1 < len(parts):
            return parts[i + 1]
        if p.startswith("__node:="):
            return p.split(":=")[1]
    exe = [p for p in parts if not p.startswith("-")]
    return os.path.basename(exe[1] if len(exe) > 1 and "python" in exe[0] else exe[0])


p0 = procs()
root = next(pid for pid, (_, cmd, _) in p0.items() if sys.argv[1] in cmd and "cpu_tree" not in cmd)
t0 = time.monotonic()
time.sleep(float(sys.argv[2]))
p1, dt = procs(), time.monotonic() - t0
children = {root}
changed = True
while changed:
    changed = False
    for pid, (ppid, _, _) in p1.items():
        if ppid in children and pid not in children:
            children.add(pid)
            changed = True
rows = []
for pid in children:
    if pid in p0 and pid in p1 and p1[pid][1]:
        used = p1[pid][2] - p0[pid][2]
        if used > 0.01 * dt:
            rows.append((100 * used / dt, label(p1[pid][1])))
for pct, name in sorted(rows, reverse=True):
    print(f"{name:40s} {pct:6.1f} %")
print(f"{'total':40s} {sum(r[0] for r in rows):6.1f} %")
