"""HCM hop latency (walking_motor_goals -> joint_command, matched by stamp) and real time factor (core stack)."""

import statistics
import sys
import time

from bitbots_core import Node
from bitbots_core.msgs.bitbots_msgs import JointCommand
from bitbots_core.msgs.rosgraph_msgs import Clock

node = Node("bench_probe", args=[])
goals, lat, clock = {}, [], []


def key(m):
    return (m.header.stamp.sec, m.header.stamp.nanosec)


node.subscribe("walking_motor_goals", JointCommand, lambda m: goals.__setitem__(key(m), time.perf_counter()), 100)


def on_cmd(m):
    t = goals.pop(key(m), None)
    if t is not None:
        lat.append((time.perf_counter() - t) * 1e3)


node.subscribe("joint_command", JointCommand, on_cmd, 100)
node.subscribe(
    "/clock", Clock, lambda m: clock.append((time.perf_counter(), m.clock.sec + m.clock.nanosec * 1e-9)), 1000
)
time.sleep(float(sys.argv[1]))
rtf = (clock[-1][1] - clock[0][1]) / (clock[-1][0] - clock[0][0])
lat.sort()
print(
    f"hcm hop: n={len(lat)} median {statistics.median(lat):.3f} ms  p99 {lat[int(0.99 * len(lat))]:.3f} ms  "
    f"real time factor {rtf:.3f}"
)
node.shutdown()
