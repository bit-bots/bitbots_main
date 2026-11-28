"""HCM hop latency (walking_motor_goals -> joint_command, matched by stamp) and real time factor (ROS 2)."""

import statistics
import sys
import threading
import time

import rclpy
from rclpy.node import Node as RosNode
from rosgraph_msgs.msg import Clock

from bitbots_msgs.msg import JointCommand

rclpy.init()
node = RosNode("bench_probe")
goals, lat, clock = {}, [], []


def key(m):
    return (m.header.stamp.sec, m.header.stamp.nanosec)


node.create_subscription(
    JointCommand, "walking_motor_goals", lambda m: goals.__setitem__(key(m), time.perf_counter()), 100
)


def on_cmd(m):
    t = goals.pop(key(m), None)
    if t is not None:
        lat.append((time.perf_counter() - t) * 1e3)


node.create_subscription(JointCommand, "joint_command", on_cmd, 100)
node.create_subscription(
    Clock, "/clock", lambda m: clock.append((time.perf_counter(), m.clock.sec + m.clock.nanosec * 1e-9)), 1000
)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
time.sleep(float(sys.argv[1]))
rtf = (clock[-1][1] - clock[0][1]) / (clock[-1][0] - clock[0][0])
lat.sort()
print(
    f"hcm hop: n={len(lat)} median {statistics.median(lat):.3f} ms  p99 {lat[int(0.99 * len(lat))]:.3f} ms  "
    f"real time factor {rtf:.3f}"
)
rclpy.shutdown()
