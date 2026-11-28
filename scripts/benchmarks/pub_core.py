"""Core stack input publisher: same workloads as pub_ros.py."""

import sys

import numpy as np

from bitbots_core import Node
from bitbots_core.msgs import foxglove
from bitbots_core.msgs import soccer_vision_3d_msgs as sv3dm

mode = sys.argv[1]
node = Node("bench_pub", [])
if mode == "lines":
    pts = np.load(sys.argv[2])
    pub = node.publisher("line_mask_relative_pc", foxglove.PointCloud, 1)
    F32 = foxglove.PackedElementField.NumericType.FLOAT32

    def tick():
        pub.publish(
            foxglove.PointCloud(
                timestamp=node.now().to_timestamp(),
                frame_id="base_footprint",
                point_stride=12,
                fields=[foxglove.PackedElementField(name=n, offset=4 * i, type=F32) for i, n in enumerate("xyz")],
                data=pts.tobytes(),
            )
        )

    node.timer(1 / 30, tick)
else:
    pub = node.publisher("robots_relative", sv3dm.RobotArray, 5)

    def tick():
        m = sv3dm.RobotArray()
        m.header.stamp = node.now().to_msg()
        m.header.frame_id = "map"
        for i in range(10):
            r = sv3dm.Robot()
            r.bb.center.position.x = float(i)
            r.bb.center.orientation.w = 1.0
            m.robots.append(r)
        pub.publish(m)

    node.timer(1 / 200, tick)
node.spin()
