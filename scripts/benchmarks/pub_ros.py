"""ROS 2 input publisher: line point cloud (30 Hz) or robot arrays (200 Hz)."""

import sys

import numpy as np
import rclpy
import soccer_vision_3d_msgs.msg as sv3dm
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

mode = sys.argv[1]
rclpy.init()
node = Node("bench_pub")
if mode == "lines":
    pts = np.load(sys.argv[2])
    pub = node.create_publisher(PointCloud2, "line_mask_relative_pc", 1)

    def tick():
        m = PointCloud2()
        m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = "base_footprint"
        m.height, m.width = 1, len(pts)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        m.point_step, m.row_step, m.is_dense = 12, 12 * len(pts), True
        m.data = pts.tobytes()
        pub.publish(m)

    node.create_timer(1 / 30, tick)
else:
    pub = node.create_publisher(sv3dm.RobotArray, "robots_relative", 5)

    def tick():
        m = sv3dm.RobotArray()
        m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = "map"
        for i in range(10):
            r = sv3dm.Robot()
            r.bb.center.position.x = float(i)
            r.bb.center.orientation.w = 1.0
            m.robots.append(r)
        pub.publish(m)

    node.create_timer(1 / 200, tick)
rclpy.spin(node)
