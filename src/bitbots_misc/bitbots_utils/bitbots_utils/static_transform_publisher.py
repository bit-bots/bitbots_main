"""Publishes a static transform (like ``tf2_ros static_transform_publisher``).

    python -m bitbots_utils.static_transform_publisher --frame-id map --child-frame-id odom [--x 0 --y 0 --z 0]
        [--roll 0 --pitch 0 --yaw 0]
"""

import argparse

from bitbots_core.msgs.geometry_msgs import TransformStamped
from bitbots_core.msgs.std_msgs import Header

from bitbots_core import Node
from bitbots_utils.transforms import quaternion_from_euler


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("x", "y", "z", "roll", "pitch", "yaw"):
        parser.add_argument(f"--{name}", type=float, default=0.0)
    parser.add_argument("--frame-id", required=True)
    parser.add_argument("--child-frame-id", required=True)
    args, rest = parser.parse_known_args()
    node = Node("static_transform_publisher", rest)
    transform = TransformStamped(header=Header(frame_id=args.frame_id), child_frame_id=args.child_frame_id)
    transform.transform.translation.x = args.x
    transform.transform.translation.y = args.y
    transform.transform.translation.z = args.z
    x, y, z, w = quaternion_from_euler(args.roll, args.pitch, args.yaw)
    transform.transform.rotation.x, transform.transform.rotation.y = float(x), float(y)
    transform.transform.rotation.z, transform.transform.rotation.w = float(z), float(w)
    node.static_tf_broadcaster.send_transform(transform)
    node.spin()


if __name__ == "__main__":
    main()
