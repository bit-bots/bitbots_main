#!/usr/bin/env python3
import sys
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile

MAP_RESOLUTION = 0.01  # The field maps use one pixel per centimeter
MAX_INTENSITY = 100  # The field maps store the inverted occupancy in percent


def load_field_map(path: Path) -> np.ndarray:
    """Load a field map image and check that its intensities can be converted to occupancies."""
    field_map = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if field_map is None:
        raise ValueError(f"Could not load field map '{path}'")
    if field_map.max() > MAX_INTENSITY:
        raise ValueError(
            f"Field map '{path}' contains pixel intensities up to {field_map.max()}, but values within "
            f"[0, {MAX_INTENSITY}] are expected. If the map comes from the field map generator, "
            "convert it to the expected range."
        )
    return field_map


def field_map_msg(field_map: np.ndarray, frame_id: str) -> OccupancyGrid:
    """Convert a field map image into an occupancy grid centered on the frame origin."""
    msg = OccupancyGrid()
    msg.header.frame_id = frame_id
    msg.info.resolution = MAP_RESOLUTION
    msg.info.height, msg.info.width = field_map.shape
    msg.info.origin.position.x = -msg.info.width / 2.0 * MAP_RESOLUTION
    msg.info.origin.position.y = -msg.info.height / 2.0 * MAP_RESOLUTION
    msg.info.origin.orientation.w = 1.0
    msg.data = (MAX_INTENSITY - field_map.astype(np.int16)).astype(np.int8).flatten().tolist()
    return msg


class FieldPublisher(Node):
    """Publishes the line map of the current field once as a latched message."""

    def __init__(self) -> None:
        super().__init__("field_publisher")
        map_frame = self.declare_parameter("map_frame", "map").value
        self.declare_parameter("field_name", Parameter.Type.STRING)
        field_name = self.get_parameter("field_name").value

        fields_path = Path(get_package_share_directory("bitbots_parameter_blackboard")) / "config" / "fields"
        field_map = load_field_map(fields_path / field_name / "lines.png")

        self.publisher = self.create_publisher(
            OccupancyGrid, "field/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.publisher.publish(field_map_msg(field_map, map_frame))


def main(args=None) -> int:
    rclpy.init(args=args)
    try:
        rclpy.spin(FieldPublisher())
    except ValueError as ex:
        rclpy.logging.get_logger("field_publisher").error(f"The field map will not be published: {ex}")
        return 1
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    except RCLError:
        # The executor raises this if the context is shut down by a signal while it sets up the next wait
        if rclpy.ok():
            raise
    return 0


if __name__ == "__main__":
    sys.exit(main())
