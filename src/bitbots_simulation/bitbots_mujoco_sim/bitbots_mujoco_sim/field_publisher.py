import array
import os

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid


def field_map_msg(field_map: np.ndarray, frame_id: str) -> OccupancyGrid:
    """
    Convert a field map image into an occupancy grid centered on the frame origin.

    Mirrors the map message of the localization (see bitbots_localization Map::get_map_msg),
    so the field looks the same in RViz regardless of which one is running.
    """
    msg = OccupancyGrid()
    msg.header.frame_id = frame_id
    msg.info.resolution = 0.01  # The field maps use one pixel per centimeter
    msg.info.height, msg.info.width = field_map.shape
    msg.info.origin.position.x = -msg.info.width / 2.0 * msg.info.resolution
    msg.info.origin.position.y = -msg.info.height / 2.0 * msg.info.resolution
    msg.info.origin.orientation.w = 1.0
    grid_bytes = np.ascontiguousarray((100 - field_map.astype(np.int16)).astype(np.int8)).tobytes()
    msg.data = array.array("b", grid_bytes)
    return msg


def load_field_map_msg(field_name: str, frame_id: str = "map") -> OccupancyGrid:
    """Load the configured field's lines.png and convert it to a centered OccupancyGrid."""
    map_path = os.path.join(
        get_package_share_directory("bitbots_parameter_blackboard"), "config", "fields", field_name, "lines.png"
    )
    field_map = cv2.imread(map_path, cv2.IMREAD_GRAYSCALE)
    if field_map is None:
        raise FileNotFoundError(f"Could not load field map '{map_path}'")
    return field_map_msg(field_map, frame_id)
