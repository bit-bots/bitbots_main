import re

import mujoco
import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from rclpy.node import Node
from sensor_msgs.msg import Image
from soccer_vision_2d_msgs.msg import Ball, BallArray, Robot, RobotArray
from soccer_vision_attribute_msgs.msg import Robot as RobotAttribute

from bitbots_mujoco_sim.camera import CAMERA_HEIGHT, CAMERA_WIDTH
from bitbots_mujoco_sim.world import GOAL_NET_GEOM_GROUP

LABEL_BACKGROUND = 0
LABEL_BALL = 1
LABEL_LINE = 2
LABEL_ROBOT_BASE = 10

# Minimum visible pixels at full camera resolution to report a ball or robot detection.
DEFAULT_MIN_BALL_PIXELS = 4
DEFAULT_MIN_ROBOT_PIXELS = 16

_ROBOT_BODY_PATTERN = re.compile(r"^robot_(\d+)_")


def build_geom_label_lut(
    model: mujoco.MjModel,
    *,
    ball_body_name: str = "ball",
    line_geom_prefix: str = "field_lines",
) -> tuple[np.ndarray, dict[int, int]]:
    """Precompute a geom_id -> semantic/instance label lookup table for a MuJoCo model.

    Maps ball geoms to LABEL_BALL, field-line geoms to LABEL_LINE, and every geom belonging to
    robot ``i`` to ``LABEL_ROBOT_BASE + i`` so per-frame segmentation extraction is a single
    vectorized lookup.
    """
    geom_to_label = np.full(model.ngeom, LABEL_BACKGROUND, dtype=np.int16)
    robot_index_to_label: dict[int, int] = {}

    ball_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, ball_body_name)

    for geom_id in range(model.ngeom):
        geom_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
        if geom_name.startswith(line_geom_prefix):
            geom_to_label[geom_id] = LABEL_LINE
            continue

        body_id = int(model.geom_bodyid[geom_id])
        if ball_body_id >= 0 and body_id == ball_body_id:
            geom_to_label[geom_id] = LABEL_BALL
            continue

        body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        match = _ROBOT_BODY_PATTERN.match(body_name)
        if match is not None:
            robot_idx = int(match.group(1))
            label = LABEL_ROBOT_BASE + robot_idx
            geom_to_label[geom_id] = label
            robot_index_to_label[robot_idx] = label

    return geom_to_label, robot_index_to_label


def create_segmentation_scene_option() -> mujoco.MjvOption:
    """Create visualization options that hide the goal nets.

    Segmentation rendering ignores transparency, so the nets would occlude everything behind them.
    """
    option = mujoco.MjvOption()
    option.geomgroup[GOAL_NET_GEOM_GROUP] = 0
    return option


def segment_to_labels(seg_image: np.ndarray, geom_to_label: np.ndarray) -> np.ndarray:
    """Convert MuJoCo's (H, W, 2) int32 (objid, objtype) segmentation buffer to (H, W) int16 labels."""
    obj_ids = seg_image[:, :, 0]
    obj_types = seg_image[:, :, 1]
    labels = np.zeros(obj_ids.shape, dtype=np.int16)
    valid = (obj_types == int(mujoco.mjtObj.mjOBJ_GEOM)) & (obj_ids >= 0) & (obj_ids < len(geom_to_label))
    labels[valid] = geom_to_label[obj_ids[valid]]
    return labels


def _scaled_bbox_from_pixels(
    xs: np.ndarray,
    ys: np.ndarray,
    *,
    render_width: int,
    render_height: int,
    output_width: int,
    output_height: int,
) -> tuple[float, float, float, float]:
    """Return (center_x, center_y, size_x, size_y) scaled from render resolution to output CameraInfo resolution."""
    scale_x = output_width / float(render_width)
    scale_y = output_height / float(render_height)
    x0 = float(np.min(xs)) * scale_x
    x1 = float(np.max(xs) + 1) * scale_x
    y0 = float(np.min(ys)) * scale_y
    y1 = float(np.max(ys) + 1) * scale_y
    return (x0 + x1) * 0.5, (y0 + y1) * 0.5, x1 - x0, y1 - y0


def extract_balls_from_labels(
    labels: np.ndarray,
    *,
    stamp: TimeMsg,
    frame_id: str,
    output_width: int,
    output_height: int,
    min_pixels: int = 1,
) -> BallArray:
    """Extract a 2D BallArray from a labeled segmentation image.

    Always returns a BallArray (empty when the ball is not visible) so downstream filters
    receive negative observations.
    """
    msg = BallArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id

    ys, xs = np.where(labels == LABEL_BALL)
    if len(xs) < min_pixels:
        return msg

    render_height, render_width = labels.shape
    cx, cy, sx, sy = _scaled_bbox_from_pixels(
        xs,
        ys,
        render_width=render_width,
        render_height=render_height,
        output_width=output_width,
        output_height=output_height,
    )
    ball_msg = Ball()
    ball_msg.center.x = cx
    ball_msg.center.y = cy
    ball_msg.bb.center.position.x = cx
    ball_msg.bb.center.position.y = cy
    ball_msg.bb.size_x = sx
    ball_msg.bb.size_y = sy
    ball_msg.confidence.confidence = 1.0
    msg.balls.append(ball_msg)
    return msg


def extract_robots_from_labels(
    labels: np.ndarray,
    *,
    observer_robot_index: int,
    robot_index_to_label: dict[int, int],
    stamp: TimeMsg,
    frame_id: str,
    output_width: int,
    output_height: int,
    min_pixels: int = 1,
) -> RobotArray:
    """Extract 2D RobotArray detections for every other robot visible in the segmentation image."""
    msg = RobotArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id

    render_height, render_width = labels.shape
    for robot_idx, label in sorted(robot_index_to_label.items()):
        if robot_idx == observer_robot_index:
            continue
        ys, xs = np.where(labels == label)
        if len(xs) < min_pixels:
            continue

        cx, cy, sx, sy = _scaled_bbox_from_pixels(
            xs,
            ys,
            render_width=render_width,
            render_height=render_height,
            output_width=output_width,
            output_height=output_height,
        )
        robot_msg = Robot()
        robot_msg.bb.center.position.x = cx
        robot_msg.bb.center.position.y = cy
        robot_msg.bb.size_x = sx
        robot_msg.bb.size_y = sy
        robot_msg.attributes.team = int(RobotAttribute.TEAM_UNKNOWN)
        robot_msg.attributes.player_number = int(RobotAttribute.NUMBER_UNKNOWN)
        robot_msg.confidence.confidence = 1.0
        msg.robots.append(robot_msg)

    return msg


def extract_line_mask_from_labels(
    labels: np.ndarray,
    *,
    stamp: TimeMsg,
    frame_id: str,
    output_width: int,
    output_height: int,
) -> Image:
    """Extract an 8UC1 binary line mask Image at the camera's CameraInfo resolution."""
    mask = (labels == LABEL_LINE).astype(np.uint8) * 255
    if mask.shape != (output_height, output_width):
        # Single-threaded nearest-neighbor upsampling avoids OpenCV's thread pool
        # spinning up worker threads for a small mask resize.
        row_idx = (np.arange(output_height) * mask.shape[0]) // output_height
        col_idx = (np.arange(output_width) * mask.shape[1]) // output_width
        mask = mask[row_idx][:, col_idx]

    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = int(output_height)
    msg.width = int(output_width)
    msg.encoding = "8UC1"
    msg.is_bigendian = False
    msg.step = int(output_width)
    msg.data = mask.tobytes()
    return msg


class SegmentationVision:
    """In-process MuJoCo segmentation renderer producing 2D vision detections and line masks.

    Lives inside the simulation process to share direct access to ``model`` and ``data`` without
    sending raw images or segmentation buffers over the network, while keeping all vision message
    construction decoupled from ``Simulation``.
    """

    def __init__(
        self,
        node: Node,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        *,
        robot_namespaces: dict[int, str],
        use_namespace: bool,
        camera_optical_frame_id: str,
        output_width: int = CAMERA_WIDTH,
        output_height: int = CAMERA_HEIGHT,
        render_scale: float = 0.5,
        min_ball_pixels_full_res: int = DEFAULT_MIN_BALL_PIXELS,
        min_robot_pixels_full_res: int = DEFAULT_MIN_ROBOT_PIXELS,
    ) -> None:
        if not (0.0 < render_scale <= 1.0):
            raise ValueError(f"Parameter 'segmentation_scale' must be in (0.0, 1.0], got {render_scale}.")

        self._model = model
        self._data = data
        self._frame_id = camera_optical_frame_id
        self._output_width = int(output_width)
        self._output_height = int(output_height)
        self._render_width = max(1, int(round(self._output_width * render_scale)))
        self._render_height = max(1, int(round(self._output_height * render_scale)))

        area_scale = (self._render_width * self._render_height) / float(self._output_width * self._output_height)
        self._min_ball_pixels = max(1, int(round(min_ball_pixels_full_res * area_scale)))
        self._min_robot_pixels = max(1, int(round(min_robot_pixels_full_res * area_scale)))

        self._geom_to_label, self._robot_index_to_label = build_geom_label_lut(model)

        # Disable offscreen MSAA before creating the segmentation renderer: MSAA blends
        # RGB-encoded integer geom IDs across silhouette edges, corrupting labels and
        # producing out-of-range segids when scene.ngeom exceeds 255 (e.g. 4v4+).
        model.vis.quality.offsamples = 0
        self._renderer: mujoco.Renderer | None = mujoco.Renderer(
            model, height=self._render_height, width=self._render_width
        )
        self._renderer.enable_segmentation_rendering()
        self._scene_option = create_segmentation_scene_option()

        self._publishers: dict[int, dict[str, object]] = {}
        for robot_idx, namespace in robot_namespaces.items():
            prefix = f"{namespace}/" if use_namespace else ""
            self._publishers[robot_idx] = {
                "balls": node.create_publisher(BallArray, f"{prefix}balls_in_image", 1),
                "robots": node.create_publisher(RobotArray, f"{prefix}robots_in_image", 1),
                "line_mask": node.create_publisher(Image, f"{prefix}line_mask_in_image", 1),
            }

    def publish_for_robot(self, robot_index: int, camera_name: str, stamp: TimeMsg) -> None:
        """Render a segmentation frame for one robot camera and publish its 2D vision topics."""
        if self._renderer is None:
            return

        self._renderer.update_scene(self._data, camera=camera_name, scene_option=self._scene_option)
        seg = self._renderer.render()
        labels = segment_to_labels(seg, self._geom_to_label)

        pubs = self._publishers[robot_index]
        pubs["balls"].publish(
            extract_balls_from_labels(
                labels,
                stamp=stamp,
                frame_id=self._frame_id,
                output_width=self._output_width,
                output_height=self._output_height,
                min_pixels=self._min_ball_pixels,
            )
        )
        pubs["robots"].publish(
            extract_robots_from_labels(
                labels,
                observer_robot_index=robot_index,
                robot_index_to_label=self._robot_index_to_label,
                stamp=stamp,
                frame_id=self._frame_id,
                output_width=self._output_width,
                output_height=self._output_height,
                min_pixels=self._min_robot_pixels,
            )
        )
        pubs["line_mask"].publish(
            extract_line_mask_from_labels(
                labels,
                stamp=stamp,
                frame_id=self._frame_id,
                output_width=self._output_width,
                output_height=self._output_height,
            )
        )

    def close(self) -> None:
        """Release the underlying MuJoCo offscreen GL renderer."""
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
