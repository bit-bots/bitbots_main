import numpy as np
import rclpy
import tf2_ros
from bitbots_tf_buffer import Buffer
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from soccer_vision_3d_msgs.msg import Ball, BallArray, Robot, RobotArray
from soccer_vision_attribute_msgs.msg import Robot as RobotAttribute
from transforms3d.quaternions import quat2mat

from bitbots_mujoco_sim.ground_truth import GroundTruthPairer
from bitbots_mujoco_sim.projection import (
    SELF_MATCH_DISTANCE_THRESHOLD,
    is_visible_in_optical_frame,
    pose_to_pos_quat,
    transform_to_trans_rot,
    world_to_base_point,
    world_to_base_quaternion,
)

# Default 3D bounding box dimensions (x, y, z in meters) for detected robots, matching soccer_ipm.yaml.
DEFAULT_ROBOT_BB_SIZE = (0.5, 0.5, 1.0)

# Vertical offset (meters) in a robot's local frame used as an additional torso visibility sample point.
ROBOT_TORSO_VISIBILITY_OFFSET_Z = 0.15


def _apply_xy_noise(
    point: np.ndarray,
    noise_stddev: float,
    rng: np.random.Generator | None,
) -> np.ndarray:
    if noise_stddev <= 0.0:
        return point
    generator = rng if rng is not None else np.random.default_rng()
    noisy = point.copy()
    noisy[:2] += generator.normal(scale=noise_stddev, size=2)
    return noisy


def build_fake_balls_msg(
    *,
    stamp: TimeMsg,
    frame_id: str,
    observer_pose: Pose,
    ball_pose: Pose | None,
    camera_info: CameraInfo | None = None,
    optical_from_base_trans: np.ndarray | None = None,
    optical_from_base_rot: np.ndarray | None = None,
    fov_gated: bool = True,
    max_range: float | None = None,
    noise_stddev: float = 0.0,
    rng: np.random.Generator | None = None,
) -> BallArray:
    """Build a synthetic 3D BallArray message in the observing robot's base frame.

    An empty BallArray is still returned when the ball is not visible so downstream filters
    can perform negative-observation updates.
    """
    msg = BallArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id

    if ball_pose is None:
        return msg

    base_pos, base_quat = pose_to_pos_quat(observer_pose)
    base_rot = quat2mat(base_quat)
    ball_world_pos, _ = pose_to_pos_quat(ball_pose)
    rel_pos = world_to_base_point(ball_world_pos, base_pos, base_rot)

    if fov_gated:
        if camera_info is None or optical_from_base_trans is None or optical_from_base_rot is None:
            raise ValueError("Camera info and optical transform are required when fov_gated is enabled.")
        if not is_visible_in_optical_frame(
            rel_pos, optical_from_base_trans, optical_from_base_rot, camera_info, max_range=max_range
        ):
            return msg
    elif max_range is not None and max_range > 0.0:
        if float(np.linalg.norm(rel_pos)) > max_range:
            return msg

    noisy_pos = _apply_xy_noise(rel_pos, noise_stddev, rng)
    ball_msg = Ball()
    ball_msg.center.x = float(noisy_pos[0])
    ball_msg.center.y = float(noisy_pos[1])
    ball_msg.center.z = float(noisy_pos[2])
    ball_msg.confidence.confidence = 1.0
    msg.balls.append(ball_msg)
    return msg


def build_fake_robots_msg(
    *,
    stamp: TimeMsg,
    frame_id: str,
    observer_pose: Pose,
    robot_poses: list[Pose],
    camera_info: CameraInfo | None = None,
    optical_from_base_trans: np.ndarray | None = None,
    optical_from_base_rot: np.ndarray | None = None,
    fov_gated: bool = True,
    max_range: float | None = None,
    noise_stddev: float = 0.0,
    rng: np.random.Generator | None = None,
    robot_bb_size: tuple[float, float, float] = DEFAULT_ROBOT_BB_SIZE,
) -> RobotArray:
    """Build a synthetic 3D RobotArray message in the observing robot's base frame.

    Matches bitbots_vision by reporting detected robots as TEAM_UNKNOWN and NUMBER_UNKNOWN;
    teammate identification is handled downstream by robot_filter via team_data.
    """
    msg = RobotArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id

    if fov_gated and (camera_info is None or optical_from_base_trans is None or optical_from_base_rot is None):
        raise ValueError("Camera info and optical transform are required when fov_gated is enabled.")

    base_pos, base_quat = pose_to_pos_quat(observer_pose)
    base_rot = quat2mat(base_quat)
    local_torso_offset = np.array([0.0, 0.0, ROBOT_TORSO_VISIBILITY_OFFSET_Z], dtype=float)

    for other_pose in robot_poses:
        other_pos, other_quat = pose_to_pos_quat(other_pose)
        if float(np.linalg.norm(other_pos - base_pos)) < SELF_MATCH_DISTANCE_THRESHOLD:
            continue

        rel_pos = world_to_base_point(other_pos, base_pos, base_rot)
        if fov_gated:
            assert camera_info is not None and optical_from_base_trans is not None and optical_from_base_rot is not None
            other_torso_world = other_pos + quat2mat(other_quat) @ local_torso_offset
            rel_torso = world_to_base_point(other_torso_world, base_pos, base_rot)
            if not (
                is_visible_in_optical_frame(
                    rel_pos, optical_from_base_trans, optical_from_base_rot, camera_info, max_range=max_range
                )
                or is_visible_in_optical_frame(
                    rel_torso, optical_from_base_trans, optical_from_base_rot, camera_info, max_range=max_range
                )
            ):
                continue
        elif max_range is not None and max_range > 0.0:
            if float(np.linalg.norm(rel_pos)) > max_range:
                continue

        noisy_pos = _apply_xy_noise(rel_pos, noise_stddev, rng)
        rel_quat = world_to_base_quaternion(other_quat, base_quat)

        robot_msg = Robot()
        robot_msg.bb.center.position.x = float(noisy_pos[0])
        robot_msg.bb.center.position.y = float(noisy_pos[1])
        robot_msg.bb.center.position.z = float(noisy_pos[2])
        robot_msg.bb.center.orientation.w = float(rel_quat[0])
        robot_msg.bb.center.orientation.x = float(rel_quat[1])
        robot_msg.bb.center.orientation.y = float(rel_quat[2])
        robot_msg.bb.center.orientation.z = float(rel_quat[3])
        robot_msg.bb.size.x = float(robot_bb_size[0])
        robot_msg.bb.size.y = float(robot_bb_size[1])
        robot_msg.bb.size.z = float(robot_bb_size[2])
        robot_msg.attributes.team = int(RobotAttribute.TEAM_UNKNOWN)
        robot_msg.attributes.player_number = int(RobotAttribute.NUMBER_UNKNOWN)
        robot_msg.confidence.confidence = 1.0
        msg.robots.append(robot_msg)

    return msg


class PerceptionFaker(Node):
    """
    Replaces vision and IPM in simulation by publishing synthetic 3D ball and robot detections
    from simulator ground truth poses, CameraInfo, and the robot's local camera TF.
    """

    def __init__(self) -> None:
        super().__init__("perception_faker")
        self.base_frame = str(self.declare_parameter("base_frame", "base_link").value)
        self.camera_info_topic = str(self.declare_parameter("camera_info_topic", "zed/zed_node/rgb/camera_info").value)
        self.fov_gated = bool(self.declare_parameter("fov_gated", True).value)
        self.max_range = float(self.declare_parameter("max_range", 0.0).value)
        self.noise_stddev = float(self.declare_parameter("noise_stddev", 0.0).value)
        self.rate = float(self.declare_parameter("rate", 16.67).value)

        if self.max_range < 0.0:
            raise ValueError("Parameter 'max_range' must be non-negative.")
        if self.noise_stddev < 0.0:
            raise ValueError("Parameter 'noise_stddev' must be non-negative.")
        if self.rate <= 0.0:
            raise ValueError("Parameter 'rate' must be strictly positive.")

        self._publish_period_ns = round(1e9 / self.rate)
        self._last_publish_ns: int | None = None
        self._rng = np.random.default_rng()

        self._ball_pose: Pose | None = None
        self._ground_truth_pairer = GroundTruthPairer()
        self._camera_info: CameraInfo | None = None

        self.tf_buffer = Buffer(Duration(seconds=10), self)

        self.balls_pub = self.create_publisher(BallArray, "balls_relative", 1)
        self.robots_pub = self.create_publisher(RobotArray, "robots_relative", 1)

        gt_depth = self._ground_truth_pairer.history_length
        self.create_subscription(CameraInfo, self.camera_info_topic, self._camera_info_callback, 1)
        self.create_subscription(PoseStamped, "ground_truth/ball", self._ball_callback, 1)
        self.create_subscription(PoseArray, "ground_truth/robots", self._robots_callback, gt_depth)
        self.create_subscription(PoseStamped, "ground_truth/pose", self._pose_callback, gt_depth)

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        self._camera_info = msg

    def _ball_callback(self, msg: PoseStamped) -> None:
        self._ball_pose = msg.pose

    def _robots_callback(self, msg: PoseArray) -> None:
        self._handle_robot_poses(self._ground_truth_pairer.add_robots(msg))

    def _pose_callback(self, msg: PoseStamped) -> None:
        self._handle_robot_poses(self._ground_truth_pairer.add_observer(msg))

    def _handle_robot_poses(self, pair: tuple[PoseStamped, list[Pose]] | None) -> None:
        """Publish detections once the observer and robot poses of the same simulation step are available."""
        if pair is not None:
            self._publish_detections(*pair)
        elif self._ground_truth_pairer.stalled:
            self.get_logger().warn(
                "Waiting for messages with matching stamps on 'ground_truth/pose' and 'ground_truth/robots'.",
                throttle_duration_sec=5.0,
            )

    def _publish_detections(self, msg: PoseStamped, robot_poses: list[Pose]) -> None:
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        if self._last_publish_ns is not None and stamp_ns < self._last_publish_ns:
            self.get_logger().warn(
                f"Ground truth time jumped back by {(self._last_publish_ns - stamp_ns) / 1e9:.2f} s, "
                "the simulator was probably restarted. Resetting the publish rate limit."
            )
            self._last_publish_ns = None
        if self._last_publish_ns is not None and stamp_ns - self._last_publish_ns < self._publish_period_ns:
            return

        optical_trans: np.ndarray | None = None
        optical_rot: np.ndarray | None = None
        if self.fov_gated:
            if self._camera_info is None:
                self.get_logger().warn(
                    f"Waiting for camera info on '{self.camera_info_topic}' before publishing FOV-gated detections.",
                    throttle_duration_sec=5.0,
                )
                return
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    self._camera_info.header.frame_id,
                    self.base_frame,
                    msg.header.stamp,
                    timeout=Duration(seconds=0.05),
                )
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
                self.get_logger().warn(str(ex), throttle_duration_sec=5.0)
                return
            optical_trans, optical_rot = transform_to_trans_rot(tf_msg)

        self._last_publish_ns = stamp_ns
        stamp = msg.header.stamp

        max_range = self.max_range or None
        balls_msg = build_fake_balls_msg(
            stamp=stamp,
            frame_id=self.base_frame,
            observer_pose=msg.pose,
            ball_pose=self._ball_pose,
            camera_info=self._camera_info,
            optical_from_base_trans=optical_trans,
            optical_from_base_rot=optical_rot,
            fov_gated=self.fov_gated,
            max_range=max_range,
            noise_stddev=self.noise_stddev,
            rng=self._rng,
        )
        self.balls_pub.publish(balls_msg)

        robots_msg = build_fake_robots_msg(
            stamp=stamp,
            frame_id=self.base_frame,
            observer_pose=msg.pose,
            robot_poses=robot_poses,
            camera_info=self._camera_info,
            optical_from_base_trans=optical_trans,
            optical_from_base_rot=optical_rot,
            fov_gated=self.fov_gated,
            max_range=max_range,
            noise_stddev=self.noise_stddev,
            rng=self._rng,
        )
        self.robots_pub.publish(robots_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionFaker()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    node.destroy_node()
