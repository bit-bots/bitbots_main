import math

import numpy as np
import rclpy
import tf2_ros
from bitbots_tf_buffer import Buffer
from game_controller_hsl_interfaces.msg import GameState
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from transforms3d.euler import euler2quat, quat2euler


def planar_transform(x: float, y: float, yaw: float) -> np.ndarray:
    """Build a homogeneous 2D transformation matrix."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ]
    )


def yaw_from_quaternion(w: float, x: float, y: float, z: float) -> float:
    """Extract the rotation around the z-axis, dropping roll and pitch."""
    return float(quat2euler([w, x, y, z], axes="sxyz")[2])


def compute_map_pose_from_xy_yaw(x: float, y: float, yaw: float, flip_side: bool) -> tuple[float, float, float]:
    """Compute the planar pose (x, y, yaw) in the map frame from world planar coordinates."""
    if flip_side:
        return -x, -y, math.atan2(-math.sin(yaw), -math.cos(yaw))
    return float(x), float(y), math.atan2(math.sin(yaw), math.cos(yaw))


def compute_map_pose(world_pose: Pose, flip_side: bool) -> tuple[float, float, float]:
    """
    Compute the planar pose (x, y, yaw) of the robot in the map frame from the simulation world pose.

    :param world_pose: True pose of the robot's base link in the simulation world frame
    :param flip_side: Whether the map frame is rotated by half a turn relative to the world frame
    :returns: Planar position (x, y) and yaw of the robot in the map frame
    """
    o = world_pose.orientation
    yaw = yaw_from_quaternion(o.w, o.x, o.y, o.z)
    return compute_map_pose_from_xy_yaw(world_pose.position.x, world_pose.position.y, yaw, flip_side)


def compute_map_to_odom_from_tuples(
    world_xyz_yaw: tuple[float, float, float, float],
    odom_xyz_yaw: tuple[float, float, float, float],
    flip_side: bool,
) -> tuple[float, float, float, float]:
    """Compute planar map -> odom (x, y, z, yaw) directly from (x, y, z, yaw) tuples."""
    wx, wy, wz, wyaw = world_xyz_yaw
    ox, oy, oz, oyaw = odom_xyz_yaw
    mx, my, myaw = compute_map_pose_from_xy_yaw(wx, wy, wyaw, flip_side)
    dyaw = math.atan2(math.sin(myaw - oyaw), math.cos(myaw - oyaw))
    c = math.cos(dyaw)
    s = math.sin(dyaw)
    return mx - (c * ox - s * oy), my - (s * ox + c * oy), wz - oz, dyaw


def compute_map_to_odom(world_pose: Pose, odom_pose: Pose, flip_side: bool) -> tuple[float, float, float, float]:
    """
    Compute the planar map -> odom transform so that map -> base_link matches the ground truth.

    :param world_pose: True pose of the robot's base link in the simulation world frame
    :param odom_pose: Pose of the robot's base link in the odom frame
    :param flip_side: Whether the map frame is rotated by half a turn relative to the world frame
    :returns: Translation (x, y, z) and yaw of the odom frame in the map frame
    """
    wo = world_pose.orientation
    oo = odom_pose.orientation
    return compute_map_to_odom_from_tuples(
        (
            world_pose.position.x,
            world_pose.position.y,
            world_pose.position.z,
            yaw_from_quaternion(wo.w, wo.x, wo.y, wo.z),
        ),
        (odom_pose.position.x, odom_pose.position.y, odom_pose.position.z, yaw_from_quaternion(oo.w, oo.x, oo.y, oo.z)),
        flip_side,
    )


def pose_with_covariance_msg(world_pose: PoseStamped, flip_side: bool, map_frame: str) -> PoseWithCovarianceStamped:
    """
    Build a planar PoseWithCovarianceStamped message in the map frame from the ground truth pose.

    Mirrors the pose estimate published by bitbots_localization, with zero covariance.
    """
    x, y, yaw = compute_map_pose(world_pose.pose, flip_side)
    q = euler2quat(0.0, 0.0, yaw, axes="sxyz")

    pose_msg = PoseWithCovarianceStamped()
    pose_msg.header.stamp = world_pose.header.stamp
    pose_msg.header.frame_id = map_frame
    pose_msg.pose.pose.position.x = x
    pose_msg.pose.pose.position.y = y
    pose_msg.pose.pose.orientation.w = float(q[0])
    pose_msg.pose.pose.orientation.x = float(q[1])
    pose_msg.pose.pose.orientation.y = float(q[2])
    pose_msg.pose.pose.orientation.z = float(q[3])
    return pose_msg


class LocalizationFaker(Node):
    """
    Replaces the localization in simulation by publishing the map -> odom transform and
    pose_with_covariance from the ground truth pose.

    The map frame has its origin in the center of the field and its x-axis points towards the opponent goal.
    The robot is assumed to start on its own half, so if it spawns on the positive x half of the simulation world,
    the map frame is rotated by half a turn relative to the world frame.
    """

    def __init__(self) -> None:
        super().__init__("localization_faker")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value

        self.flip_side: bool | None = None
        self._last_first_half: bool | None = None

        self.tf_buffer = Buffer(Duration(seconds=10.0), self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.pose_publisher = self.create_publisher(PoseWithCovarianceStamped, "pose_with_covariance", 1)
        self.create_subscription(PoseStamped, "ground_truth/pose", self.ground_truth_callback, 1)
        self.create_subscription(GameState, "gamestate", self.gamestate_callback, 1)

    def gamestate_callback(self, msg: GameState) -> None:
        first_half = bool(msg.first_half)
        if self._last_first_half is not None and first_half != self._last_first_half:
            if self.flip_side is not None:
                self.flip_side = not self.flip_side
                self.get_logger().info(
                    f"Half changed (first_half={first_half}); flipped map side to flip_side={self.flip_side}"
                )
        self._last_first_half = first_half

    def ground_truth_callback(self, msg: PoseStamped) -> None:
        # Decide once on which half the robot started, so the map frame stays fixed afterwards
        if self.flip_side is None:
            self.flip_side = msg.pose.position.x > 0
            self.get_logger().info(f"Robot started on the {'positive' if self.flip_side else 'negative'} x half")

        self.pose_publisher.publish(pose_with_covariance_msg(msg, self.flip_side, self.map_frame))

        try:
            odom_to_base = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
            self.get_logger().warn(str(ex), throttle_duration_sec=5.0)
            return

        odom_pose = Pose()
        odom_pose.position.x = odom_to_base.transform.translation.x
        odom_pose.position.y = odom_to_base.transform.translation.y
        odom_pose.position.z = odom_to_base.transform.translation.z
        odom_pose.orientation = odom_to_base.transform.rotation
        x, y, z, yaw = compute_map_to_odom(msg.pose, odom_pose, self.flip_side)

        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.odom_frame
        transform.transform.translation.x = float(x)
        transform.transform.translation.y = float(y)
        transform.transform.translation.z = float(z)
        q = euler2quat(0.0, 0.0, yaw, axes="sxyz")
        transform.transform.rotation.w = float(q[0])
        transform.transform.rotation.x = float(q[1])
        transform.transform.rotation.y = float(q[2])
        transform.transform.rotation.z = float(q[3])
        self.tf_broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalizationFaker()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    node.destroy_node()
