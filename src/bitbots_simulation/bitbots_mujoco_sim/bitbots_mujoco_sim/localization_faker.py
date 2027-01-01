import math

import numpy as np
from geometry_msgs.msg import Pose
from transforms3d.euler import quat2euler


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
