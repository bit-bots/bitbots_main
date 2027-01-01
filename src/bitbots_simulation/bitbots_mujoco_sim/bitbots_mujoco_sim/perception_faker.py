from dataclasses import dataclass

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose
from sensor_msgs.msg import CameraInfo
from soccer_vision_3d_msgs.msg import Ball, BallArray, Robot, RobotArray
from soccer_vision_attribute_msgs.msg import Robot as RobotAttribute
from transforms3d.euler import euler2quat
from transforms3d.quaternions import quat2mat

from bitbots_mujoco_sim.projection import (
    SELF_MATCH_DISTANCE_THRESHOLD,
    is_visible_in_optical_frame,
    pose_to_pos_quat,
    world_to_base_point,
    world_to_base_quaternion,
)

# Default 3D bounding box dimensions (x, y, z in meters) for detected robots, matching soccer_ipm.yaml.
DEFAULT_ROBOT_BB_SIZE = (0.5, 0.5, 1.0)

# Vertical offset (meters) in a robot's local frame used as an additional torso visibility sample point.
ROBOT_TORSO_VISIBILITY_OFFSET_Z = 0.15


@dataclass(frozen=True)
class PrecomputedRobotPoses:
    """Per-tick batch pose arrays shared across all observers to avoid O(N^2) quat2mat/Pose conversions."""

    positions: np.ndarray  # (N, 3)
    quats: np.ndarray  # (N, 4) wxyz
    rots: np.ndarray  # (N, 3, 3)
    torso_positions: np.ndarray  # (N, 3)

    @classmethod
    def from_poses(cls, robot_poses: list[Pose]) -> "PrecomputedRobotPoses":
        n = len(robot_poses)
        positions = np.empty((n, 3), dtype=float)
        quats = np.empty((n, 4), dtype=float)
        rots = np.empty((n, 3, 3), dtype=float)
        for i, pose in enumerate(robot_poses):
            p = pose.position
            o = pose.orientation
            positions[i, 0] = p.x
            positions[i, 1] = p.y
            positions[i, 2] = p.z
            quats[i, 0] = o.w
            quats[i, 1] = o.x
            quats[i, 2] = o.y
            quats[i, 3] = o.z
            rots[i] = quat2mat(quats[i])
        torso_positions = positions + rots[:, :, 2] * ROBOT_TORSO_VISIBILITY_OFFSET_Z
        return cls(positions=positions, quats=quats, rots=rots, torso_positions=torso_positions)

    @classmethod
    def from_planar(cls, poses_xyzyaw: list[tuple[float, float, float, float]]) -> "PrecomputedRobotPoses":
        n = len(poses_xyzyaw)
        positions = np.empty((n, 3), dtype=float)
        quats = np.empty((n, 4), dtype=float)
        rots = np.zeros((n, 3, 3), dtype=float)
        rots[:, 2, 2] = 1.0
        for i, (x, y, z, yaw) in enumerate(poses_xyzyaw):
            positions[i, 0] = x
            positions[i, 1] = y
            positions[i, 2] = z
            q = euler2quat(0.0, 0.0, yaw, axes="sxyz")
            quats[i, 0] = q[0]
            quats[i, 1] = q[1]
            quats[i, 2] = q[2]
            quats[i, 3] = q[3]
            c = np.cos(yaw)
            s = np.sin(yaw)
            rots[i, 0, 0] = c
            rots[i, 0, 1] = -s
            rots[i, 1, 0] = s
            rots[i, 1, 1] = c
        torso_positions = positions.copy()
        torso_positions[:, 2] += ROBOT_TORSO_VISIBILITY_OFFSET_Z
        return cls(positions=positions, quats=quats, rots=rots, torso_positions=torso_positions)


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


def _visible_mask_batch(
    points_in_base: np.ndarray,
    optical_from_base_trans: np.ndarray,
    optical_from_base_rot: np.ndarray,
    camera_info: CameraInfo,
    max_range: float | None,
) -> np.ndarray:
    """Vectorized optical frustum + range visibility check for an (M, 3) array of base-frame points."""
    pts_opt = points_in_base @ optical_from_base_rot.T + optical_from_base_trans
    depth = pts_opt[:, 2]
    vis = depth > 0.0
    if max_range is not None and max_range > 0.0:
        vis &= depth <= max_range
    if not np.any(vis):
        return vis
    fx, cx = camera_info.k[0], camera_info.k[2]
    fy, cy = camera_info.k[4], camera_info.k[5]
    safe_depth = np.where(vis, depth, 1.0)
    u = cx + fx * (pts_opt[:, 0] / safe_depth)
    v = cy + fy * (pts_opt[:, 1] / safe_depth)
    vis &= (u >= 0.0) & (u < camera_info.width) & (v >= 0.0) & (v < camera_info.height)
    return vis


def build_fake_balls_msg_from_arrays(
    *,
    stamp: TimeMsg,
    frame_id: str,
    base_pos: np.ndarray,
    base_rot: np.ndarray,
    ball_world_pos: np.ndarray | None,
    camera_info: CameraInfo | None = None,
    optical_from_base_trans: np.ndarray | None = None,
    optical_from_base_rot: np.ndarray | None = None,
    fov_gated: bool = True,
    max_range: float | None = None,
    noise_stddev: float = 0.0,
    rng: np.random.Generator | None = None,
) -> BallArray:
    """Fast array-backed version of ``build_fake_balls_msg`` sharing precomputed observer transforms."""
    msg = BallArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id

    if ball_world_pos is None:
        return msg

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
    if ball_pose is None:
        msg = BallArray()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        return msg

    base_pos, base_quat = pose_to_pos_quat(observer_pose)
    base_rot = quat2mat(base_quat)
    ball_world_pos, _ = pose_to_pos_quat(ball_pose)
    return build_fake_balls_msg_from_arrays(
        stamp=stamp,
        frame_id=frame_id,
        base_pos=base_pos,
        base_rot=base_rot,
        ball_world_pos=ball_world_pos,
        camera_info=camera_info,
        optical_from_base_trans=optical_from_base_trans,
        optical_from_base_rot=optical_from_base_rot,
        fov_gated=fov_gated,
        max_range=max_range,
        noise_stddev=noise_stddev,
        rng=rng,
    )


def build_fake_robots_msg_precomputed(
    *,
    stamp: TimeMsg,
    frame_id: str,
    base_pos: np.ndarray,
    base_quat: np.ndarray,
    base_rot: np.ndarray,
    other_positions: np.ndarray,
    other_quats: np.ndarray,
    other_torso_positions: np.ndarray,
    camera_info: CameraInfo | None = None,
    optical_from_base_trans: np.ndarray | None = None,
    optical_from_base_rot: np.ndarray | None = None,
    fov_gated: bool = True,
    max_range: float | None = None,
    noise_stddev: float = 0.0,
    rng: np.random.Generator | None = None,
    robot_bb_size: tuple[float, float, float] = DEFAULT_ROBOT_BB_SIZE,
    exclude_index: int | None = None,
) -> RobotArray:
    """Vectorized version of ``build_fake_robots_msg`` over precomputed world pose arrays."""
    msg = RobotArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id

    if fov_gated and (camera_info is None or optical_from_base_trans is None or optical_from_base_rot is None):
        raise ValueError("Camera info and optical transform are required when fov_gated is enabled.")

    n = other_positions.shape[0]
    if n == 0:
        return msg

    diff = other_positions - base_pos
    dist_sq = np.einsum("ij,ij->i", diff, diff)
    keep = dist_sq >= (SELF_MATCH_DISTANCE_THRESHOLD * SELF_MATCH_DISTANCE_THRESHOLD)
    if exclude_index is not None:
        keep[exclude_index] = False
    if not np.any(keep):
        return msg

    cand_indices = np.flatnonzero(keep)
    rel_positions = diff[cand_indices] @ base_rot

    if fov_gated:
        assert camera_info is not None and optical_from_base_trans is not None and optical_from_base_rot is not None
        vis = _visible_mask_batch(rel_positions, optical_from_base_trans, optical_from_base_rot, camera_info, max_range)
        not_vis = ~vis
        if np.any(not_vis):
            rel_torso = (other_torso_positions[cand_indices[not_vis]] - base_pos) @ base_rot
            vis[not_vis] = _visible_mask_batch(
                rel_torso, optical_from_base_trans, optical_from_base_rot, camera_info, max_range
            )
        vis_local = np.flatnonzero(vis)
    elif max_range is not None and max_range > 0.0:
        vis_local = np.flatnonzero(np.einsum("ij,ij->i", rel_positions, rel_positions) <= max_range * max_range)
    else:
        vis_local = np.arange(cand_indices.shape[0])

    if vis_local.size == 0:
        return msg

    bb_x, bb_y, bb_z = float(robot_bb_size[0]), float(robot_bb_size[1]), float(robot_bb_size[2])
    team_unknown = int(RobotAttribute.TEAM_UNKNOWN)
    num_unknown = int(RobotAttribute.NUMBER_UNKNOWN)
    for local_i in vis_local:
        orig_i = int(cand_indices[local_i])
        noisy_pos = _apply_xy_noise(rel_positions[local_i], noise_stddev, rng)
        rel_quat = world_to_base_quaternion(other_quats[orig_i], base_quat)

        robot_msg = Robot()
        pos = robot_msg.bb.center.position
        pos.x = float(noisy_pos[0])
        pos.y = float(noisy_pos[1])
        pos.z = float(noisy_pos[2])
        ori = robot_msg.bb.center.orientation
        ori.w = float(rel_quat[0])
        ori.x = float(rel_quat[1])
        ori.y = float(rel_quat[2])
        ori.z = float(rel_quat[3])
        sz = robot_msg.bb.size
        sz.x = bb_x
        sz.y = bb_y
        sz.z = bb_z
        robot_msg.attributes.team = team_unknown
        robot_msg.attributes.player_number = num_unknown
        robot_msg.confidence.confidence = 1.0
        msg.robots.append(robot_msg)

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
    if fov_gated and (camera_info is None or optical_from_base_trans is None or optical_from_base_rot is None):
        raise ValueError("Camera info and optical transform are required when fov_gated is enabled.")

    if not robot_poses:
        msg = RobotArray()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        return msg

    base_pos, base_quat = pose_to_pos_quat(observer_pose)
    base_rot = quat2mat(base_quat)
    precomputed = PrecomputedRobotPoses.from_poses(robot_poses)
    return build_fake_robots_msg_precomputed(
        stamp=stamp,
        frame_id=frame_id,
        base_pos=base_pos,
        base_quat=base_quat,
        base_rot=base_rot,
        other_positions=precomputed.positions,
        other_quats=precomputed.quats,
        other_torso_positions=precomputed.torso_positions,
        camera_info=camera_info,
        optical_from_base_trans=optical_from_base_trans,
        optical_from_base_rot=optical_from_base_rot,
        fov_gated=fov_gated,
        max_range=max_range,
        noise_stddev=noise_stddev,
        rng=rng,
        robot_bb_size=robot_bb_size,
    )
