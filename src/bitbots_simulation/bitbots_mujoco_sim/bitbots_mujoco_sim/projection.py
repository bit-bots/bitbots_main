import numpy as np
from geometry_msgs.msg import Pose, TransformStamped
from sensor_msgs.msg import CameraInfo
from transforms3d.quaternions import qinverse, qmult, quat2mat

# Distance threshold (meters) to identify the observing robot's own entry in ground_truth/robots.
SELF_MATCH_DISTANCE_THRESHOLD = 1e-3


def pose_to_pos_quat(pose: Pose) -> tuple[np.ndarray, np.ndarray]:
    """Extract (position[3], quaternion[w, x, y, z]) numpy arrays from a geometry_msgs Pose."""
    pos = np.array([pose.position.x, pose.position.y, pose.position.z], dtype=float)
    quat = np.array([pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z], dtype=float)
    return pos, quat


def transform_to_trans_rot(tf_msg: TransformStamped) -> tuple[np.ndarray, np.ndarray]:
    """Extract (translation[3], rotation_matrix[3x3]) from a geometry_msgs TransformStamped."""
    t = tf_msg.transform.translation
    r = tf_msg.transform.rotation
    trans = np.array([t.x, t.y, t.z], dtype=float)
    rot = quat2mat([r.w, r.x, r.y, r.z])
    return trans, rot


def world_to_base_point(world_point: np.ndarray, base_pos: np.ndarray, base_rot: np.ndarray) -> np.ndarray:
    """Transform a 3D point from the simulation world frame into the observing robot's base frame."""
    return base_rot.T @ (world_point - base_pos)


def world_to_base_quaternion(world_quat: np.ndarray, base_quat: np.ndarray) -> np.ndarray:
    """Express a world-frame (w, x, y, z) quaternion relative to the observing robot's base frame."""
    return np.asarray(qmult(qinverse(base_quat), world_quat), dtype=float)


def base_to_optical_point(
    point_in_base: np.ndarray,
    optical_from_base_trans: np.ndarray,
    optical_from_base_rot: np.ndarray,
) -> np.ndarray:
    """Transform a 3D point from the robot's base frame into the ROS camera optical frame."""
    return optical_from_base_rot @ point_in_base + optical_from_base_trans


def world_to_optical_transform(
    base_pos: np.ndarray,
    base_rot: np.ndarray,
    optical_from_base_trans: np.ndarray,
    optical_from_base_rot: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Compose world -> base -> camera optical transform (R_CW, t_CW) so p_C = R_CW @ p_W + t_CW."""
    rot_cw = optical_from_base_rot @ base_rot.T
    trans_cw = optical_from_base_trans - rot_cw @ base_pos
    return rot_cw, trans_cw


def camera_intrinsics_matrix(camera_info: CameraInfo) -> np.ndarray:
    """Return the 3x3 pinhole camera intrinsics matrix K from a ROS CameraInfo message."""
    return np.array(camera_info.k, dtype=float).reshape(3, 3)


def project_optical_point(
    point_in_optical: np.ndarray,
    camera_info: CameraInfo,
) -> tuple[float, float, float] | None:
    """Project a ROS optical-frame point (+x right, +y down, +z forward) to (u, v, depth), or None if behind camera."""
    depth = float(point_in_optical[2])
    if depth <= 0.0:
        return None
    fx, cx = camera_info.k[0], camera_info.k[2]
    fy, cy = camera_info.k[4], camera_info.k[5]
    u = float(cx + fx * (point_in_optical[0] / depth))
    v = float(cy + fy * (point_in_optical[1] / depth))
    return u, v, depth


def is_visible_in_optical_frame(
    point_in_base: np.ndarray,
    optical_from_base_trans: np.ndarray,
    optical_from_base_rot: np.ndarray,
    camera_info: CameraInfo,
    max_range: float | None = None,
) -> bool:
    """Return whether a base-frame point falls inside the camera optical frustum and optional max range."""
    point_in_optical = base_to_optical_point(point_in_base, optical_from_base_trans, optical_from_base_rot)
    projected = project_optical_point(point_in_optical, camera_info)
    if projected is None:
        return False
    u, v, depth = projected
    if max_range is not None and max_range > 0.0 and depth > max_range:
        return False
    return 0.0 <= u < camera_info.width and 0.0 <= v < camera_info.height
