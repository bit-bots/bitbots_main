"""
Geometry helpers for messages (replacements of ``tf2_geometry_msgs`` and ``ros2_numpy`` functions).

Quaternion math uses ``transforms3d`` (w, x, y, z order internally).
"""

from __future__ import annotations

from typing import Any

import numpy as np
from transforms3d import quaternions

from bitbots_core.msgs import geometry_msgs


def numpify(msg: Any) -> np.ndarray:
    """Like ros2_numpy: ``Point``/``Vector3``/``Point32`` -> ``[x, y, z]``, ``Quaternion`` -> ``[x, y, z, w]``,
    ``Transform``/``Pose`` -> homogeneous 4x4 matrix."""
    if hasattr(msg, "translation") and hasattr(msg, "rotation"):
        return _homogeneous(numpify(msg.translation), msg.rotation)
    if hasattr(msg, "position") and hasattr(msg, "orientation"):
        return _homogeneous(numpify(msg.position), msg.orientation)
    if hasattr(msg, "w"):
        return np.array([msg.x, msg.y, msg.z, msg.w], dtype=float)
    return np.array([msg.x, msg.y, msg.z], dtype=float)


def _homogeneous(translation: np.ndarray, rotation: Any) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = quaternions.quat2mat(_wxyz(rotation))
    matrix[:3, 3] = translation
    return matrix


def msgify(msg_type: type, array: Any) -> Any:
    """``[x, y, z]`` -> ``Point``/``Vector3``/``Point32``, ``[x, y, z, w]`` -> ``Quaternion`` (like ros2_numpy)."""
    values = [float(v) for v in array]
    if len(values) == 4:
        return msg_type(x=values[0], y=values[1], z=values[2], w=values[3])
    return msg_type(x=values[0], y=values[1], z=values[2])


def _wxyz(q: Any) -> np.ndarray:
    return np.array([q.w, q.x, q.y, q.z], dtype=float)


def _quat_msg(q: np.ndarray) -> geometry_msgs.Quaternion:
    return geometry_msgs.Quaternion(w=float(q[0]), x=float(q[1]), y=float(q[2]), z=float(q[3]))


def _apply(transform: Any, position: np.ndarray) -> np.ndarray:
    t = transform.transform if hasattr(transform, "transform") else transform
    return quaternions.rotate_vector(position, _wxyz(t.rotation)) + numpify(t.translation)


def do_transform_point(point: Any, transform: Any) -> Any:
    """Transforms a ``Point`` (or the point of a ``PointStamped``) with a ``TransformStamped``."""
    if hasattr(point, "point"):
        out = geometry_msgs.PointStamped(header=transform.header, point=do_transform_point(point.point, transform))
        return out
    p = _apply(transform, numpify(point))
    return geometry_msgs.Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def do_transform_pose(pose: Any, transform: Any) -> Any:
    """Transforms a ``Pose`` (or the pose of a ``PoseStamped``) with a ``TransformStamped``."""
    if hasattr(pose, "pose") and hasattr(pose, "header"):
        return geometry_msgs.PoseStamped(header=transform.header, pose=do_transform_pose(pose.pose, transform))
    t = transform.transform
    p = _apply(transform, numpify(pose.position))
    q = quaternions.qmult(_wxyz(t.rotation), _wxyz(pose.orientation))
    return geometry_msgs.Pose(
        position=geometry_msgs.Point(x=float(p[0]), y=float(p[1]), z=float(p[2])), orientation=_quat_msg(q)
    )


def do_transform_vector3(vector: Any, transform: Any) -> Any:
    """Rotates a ``Vector3`` with a ``TransformStamped`` (no translation)."""
    v = quaternions.rotate_vector(numpify(vector), _wxyz(transform.transform.rotation))
    return geometry_msgs.Vector3(x=float(v[0]), y=float(v[1]), z=float(v[2]))
