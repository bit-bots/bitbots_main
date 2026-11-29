"""Helpers for ``foxglove.PointCloud`` (the replacement of ``sensor_msgs/PointCloud2``), like the Rust module
``bitbots_core::pointcloud``."""

from __future__ import annotations

import numpy as np

from bitbots_core.msgs.foxglove import PackedElementField, PointCloud, Pose, Quaternion, Vector3
from bitbots_core.time import Time

_TYPES = {
    np.dtype("<f4"): PackedElementField.NumericType.FLOAT32,
    np.dtype("<f8"): PackedElementField.NumericType.FLOAT64,
    np.dtype("u1"): PackedElementField.NumericType.UINT8,
    np.dtype("i1"): PackedElementField.NumericType.INT8,
    np.dtype("<u2"): PackedElementField.NumericType.UINT16,
    np.dtype("<i2"): PackedElementField.NumericType.INT16,
    np.dtype("<u4"): PackedElementField.NumericType.UINT32,
    np.dtype("<i4"): PackedElementField.NumericType.INT32,
}
_DTYPES = {int(v): k for k, v in _TYPES.items()}


def from_points(frame_id: str, stamp: Time, points: np.ndarray, names: tuple[str, ...] = ("x", "y", "z")) -> PointCloud:
    """Point cloud from an ``n x len(names)`` array (stored as float32) or a structured array (its fields as they
    are, e.g. ``x``, ``y``, ``z`` as float32 and ``rgb`` as uint32)."""
    if points.dtype.names is None:
        points = np.ascontiguousarray(points, dtype="<f4").reshape(-1, len(names))
        points = points.view(np.dtype([(n, "<f4") for n in names])).reshape(-1)
    fields = [
        PackedElementField(name=name, offset=points.dtype.fields[name][1], type=_TYPES[points.dtype.fields[name][0]])
        for name in points.dtype.names
    ]
    return PointCloud(
        timestamp=stamp.to_timestamp(),
        frame_id=frame_id,
        pose=Pose(position=Vector3(), orientation=Quaternion(w=1.0)),
        point_stride=points.dtype.itemsize,
        fields=fields,
        data=np.ascontiguousarray(points).tobytes(),
    )


def to_array(cloud: PointCloud, names: tuple[str, ...] = ("x", "y", "z")) -> np.ndarray:
    """The named fields of all points as an ``n x len(names)`` float64 array."""
    data = bytes(cloud.data)
    stride = cloud.point_stride
    count = len(data) // stride if stride else 0
    if count == 0:
        return np.empty((0, len(names)))
    by_name = {f.name: f for f in cloud.fields}
    columns = []
    for name in names:
        field = by_name[name]
        dtype = _DTYPES[int(field.type)]
        columns.append(
            np.ndarray(shape=(count,), dtype=dtype, buffer=data, offset=field.offset, strides=(stride,)).astype(float)
        )
    return np.stack(columns, axis=1) if columns else np.empty((count, 0))
