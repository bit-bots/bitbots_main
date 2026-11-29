# Copyright (c) 2022 Hamburg Bit-Bots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Test doubles: a static tf buffer (like tf2_ros.Buffer with set_transform_static) and a camera info."""

from types import SimpleNamespace

from bitbots_core.geometry import do_transform_point
from bitbots_core.msgs.geometry_msgs import PointStamped, Quaternion, TransformStamped, Vector3
import numpy as np
from transforms3d import quaternions

from bitbots_core import LookupError as TransformException


def CameraInfo(frame_id='', width=0, height=0, binning_x=0, binning_y=0, K=None, D=None):  # noqa: N802, N803
    """Camera info like foxglove.CameraCalibration, with the binning of sensor_msgs/CameraInfo."""
    return SimpleNamespace(
        frame_id=frame_id, width=width, height=height, binning_x=binning_x, binning_y=binning_y,
        K=list(K) if K is not None else [0.0] * 9, D=list(D) if D is not None else [])


class StaticTfBuffer:
    """Static transforms between directly connected frames (and their inverses)."""

    def __init__(self):
        self._transforms = {}

    def set_transform_static(self, transform: TransformStamped, _authority: str) -> None:
        self._transforms[(transform.header.frame_id, transform.child_frame_id)] = transform

    def lookup_transform(self, target, source, time=None, timeout=0.0) -> TransformStamped:
        if target == source:
            t = TransformStamped()
            t.transform.rotation.w = 1.0
            return t
        if (target, source) in self._transforms:
            return self._transforms[(target, source)]
        if (source, target) in self._transforms:
            t = self._transforms[(source, target)].transform
            q = [t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z]
            q_inv = quaternions.qinverse(q)
            translation = -quaternions.rotate_vector(
                [t.translation.x, t.translation.y, t.translation.z], q_inv)
            inverse = TransformStamped()
            inverse.header.frame_id, inverse.child_frame_id = target, source
            inverse.transform.translation = Vector3(
                x=float(translation[0]), y=float(translation[1]), z=float(translation[2]))
            inverse.transform.rotation = Quaternion(
                w=float(q_inv[0]), x=float(q_inv[1]), y=float(q_inv[2]), z=float(q_inv[3]))
            return inverse
        raise TransformException(f'No transform from {source} to {target}')

    def transform(self, msg: PointStamped, target: str, timeout=0.0) -> PointStamped:
        transform = self.lookup_transform(target, msg.header.frame_id)
        out = PointStamped(point=do_transform_point(msg.point, transform))
        out.header.frame_id = target
        out.header.stamp = msg.header.stamp
        return out


__all__ = ['CameraInfo', 'StaticTfBuffer', 'np']
