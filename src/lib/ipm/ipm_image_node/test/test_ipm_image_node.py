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

# flake8: noqa

"""Tests of the projection of the IPM image node (without middleware: fake publisher and a static tf buffer)."""

import sys
from pathlib import Path
from types import SimpleNamespace

from bitbots_core.msgs.foxglove import RawImage
from bitbots_core.msgs.geometry_msgs import TransformStamped
from bitbots_core.pointcloud import to_array
from ipm_image_node.ipm import IPMImageNode, image_to_array
from ipm_library.ipm import IPM
import numpy as np

from bitbots_core import Time

sys.path.insert(0, str(Path(__file__).parents[2] / 'ipm_library' / 'test'))
from tf_helper import CameraInfo, StaticTfBuffer  # noqa: E402

camera_info = CameraInfo(
    frame_id='camera_optical_frame',
    width=2048,
    height=1536,
    binning_x=4,
    binning_y=4,
    K=[1338.64532, 0., 1024.0, 0., 1337.89746, 768.0, 0., 0., 1.])

img_center_x = camera_info.width / camera_info.binning_x // 2
img_center_y = camera_info.height / camera_info.binning_y // 2


def run_node(image: np.ndarray, encoding: str, mode: str = 'mask'):
    """Runs map_message of the node with a camera one meter above base_footprint, returns the published cloud."""
    tf_buffer = StaticTfBuffer()
    tf = TransformStamped(child_frame_id='base_footprint')
    tf.header.frame_id = 'camera_optical_frame'
    tf.transform.translation.z = 1.0
    tf.transform.rotation.w = 1.0
    tf_buffer.set_transform_static(tf, '')
    node = object.__new__(IPMImageNode)
    node.config = SimpleNamespace(value=SimpleNamespace(
        output_frame='base_footprint', type=mode, scale=1.0, use_distortion=False))
    node.ipm = IPM(tf_buffer, camera_info)
    published = []
    node.result_publisher = SimpleNamespace(publish=published.append)
    stamp = Time.from_seconds(12.5)
    msg = RawImage(
        timestamp=stamp.to_timestamp(), frame_id='camera_optical_frame', width=image.shape[1],
        height=image.shape[0], encoding=encoding, step=image.shape[1] * (image.shape[2] if image.ndim == 3 else 1),
        data=image.tobytes())
    node.map_message(msg)
    assert len(published) == 1
    return published[0], stamp


def test_image_to_array_with_padding():
    msg = RawImage(width=2, height=2, encoding='mono8', step=4, data=bytes([1, 2, 0, 0, 3, 4, 0, 0]))
    np.testing.assert_array_equal(image_to_array(msg), [[1, 2], [3, 4]])


def test_ipm_mask():
    image_np = np.zeros(
        (camera_info.height // camera_info.binning_y, camera_info.width // camera_info.binning_x), dtype=np.uint8)
    image_np[int(img_center_y), int(img_center_x)] = 1
    image_np[int(img_center_y) + 1, int(img_center_x) + 1] = 255
    out, stamp = run_node(image_np, 'mono8')
    output_np = to_array(out)
    assert len(output_np) == 2, 'Wrong number of pixels'
    assert Time.from_msg(out.timestamp) == stamp, 'Time stamp got changed by the ipm'
    assert out.frame_id == 'base_footprint', 'Output frame is not "base_footprint"'
    np.testing.assert_allclose(output_np[0], [0.0, 0.0, 0.0], atol=1e-6)


def test_ipm_image():
    image_np = np.empty(
        (camera_info.height // camera_info.binning_y, camera_info.width // camera_info.binning_x, 3), dtype=np.uint8)
    image_np[..., 0] = 0
    image_np[..., 1] = 10
    image_np[..., 2] = 100
    image_np[int(img_center_y), int(img_center_x), :] = 255
    out, _ = run_node(image_np, 'rgb8', mode='rgb_image')
    output_np = to_array(out, ('x', 'y', 'z', 'rgb'))
    assert len(output_np) == image_np.shape[0] * image_np.shape[1], 'Wrong number of pixels'
    center = int(img_center_y) * image_np.shape[1] + int(img_center_x)
    np.testing.assert_allclose(output_np[center, :3], [0.0, 0.0, 0.0], atol=1e-6)
    # Packed RGBA (little endian: red in the lowest byte)
    assert int(output_np[center, 3]) == 0xFFFFFFFF
    assert int(output_np[0, 3]) == 0xFF640A00
