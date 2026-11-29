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

from dataclasses import dataclass

import cv2
from bitbots_core.msgs.foxglove import CameraCalibration, PointCloud, RawImage
from bitbots_core.pointcloud import from_points
from ipm_library.exceptions import CameraInfoNotSetException
from ipm_library.ipm import IPM
from ipm_library.utils import create_horizontal_plane
import numpy as np
from numpy.lib import recfunctions as rfn

from bitbots_core import LookupError as TransformException
from bitbots_core import Node, Time, param


@dataclass
class Params:
    output_frame: str = param('base_footprint', 'Frame of the projected points (and of the ground plane)')
    type: str = param('mask', 'Input image type', choices=['mask', 'rgb_image'])
    scale: float = param(1.0, 'Scale of the image before the projection (fewer points)', min=0.0)
    use_distortion: bool = param(False, 'Use the distortion coefficients of the camera', read_only=True)


_CHANNELS = {'mono8': 1, '8UC1': 1, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}


def image_to_array(msg: RawImage) -> np.ndarray:
    """Image data as array (rows x columns [x channels]), without color conversion (like cv_bridge passthrough)."""
    channels = _CHANNELS[msg.encoding]
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    step = msg.step or msg.width * channels
    rows = data[:step * msg.height].reshape(msg.height, step)[:, :msg.width * channels]
    return rows.reshape(msg.height, msg.width, channels) if channels > 1 else rows


class IPMImageNode(Node):

    def __init__(self) -> None:
        # The original ran on one events executor
        super().__init__('ipm_image_node', mode='single')
        self.config = self.params(Params)
        self.ipm = IPM(self.tf, distortion=self.config.value.use_distortion)
        self.subscribe('camera_info', CameraCalibration, self.ipm.set_camera_info, 1)
        self.result_publisher = self.publisher('projected_point_cloud', PointCloud, 1)
        self.subscribe('input', RawImage, self.map_message, 1)

    def map_message(self, msg: RawImage) -> None:
        """
        Map a mask or complete rgb image as a pointcloud on the field plane.

        :param msg: Message containing a mask of pixels or complete
                    rgb image that should be projected
        """
        # Get params
        scale = self.config.value.scale
        output_frame = self.config.value.output_frame

        # Get field plane
        field = create_horizontal_plane()
        if field is None:
            return

        # Convert subsampled image
        image = cv2.resize(
            image_to_array(msg),
            (0, 0), fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)

        # Check if we have a mask or full image
        image_type = self.config.value.type
        if image_type == 'mask':
            # Get indices for all non 0 pixels (the pixels which should be displayed in the pointcloud)
            point_idx_tuple = np.where(image != 0)
        elif image_type == 'rgb_image':
            # Get indices for all pixels
            X, Y = np.meshgrid(np.arange(image.shape[1]), np.arange(image.shape[0]))
            point_idx_tuple = (Y.ravel(), X.ravel())
        else:
            self.log.error(f"Unsupported image type '{image_type}'!")
            return

        # Restructure index tuple to a array
        point_idx_array = np.empty((point_idx_tuple[0].shape[0], 2))
        point_idx_array[:, 0] = point_idx_tuple[1] / scale
        point_idx_array[:, 1] = point_idx_tuple[0] / scale

        stamp = Time.from_msg(msg.timestamp)
        # Map points
        try:
            points_on_plane = self.ipm.map_points(
                        field,
                        point_idx_array,
                        stamp.to_msg(),
                        plane_frame_id=output_frame,
                        output_frame_id=output_frame)[1]
        except CameraInfoNotSetException:
            self.log.warning(
                'Inverse perspective mapping should be performed, '
                'but no camera info was recived yet!',
                throttle_duration_sec=5)
            return
        except TransformException as e:
            self.log.warning(
                'Inverse perspective mapping should be performed, '
                f'but no transform was found: {e}',
                throttle_duration_sec=5)
            return

        # Define fields of the point cloud
        if image_type == 'rgb_image':
            # Color as packed rgb (like sensor_msgs/PointCloud2), from an RGB(A) or BGR(A) image
            rgb = image[:, :, :3]
            if msg.encoding.startswith('bgr'):
                rgb = rgb[:, :, ::-1]
            rgba = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2RGBA)
            pixel_values = np.ndarray(
                shape=(image.shape[0] * image.shape[1], ),
                dtype=np.uint32,
                buffer=memoryview(rgba))
            new_dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
            combined_points = np.empty(len(pixel_values), dtype=new_dtype)
            combined_points[['x', 'y', 'z']] = rfn.unstructured_to_structured(
                points_on_plane.astype(np.float32),
                names=('x', 'y', 'z')
            )
            combined_points['rgb'] = pixel_values
            points_on_plane = combined_points

        self.result_publisher.publish(from_points(output_frame, stamp, points_on_plane))


def main():
    node = IPMImageNode()
    try:
        node.spin()
    except KeyboardInterrupt:
        node.log.info('Shutting down IPM Image Node...')


if __name__ == '__main__':
    main()
