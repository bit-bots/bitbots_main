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

from bitbots_core.msgs.foxglove import CameraCalibration as CameraInfo
from bitbots_core.msgs.ipm_interfaces import MapPoint, MapPointCloud2
from bitbots_core.pointcloud import from_points, to_array
from ipm_library.exceptions import InvalidPlaneException, NoIntersectionError
from ipm_library.ipm import IPM

from bitbots_core import Node, Time, param


@dataclass
class Params:
    use_distortion: bool = param(False, 'Use the distortion coefficients of the camera', read_only=True)


class IPMService(Node):

    def __init__(self) -> None:
        # Single threaded like the events executor of the original
        super().__init__('ipm_service', mode='single')
        # Declare params
        self.params(Params)
        self.tf_buffer = self.tf
        # Create ipm library instance
        self.ipm = IPM(self.tf_buffer, distortion=self.get_param('use_distortion'))
        # Create subs
        self.camera_info_sub = self.subscribe('camera_info', CameraInfo, self.ipm.set_camera_info, 1)
        # Create services
        self.point_srv = self.service(
            'map_point', MapPoint, lambda request: self.point_mapping_callback(request, MapPoint.Response()))
        self.point_cloud_srv = self.service(
            'map_pointcloud2', MapPointCloud2,
            lambda request: self.point_cloud_mapping_callback(request, MapPointCloud2.Response()))

    def point_mapping_callback(
            self,
            request: MapPoint.Request,
            response: MapPoint.Response) -> MapPoint.Response:
        """
        Process the service request to map a given point.

        :param request: Service request
        :param response: Service response instance
        :returns: Filled out service response
        """
        # Check for camera info
        if not self.ipm.camera_info_received():
            response.result = MapPoint.Response.RESULT_NO_CAMERA_INFO
            return response

        # Map optional plane_frame_id from '' to None
        if request.plane_frame_id == '':
            plane_frame_id = None
        else:
            plane_frame_id = request.plane_frame_id

        # Map optional output_frame_id from '' to None
        if request.output_frame_id == '':
            output_frame_id = None
        else:
            output_frame_id = request.output_frame_id

        # Maps the given point and handle different result scenarios
        try:
            response.point = self.ipm.map_point(
                request.plane,
                request.point,
                request.time,
                plane_frame_id,
                output_frame_id)
            response.result = MapPoint.Response.RESULT_SUCCESS
        except NoIntersectionError:
            response.result = MapPoint.Response.RESULT_NO_INTERSECTION
        except InvalidPlaneException:
            response.result = MapPoint.Response.RESULT_INVALID_PLANE
        return response

    def point_cloud_mapping_callback(
            self,
            request: MapPointCloud2.Request,
            response: MapPointCloud2.Response) -> MapPointCloud2.Response:
        """
        Process the service request to map a given point cloud.

        Input points are defined in image space.

        :param request: Service request
        :param response: Service response instance
        :returns: Filled out service response
        """
        # Check for camera info
        if not self.ipm.camera_info_received():
            response.result = MapPointCloud2.Response.RESULT_NO_CAMERA_INFO
            return response

        # Map optional plane_frame_id from '' to None
        if request.plane_frame_id == '':
            plane_frame_id = None
        else:
            plane_frame_id = request.plane_frame_id

        # Map optional output_frame_id from '' to None
        if request.output_frame_id == '':
            output_frame_id = None
        else:
            output_frame_id = request.output_frame_id

        # Map the given point and handle different result scenarios
        try:
            header, mapped_points = self.ipm.map_points(
                request.plane,
                to_array(request.points, ('x', 'y')),
                Time.from_msg(request.points.timestamp).to_msg(),
                plane_frame_id,
                output_frame_id)

            # Convert them into a PointCloud2
            response.points = from_points(header.frame_id, Time.from_msg(header.stamp), mapped_points)

            response.result = MapPointCloud2.Response.RESULT_SUCCESS
        except InvalidPlaneException:
            response.result = MapPointCloud2.Response.RESULT_INVALID_PLANE

        return response


def main():
    node = IPMService()
    try:
        # Spin the node to process incoming messages
        node.spin()
    except KeyboardInterrupt:
        node.log.info('Shutting down IPM service node.')


if __name__ == '__main__':
    main()
