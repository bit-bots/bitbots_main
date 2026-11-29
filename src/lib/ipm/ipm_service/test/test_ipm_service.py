# Copyright (c) 2022 Kenji Brameld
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

"""Tests of the IPM service callbacks (without middleware: static tf buffer, callbacks called directly)."""

from pathlib import Path
import sys

from bitbots_core.msgs.ipm_interfaces import MapPoint, MapPointCloud2
from bitbots_core.msgs.shape_msgs import Plane
from bitbots_core.msgs.vision_msgs import Point2D
from bitbots_core.pointcloud import from_points, to_array
from ipm_library.ipm import IPM
from ipm_service.ipm import IPMService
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
    K=[1338.64532, 0., 1026.12387, 0., 1337.89746, 748.42213, 0., 0., 1.])


def service(camera=None) -> IPMService:
    node = object.__new__(IPMService)
    node.ipm = IPM(StaticTfBuffer(), camera)
    return node


def test_map_point_no_camera_info():
    response = service().point_mapping_callback(MapPoint.Request(), MapPoint.Response())
    assert response.result == MapPoint.Response.RESULT_NO_CAMERA_INFO


def test_map_point_invalid_plane():
    # Request with the default plane a=b=c=0 should be an invalid plane
    response = service(CameraInfo()).point_mapping_callback(MapPoint.Request(), MapPoint.Response())
    assert response.result == MapPoint.Response.RESULT_INVALID_PLANE


def test_map_point_no_intersection_error():
    camera = CameraInfo(
        width=2048, height=1536, binning_x=4, binning_y=4,
        K=[1338.64532, 0., 1026.12387, 0., 1337.89746, 748.42213, 0., 0., 1.])
    req = MapPoint.Request(plane=Plane(coef=[0, 0, 1, 1]))
    response = service(camera).point_mapping_callback(req, MapPoint.Response())
    assert response.result == MapPoint.Response.RESULT_NO_INTERSECTION


def test_map_point():
    point = Point2D(x=100.0, y=100.0)
    # XY-plane at z = 1.0
    plane = Plane()
    plane.coef[2] = 1.0  # Normal in z direction
    plane.coef[3] = -1.0  # 1 meter distance
    req = MapPoint.Request(point=point, plane=plane)
    response = service(camera_info).point_mapping_callback(req, MapPoint.Response())
    assert response.result == MapPoint.Response.RESULT_SUCCESS
    expected_point = IPM(StaticTfBuffer(), camera_info).map_point(plane, point, Time().to_msg())
    assert response.point == expected_point


def test_map_point_cloud_no_camera_info():
    response = service().point_cloud_mapping_callback(MapPointCloud2.Request(), MapPointCloud2.Response())
    assert response.result == MapPointCloud2.Response.RESULT_NO_CAMERA_INFO


def test_map_point_cloud_invalid_plane():
    point_cloud = from_points('', Time(), np.zeros((0, 2)), names=('x', 'y'))
    # Request with the default plane a=b=c=0 should be an invalid plane
    response = service(CameraInfo()).point_cloud_mapping_callback(
        MapPointCloud2.Request(points=point_cloud), MapPointCloud2.Response())
    assert response.result == MapPointCloud2.Response.RESULT_INVALID_PLANE


def test_map_point_cloud():
    points = np.arange(100).reshape(-1, 2)
    point_cloud = from_points('', Time(), points, names=('x', 'y'))
    # Create Plane in the same frame as our camera with 1m distance facing the camera
    plane = Plane()
    plane.coef[2] = 1.0  # Normal in z direction
    plane.coef[3] = -1.0  # 1 meter distance
    req = MapPointCloud2.Request(points=point_cloud, plane=plane)
    response = service(camera_info).point_cloud_mapping_callback(req, MapPointCloud2.Response())
    assert response.result == MapPointCloud2.Response.RESULT_SUCCESS
    _, expected_points = IPM(StaticTfBuffer(), camera_info).map_points(plane, points, Time().to_msg())
    np.testing.assert_allclose(to_array(response.points), expected_points, rtol=1e-06)
