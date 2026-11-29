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

from dataclasses import dataclass, field

from bitbots_core.msgs.foxglove import CameraCalibration as CameraInfo
from ipm_library.ipm import IPM

from bitbots_core import Node, param
from soccer_ipm.msgs.ball import map_ball_array
from soccer_ipm.msgs.field_boundary import map_field_boundary
from soccer_ipm.msgs.goalpost import map_goalpost_array
from soccer_ipm.msgs.markings import map_marking_array
from soccer_ipm.msgs.obstacles import map_obstacle_array
from soccer_ipm.msgs.robots import map_robot_array
from soccer_ipm.utils import catch_camera_info_not_set_error, catch_tf_timing_error
import bitbots_core.msgs.soccer_vision_2d_msgs as sv2dm
import bitbots_core.msgs.soccer_vision_3d_msgs as sv3dm



def _dimensions(size_x: float, size_y: float, size_z: float):
    @dataclass
    class Dimensions:
        x: float = param(size_x, 'Default size in x direction (m)')
        y: float = param(size_y, 'Default size in y direction (m)')
        z: float = param(size_z, 'Default size in z direction (m)')
    return Dimensions


def _footpoint_objects(x: float, y: float, z: float):
    dimensions = _dimensions(x, y, z)

    @dataclass
    class FootpointObjects:
        footpoint_out_of_image_threshold: float = param(
            0.8, 'Relative height in the image above which the foot point is considered out of the image')
        object_default_dimensions: dimensions = field(default_factory=dimensions)
    return FootpointObjects


_Goalposts = _footpoint_objects(0.1, 0.1, 1.0)
_Obstacles = _footpoint_objects(0.2, 0.2, 1.0)
_Robots = _footpoint_objects(0.2, 0.2, 1.0)


@dataclass
class _Balls:
    ball_diameter: float = param(0.153, 'Diameter of the ball (m)')


@dataclass
class Params:
    balls: _Balls = field(default_factory=_Balls)
    goalposts: _Goalposts = field(default_factory=_Goalposts)
    obstacles: _Obstacles = field(default_factory=_Obstacles)
    robots: _Robots = field(default_factory=_Robots)
    output_frame: str = param('base_footprint', 'Frame of the mapped objects')
    use_distortion: bool = param(False, 'Use the distortion coefficients of the camera', read_only=True)


class SoccerIPM(Node):

    def __init__(self) -> None:
        # Single threaded like the events executor of the original
        super().__init__('soccer_ipm', mode='single')
        self.params(Params)
        self.tf_buffer = self.tf

        # Create an IPM instance
        self.ipm = IPM(self.tf_buffer, distortion=self.get_param('use_distortion'))

        # Subscribe to camera info
        self.subscribe('camera_info', CameraInfo, self.ipm.set_camera_info, 1)

        # Create processing pipelines

        # Balls
        ball_publisher = self.publisher('balls_relative', sv3dm.BallArray, 1)

        @catch_camera_info_not_set_error(self.log)
        @catch_tf_timing_error(self.log)
        def ball_sub(msg):
            ball_publisher.publish(
                map_ball_array(
                    msg,
                    ipm=self.ipm,
                    output_frame=self.get_param('output_frame'),
                    logger=self.log,
                    ball_diameter=self.get_param('balls.ball_diameter')
                )
            )

        self.subscribe('balls_in_image', sv2dm.BallArray, ball_sub, 1)

        # Goal posts
        goalpost_publisher = self.publisher('goal_posts_relative', sv3dm.GoalpostArray, 1)

        @catch_camera_info_not_set_error(self.log)
        @catch_tf_timing_error(self.log)
        def goalpost_pub(msg):
            goalpost_publisher.publish(
                map_goalpost_array(
                    msg,
                    ipm=self.ipm,
                    output_frame=self.get_param('output_frame'),
                    logger=self.log,
                    footpoint_out_of_image_threshold=self.get_param(
                        'goalposts.footpoint_out_of_image_threshold'),
                    object_default_dimensions=(
                        self.get_param('goalposts.object_default_dimensions.x'),
                        self.get_param('goalposts.object_default_dimensions.y'),
                        self.get_param('goalposts.object_default_dimensions.z')
                    )
                )
            )

        self.subscribe('goal_posts_in_image', sv2dm.GoalpostArray, goalpost_pub, 1)

        # Robots
        robot_publisher = self.publisher('robots_relative', sv3dm.RobotArray, 1)

        @catch_camera_info_not_set_error(self.log)
        @catch_tf_timing_error(self.log)
        def robot_sub(msg):
            robot_publisher.publish(
                map_robot_array(
                    msg,
                    ipm=self.ipm,
                    output_frame=self.get_param('output_frame'),
                    logger=self.log,
                    footpoint_out_of_image_threshold=self.get_param(
                        'robots.footpoint_out_of_image_threshold'),
                    object_default_dimensions=(
                        self.get_param('robots.object_default_dimensions.x'),
                        self.get_param('robots.object_default_dimensions.y'),
                        self.get_param('robots.object_default_dimensions.z')
                    )
                )
            )

        self.subscribe('robots_in_image', sv2dm.RobotArray, robot_sub, 1)

        # Obstacles
        obstacle_publisher = self.publisher('obstacles_relative', sv3dm.ObstacleArray, 1)

        @catch_camera_info_not_set_error(self.log)
        @catch_tf_timing_error(self.log)
        def obstacle_sub(msg):
            obstacle_publisher.publish(
                map_obstacle_array(
                    msg,
                    ipm=self.ipm,
                    output_frame=self.get_param('output_frame'),
                    logger=self.log,
                    footpoint_out_of_image_threshold=self.get_param(
                        'obstacles.footpoint_out_of_image_threshold'),
                    object_default_dimensions=(
                        self.get_param('obstacles.object_default_dimensions.x'),
                        self.get_param('obstacles.object_default_dimensions.y'),
                        self.get_param('obstacles.object_default_dimensions.z')
                    )
                )
            )

        self.subscribe('obstacles_in_image', sv2dm.ObstacleArray, obstacle_sub, 1)

        # Field boundary
        field_boundary_publisher = self.publisher('field_boundary_relative', sv3dm.FieldBoundary, 1)

        @catch_camera_info_not_set_error(self.log)
        @catch_tf_timing_error(self.log)
        def field_boundary_sub(msg):
            field_boundary_publisher.publish(
                map_field_boundary(
                    msg,
                    ipm=self.ipm,
                    output_frame=self.get_param('output_frame'),
                    logger=self.log
                )
            )

        self.subscribe('field_boundary_in_image', sv2dm.FieldBoundary, field_boundary_sub, 1)

        # Markings
        markings_publisher = self.publisher('markings_relative', sv3dm.MarkingArray, 1)

        @catch_camera_info_not_set_error(self.log)
        @catch_tf_timing_error(self.log)
        def markings_sub(msg):
            markings_publisher.publish(
                map_marking_array(
                    msg,
                    ipm=self.ipm,
                    output_frame=self.get_param('output_frame'),
                    logger=self.log
                )
            )

        self.subscribe('markings_in_image', sv2dm.MarkingArray, markings_sub, 1)


def main():
    node = SoccerIPM()
    try:
        node.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
