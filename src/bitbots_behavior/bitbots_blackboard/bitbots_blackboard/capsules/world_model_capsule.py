import math
from typing import Optional

import numpy as np
import tf2_ros as tf2
from bitbots_utils.utils import get_parameters_from_other_node
from geometry_msgs.msg import (
    Pose,
    PoseStamped,
    PoseWithCovarianceStamped,
    TransformStamped,
)
from rclpy.clock import ClockType
from rclpy.time import Time
from ros2_numpy import msgify, numpify
from soccer_vision_3d_msgs.msg import Robot, RobotArray
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_geometry_msgs import Point, PointStamped
from tf_transformations import euler_from_quaternion

from bitbots_blackboard.capsules import AbstractBlackboardCapsule, cached_capsule_function


class WorldModelTFError(Exception): ...


class WorldModelPositionTFError(WorldModelTFError): ...


class WorldModelCapsule(AbstractBlackboardCapsule):
    """Provides information about the world model."""

    def __init__(self, node, blackboard):
        super().__init__(node, blackboard)

        # Init Parameters
        # Get global parameters
        parameters = get_parameters_from_other_node(
            self._node,
            "/parameter_blackboard",
            [
                "field.goal.width",
                "field.markings.penalty_area.size.x",
                "field.size.x",
                "field.size.y",
            ],
        )
        self.goal_width: float = parameters["field.goal.width"]
        self.penalty_area_size_x: float = parameters["field.markings.penalty_area.size.x"]
        self.field_length: float = parameters["field.size.x"]
        self.field_width: float = parameters["field.size.y"]

        # Define the frames
        self.base_footprint_frame: str = self._node.get_parameter("base_footprint_frame").value
        self.map_frame: str = self._node.get_parameter("map_frame").value

        # Get body parameters
        self.ball_max_covariance = self._node.get_parameter("ball_max_covariance").value
        self.ball_message_timeout: float = self._node.get_parameter("ball_message_timeout").value
        self.map_margin: float = self._node.get_parameter("map_margin").value

        # Ball state
        # The ball in the map frame and its covariance. Both are None until the ball filter provided a usable estimate.
        self._ball: Optional[PointStamped] = None
        self._ball_covariance: Optional[np.ndarray] = None
        # Time at which we received the last usable estimate from the ball filter
        self._ball_update_time: Optional[Time] = None

        # Distance to other robots
        # upfield is towards the opponent goal, downfield is towards our own goal
        self.closest_robot_upfield_dist: float = 10000.0
        self.closest_robot_downfield_dist: float = 10000.0

        # Publisher for visualization in RViZ
        self.debug_publisher_used_ball = self._node.create_publisher(PointStamped, "debug/behavior/used_ball", 1)
        self.debug_publisher_which_ball = self._node.create_publisher(Header, "debug/behavior/which_ball_is_used", 1)

        # Services
        self.reset_ball_filter = self._node.create_client(Trigger, "ball_filter_reset")

    ############
    ### Ball ###
    ############

    @cached_capsule_function
    def ball_seen_self(self) -> bool:
        """Returns true if we are reasonably sure that we have seen the ball"""
        if self._ball_covariance is None or self._ball_update_time is None:
            self._node.get_logger().warn(
                "Waiting for the first usable ball filter message, the ball position is unknown",
                throttle_duration_sec=5.0,
            )
            return False
        # The filter publishes continuously, even if the ball is not visible.
        # If it stops, the covariance does not grow anymore and we would trust the last estimate forever.
        age = (self._node.get_clock().now() - self._ball_update_time).nanoseconds / 1e9
        if age > self.ball_message_timeout:
            self._node.get_logger().error(
                f"No usable ball filter message for {age:.1f}s, treating the ball as not seen. Is the filter running?",
                throttle_duration_sec=5.0,
            )
            return False
        return all(np.diag(self._ball_covariance) < self.ball_max_covariance)

    @cached_capsule_function
    def ball_has_been_seen(self) -> bool:
        """Returns true if we or a teammate are reasonably sure that we have seen the ball"""
        return self.ball_seen_self() or self._blackboard.team_data.teammate_ball_is_valid()

    def is_ball_position_known(self) -> bool:
        """
        Returns true if there is any ball position, even if it is uncertain or outdated.
        This is implied by `ball_has_been_seen`. Everything that runs without checking that the ball has been seen
        needs to check this before accessing the ball position.
        """
        return self.get_best_ball_point_stamped() is not None

    def get_ball_position_xy(self) -> tuple[float, float]:
        """
        Return the ball saved in the map frame, meaning the absolute position of the ball on the field.
        The ball position needs to be known, see `is_ball_position_known`.
        """
        ball = self.get_best_ball_point_stamped()
        assert ball is not None, "Ball position was requested, but no ball is known yet"
        return ball.point.x, ball.point.y

    @cached_capsule_function
    def get_best_ball_point_stamped(self) -> Optional[PointStamped]:
        """
        Returns the best ball, either our own ball if we have seen it
        or from teammate if the robot itself has lost it and teamcomm is available.
        Returns None if neither we nor a teammate ever had a ball estimate.
        """
        # Get balls
        own_ball = self._ball
        teammate_ball = self._blackboard.team_data.get_teammate_ball()

        # If the robot has lost the ball and the teammate has seen it, use the teammate's ball
        if not self.ball_seen_self() and teammate_ball is not None and teammate_ball.header.frame_id == self.map_frame:
            self.debug_publisher_used_ball.publish(teammate_ball)
            self.debug_publisher_which_ball.publish(Header(stamp=teammate_ball.header.stamp, frame_id="teammate_ball"))
            return teammate_ball

        if own_ball is None:
            return None

        # Otherwise, use the own ball even if it is bad
        if not self.ball_seen_self():
            self._node.get_logger().warn("Using own ball even though it is bad, as no teammate ball is available")
        self.debug_publisher_used_ball.publish(own_ball)
        self.debug_publisher_which_ball.publish(Header(stamp=own_ball.header.stamp, frame_id="own_ball_map"))
        return own_ball

    @cached_capsule_function
    def get_ball_position_uv(self) -> tuple[float, float]:
        """
        Returns the ball position relative to the robot in the base_footprint frame.
        U and V are returned, where positive U is forward, positive V is to the left.
        The ball position needs to be known, see `is_ball_position_known`.
        """
        ball = self.get_best_ball_point_stamped()
        assert ball is not None, "Ball position was requested, but no ball is known yet"
        assert ball.header.frame_id == self.map_frame, "Ball needs to be in the map frame"
        our_pose = self.get_current_position_transform()
        assert our_pose.header.frame_id == self.map_frame, "Our pose needs to be in the map frame"
        # Construct the homogeneous transformation matrix for the ball position
        ball_transform = np.eye(4)
        ball_transform[0, 3] = ball.point.x
        ball_transform[1, 3] = ball.point.y
        # Get the homogeneous transformation matrix for the robot's current position
        our_pose_transform = numpify(our_pose.transform)
        # Calculate the relative position of the ball to the robot
        relative_transform = np.linalg.inv(our_pose_transform) @ ball_transform
        return relative_transform[0, 3], relative_transform[1, 3]

    def get_ball_distance(self) -> float:
        """
        Returns the distance to the ball in meters.
        """
        u, v = self.get_ball_position_uv()
        return math.hypot(u, v)

    def get_ball_angle(self) -> float:
        """
        Returns the angle to the ball in radians.
        0 is straight ahead, positive is to the left, negative is to the right.
        """
        u, v = self.get_ball_position_uv()
        return math.atan2(v, u)

    def ball_filtered_callback(self, msg: PoseWithCovarianceStamped):
        """
        Handles incoming ball messages
        """

        # Save ball
        ball = PointStamped(
            header=Header(
                # Set timestamps to zero to get the newest transform when this is transformed later
                stamp=Time(clock_type=ClockType.ROS_TIME).to_msg(),
                frame_id=msg.header.frame_id,
            ),
            point=msg.pose.pose.position,
        )

        # transform ball to map frame if it is not already in the map frame
        try:
            ball = self._blackboard.tf_buffer.transform(ball, self.map_frame)
        except (tf2.ConnectivityException, tf2.LookupException, tf2.ExtrapolationException) as e:
            self._node.get_logger().warn(str(e))
            return
        self._ball = ball

        # Save covariance (only x and y parts)
        self._ball_covariance = msg.pose.covariance.reshape((6, 6))[:2, :2]
        self._ball_update_time = self._node.get_clock().now()

    def forget_ball(self) -> None:
        """
        Forget that we saw a ball
        """
        self.reset_ball_filter.call_async(Trigger.Request())

    ########
    # Goal #
    ########

    def get_map_based_opp_goal_center_uv(self) -> tuple[float, float]:
        x, y = self.get_map_based_opp_goal_center_xy()
        return self.get_uv_from_xy(x, y)

    def get_map_based_opp_goal_center_xy(self) -> tuple[float, float]:
        return self.field_length / 2, 0.0

    def get_map_based_own_goal_center_uv(self) -> tuple[float, float]:
        x, y = self.get_map_based_own_goal_center_xy()
        return self.get_uv_from_xy(x, y)

    def get_map_based_own_goal_center_xy(self) -> tuple[float, float]:
        return -self.field_length / 2, 0.0

    def get_map_based_opp_goal_angle_from_ball(self) -> float:
        ball_x, ball_y = self.get_ball_position_xy()
        goal_x, goal_y = self.get_map_based_opp_goal_center_xy()
        return math.atan2(goal_y - ball_y, goal_x - ball_x)

    def get_map_based_opp_goal_distance(self) -> float:
        x, y = self.get_map_based_opp_goal_center_xy()
        return self.get_distance_to_xy(x, y)

    def get_map_based_opp_goal_angle(self) -> float:
        x, y = self.get_map_based_opp_goal_center_uv()
        return math.atan2(y, x)

    def get_map_based_opp_goal_left_post_uv(self) -> tuple[float, float]:
        x, y = self.get_map_based_opp_goal_center_xy()
        return self.get_uv_from_xy(x, y - self.goal_width / 2)

    def get_map_based_opp_goal_right_post_uv(self) -> tuple[float, float]:
        x, y = self.get_map_based_opp_goal_center_xy()
        return self.get_uv_from_xy(x, y + self.goal_width / 2)

    ########
    # Pose #
    ########

    @cached_capsule_function
    def get_current_position(self) -> tuple[float, float, float]:
        """
        Returns the current position on the field as determined by the localization.
        0,0,0 is the center of the field looking in the direction of the opponent goal.
        :returns x,y,theta:
        """
        transform = self.get_current_position_transform()
        theta = euler_from_quaternion(numpify(transform.transform.rotation))[2]
        return transform.transform.translation.x, transform.transform.translation.y, theta

    @cached_capsule_function
    def get_current_position_pose_stamped(self) -> PoseStamped:
        """
        Returns the current position as determined by the localization as a PoseStamped
        """
        transform = self.get_current_position_transform()
        return PoseStamped(
            header=transform.header,
            pose=Pose(
                position=msgify(Point, numpify(transform.transform.translation)),
                orientation=transform.transform.rotation,
            ),
        )

    @cached_capsule_function
    def get_current_position_transform(self) -> TransformStamped:
        """
        Returns the current position as determined by the localization as a TransformStamped
        """
        try:
            return self._blackboard.tf_buffer.lookup_transform(
                self.map_frame, self.base_footprint_frame, Time(clock_type=ClockType.ROS_TIME)
            )
        except (tf2.LookupException, tf2.ConnectivityException, tf2.ExtrapolationException) as e:
            self._node.get_logger().warn(str(e))
            raise WorldModelPositionTFError("Could not get current position transform") from e

    ################
    # Other Robots #
    ################

    def robot_callback(self, msg: RobotArray) -> None:
        """
        Callback with new robot detections
        """
        self.closest_robot_upfield_dist = 10000.0
        self.closest_robot_downfield_dist = 10000.0
        # Iterate over all robots
        robot: Robot
        for robot in msg.robots:
            dist_to_robot = float(
                np.linalg.norm(
                    np.array(
                        [
                            self.get_current_position()[0],
                            self.get_current_position()[1],
                        ]
                    )
                    - np.array([robot.bb.center.position.x, robot.bb.center.position.y])
                )
            )
            if robot.bb.center.position.x > self.get_current_position()[0]:
                if dist_to_robot < self.closest_robot_upfield_dist:
                    self.closest_robot_upfield_dist = dist_to_robot
            else:
                if dist_to_robot < self.closest_robot_downfield_dist:
                    self.closest_robot_downfield_dist = dist_to_robot

    def is_other_robot_close(self, threshold_upfield: float, threshold_downfield: float) -> bool:
        """Returns wether the closest robot is near then the thresholds"""
        return (
            threshold_upfield > self.closest_robot_upfield_dist
            or threshold_downfield > self.closest_robot_downfield_dist
        )

    ##########
    # Common #
    ##########

    def get_uv_from_xy(self, x: float, y: float) -> tuple[float, float]:
        """Transforms a map position in the map frame into a relative position to the robot in the base_footprint frame"""
        current_position = self.get_current_position()
        x2 = x - current_position[0]
        y2 = y - current_position[1]
        theta = current_position[2]
        # Rotate the difference vector from the map frame into the robot frame
        u = math.cos(theta) * x2 + math.sin(theta) * y2
        v = -math.sin(theta) * x2 + math.cos(theta) * y2
        return u, v

    def get_xy_from_uv(self, u: float, v: float) -> tuple[float, float]:
        """Transforms a relative position to the robot in the base_footprint frame into an absolute position in the map frame"""
        pos_x, pos_y, theta = self.get_current_position()
        angle = math.atan2(v, u) + theta
        hypotenuse = math.hypot(u, v)
        return pos_x + math.cos(angle) * hypotenuse, pos_y + math.sin(angle) * hypotenuse

    def get_distance_to_xy(self, x: float, y: float) -> float:
        """Returns distance from robot to given position"""
        u, v = self.get_uv_from_xy(x, y)
        dist = math.hypot(u, v)
        return dist
