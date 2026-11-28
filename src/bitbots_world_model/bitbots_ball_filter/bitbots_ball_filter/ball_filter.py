#! /usr/bin/env python3

import numpy as np
from bitbots_core.geometry import msgify, numpify
from bitbots_core.msgs.foxglove import CameraCalibration
from bitbots_core.msgs.geometry_msgs import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped
from bitbots_core.msgs.soccer_vision_3d_msgs import Ball, BallArray
from bitbots_core.msgs.std_msgs import Header
from bitbots_core.msgs.std_srvs import Trigger

from bitbots_ball_filter.parameters import Params
from bitbots_core import LookupError as TransformException
from bitbots_core import Node


class BallFilter:
    ball_state_position: np.ndarray
    ball_state_covariance: np.ndarray
    config: Params

    def __init__(self, node: Node) -> None:
        """
        creates filter and subscribes to messages which are needed
        """
        self.node = node
        self.logger = node.log
        self.tf_buffer = node.tf
        # Parameters (also reconfigurable at runtime)
        self.param_listener = node.params(Params)
        self.params_changed = False
        self.param_listener.on_change(self._on_params_changed)

        # Initialize parameters
        self.update_params()
        self.logger.info(f"Using frame '{self.config.filter.frame}' for ball filtering")
        self.camera_info: CameraCalibration | None = None

        # Initialize state
        self.reset_ball()

        # publishes positions of ball
        self.ball_pose_publisher = node.publisher(
            self.config.ros.ball_position_publish_topic, PoseWithCovarianceStamped, 1
        )

        # setup subscriber
        node.subscribe(self.config.ros.ball_subscribe_topic, BallArray, self.ball_callback, 2)
        node.subscribe(self.config.ros.camera_info_subscribe_topic, CameraCalibration, self.camera_info_callback, 1)

        node.service(self.config.ros.ball_filter_reset_service_name, Trigger, self.reset_filter_cb)

        node.timer(self.filter_time_step, self.filter_step)

    def _on_params_changed(self, _config: Params) -> None:
        self.params_changed = True

    def reset_ball(self) -> None:
        self.ball_state_position = np.zeros(3)
        self.ball_state_covariance = np.eye(3) * 1000

    def reset_filter_cb(self, _: Trigger.Request) -> Trigger.Response:
        self.logger.info("Resetting bitbots ball filter...")
        self.reset_ball()
        response = Trigger.Response()
        response.success = True
        return response

    def camera_info_callback(self, msg: CameraCalibration):
        """Updates the camera intrinsics"""
        self.camera_info = msg

    def ball_callback(self, msg: BallArray) -> None:
        """handles incoming ball detections form a frame captured by the camera"""

        # Keep track if we have updated the measurement
        # We might not have a measurement if the ball is not visible
        # We also filter out balls that are too far away from the filter's estimate
        ball_measurement_updated: bool = False

        # Do filtering, transform, ... if we have a ball
        if msg.balls:  # Balls exist in the frame
            # Ignore balls that are too far away (false positives)
            # The ignore distance is calculated using the filter's covariance and a factor
            # This way false positives are ignored if we already have a good estimate
            ignore_threshold_x, ignore_threshold_y, _ = (
                np.diag(self.ball_state_covariance) * self.config.filter.tracking.ignore_measurement_threshold
            )

            # Filter out balls that are too far away from the filter's estimate
            filtered_balls: list[
                tuple[Ball, PointStamped, float]
            ] = []  # Store, original ball in base_footprint frame, transformed ball in filter frame , distance to filter estimate
            ball: Ball
            for ball in msg.balls:
                # Bring ball detection into the frame of the filter and decouple the ball from the robots movement
                ball_transform = self._get_transform(msg.header, ball.center)
                # This checks if the ball can be transformed to the filter frame
                if ball_transform:
                    # Check if the ball is close enough to the filter's estimate
                    diff = numpify(ball_transform.point) - self.ball_state_position
                    if abs(diff[0]) < ignore_threshold_x and abs(diff[1]) < ignore_threshold_y:
                        # Store the ball relative to the robot, the ball in the filter frame and the distance to the filter estimate
                        filtered_balls.append((ball, ball_transform, float(np.linalg.norm(diff))))

            # Select the ball with closest distance to the filter estimate
            ball_msg, ball_measurement_map, _ = min(filtered_balls, key=lambda x: x[2], default=(None, None, 0))
            # Only update the measurement if we have a ball that is close enough to the filter's estimate
            if ball_measurement_map is not None and ball_msg is not None:
                # Estimate the covariance of the measurement
                # Calculate the distance from the robot to the ball
                distance = np.linalg.norm(numpify(ball_msg.center))
                # Calculate the covariance of the measurement based on the distance and the filter's configuration
                covariance = np.eye(3) * (
                    self.config.filter.covariance.measurement_uncertainty
                    + (distance**2) * self.config.filter.covariance.distance_factor
                )
                covariance[2, 2] = 0.0  # Ignore z-axis

                # Store the ball measurement
                self.ball_state_position = numpify(ball_measurement_map.point)
                self.ball_state_covariance = covariance
                ball_measurement_updated = True

        # If we did not get a ball measurement, we can check if we should have seen the ball
        # And increase the covariance if we did not see the ball
        # Due to vision issues with very close balls we don't do this for close balls  # TODO Remove with 558
        if not ball_measurement_updated and self.is_estimate_in_fov(msg.header):
            self.ball_state_covariance *= np.eye(3) * self.config.filter.covariance.negative_observation.value

    def _get_transform(
        self, header: Header, point: Point, frame: str | None = None, timeout: float = 0.3
    ) -> PointStamped | None:
        """
        Transforms a point to the filter frame
        """

        if frame is None:
            frame = self.config.filter.frame

        point_stamped = PointStamped()
        point_stamped.header = header
        point_stamped.point = point

        try:
            return self.tf_buffer.transform(point_stamped, frame, timeout=timeout)
        except TransformException as e:
            self.logger.warning(str(e))
            return None

    def update_params(self) -> None:
        """
        Updates parameters from dynamic reconfigure
        """
        self.config = self.param_listener.value
        self.filter_time_step = 1.0 / self.config.filter.rate

    def is_estimate_in_fov(self, header: Header) -> bool:
        """
        Calculates if a ball should be currently visible
        """
        # Check if we got a camera info to do this stuff
        if self.camera_info is None:
            self.logger.info("No camera info received. Not checking if the ball is currently visible.")
            return False

        # Build a pose
        ball_pose = PoseStamped()
        ball_pose.header.frame_id = self.config.filter.frame
        ball_pose.header.stamp = header.stamp
        ball_pose.pose.position = msgify(Point, self.ball_state_position)

        # Transform to camera frame
        try:
            ball_in_camera_optical_frame = self.tf_buffer.transform(ball_pose, self.camera_info.frame_id, timeout=0.5)
        except TransformException as e:
            self.logger.warning(str(e))
            return False

        # Check if the ball is in front of the camera
        if ball_in_camera_optical_frame.pose.position.z < 0:
            return False

        # Quick math to get the pixel
        p = numpify(ball_in_camera_optical_frame.pose.position)
        k = np.reshape(list(self.camera_info.K), (3, 3))
        pixel = np.matmul(k, p)
        pixel = pixel * (1 / pixel[2])

        # Make sure that the transformed pixel is on the sensor and not too close to the border
        border_fraction = self.config.filter.covariance.negative_observation.ignore_border
        border_px = np.array([self.camera_info.width, self.camera_info.height]) / 2 * border_fraction
        in_fov_horizontal = bool(border_px[0] < pixel[0] <= self.camera_info.width - border_px[0])
        in_fov_vertical = bool(border_px[1] < pixel[1] <= self.camera_info.height - border_px[1])
        return in_fov_horizontal and in_fov_vertical

    def filter_step(self) -> None:
        """
        When ball has been assigned a value and filter has been initialized:
        State will be updated according to filter.
        If filter has not been initialized, then that will be done first.

        If there is no data for ball, a prediction will still be made and published
        Process noise is taken into account
        """
        # check whether parameters have changed
        if self.params_changed:
            self.params_changed = False
            self.update_params()

        # Increase covariance
        self.ball_state_covariance[:2, :2] += np.eye(2) * self.config.filter.covariance.process_noise

        # Build message
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header = Header(
            stamp=self.node.now().to_msg(),
            frame_id=self.config.filter.frame,
        )
        pose_msg.pose.pose.position = msgify(Point, self.ball_state_position)
        covariance = np.zeros((6, 6))
        covariance[:3, :3] = self.ball_state_covariance
        pose_msg.pose.covariance = covariance.flatten().tolist()
        pose_msg.pose.pose.orientation.w = 1.0
        self.ball_pose_publisher.publish(pose_msg)


def main() -> None:
    # The original ran all callbacks on one events executor
    node = Node("ball_filter", mode="single")
    BallFilter(node)
    try:
        node.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
