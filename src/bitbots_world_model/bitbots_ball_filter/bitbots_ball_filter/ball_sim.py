#! /usr/bin/env python3
import numpy as np
from bitbots_core.msgs.geometry_msgs import PoseWithCovarianceStamped
from bitbots_core.msgs.soccer_vision_3d_msgs import Ball, BallArray

from bitbots_core import Node


class SimBall:
    def __init__(self, node: Node):
        self.node = node
        self.logger = node.log
        self.logger.info("Created ball_sim_node")

        # Simulation timings
        self.pub_frequency = 20
        self.dt = 1.0 / self.pub_frequency

        # Max ball movements
        self.max_velocity = np.array([2, 2])  # m/s
        self.max_acceleration = np.array([0.8, 0.8])  # m/s/s
        self.max_error = np.array([1, 1])

        # Initialize velocity and position
        self.velocity = np.zeros(2)
        self.position = np.zeros(2)

        # Create publishers and timer
        self.pub_pos_viz = node.publisher("position", PoseWithCovarianceStamped, 1)
        self.pub_pos_err_viz = node.publisher("position_err", PoseWithCovarianceStamped, 1)
        self.pub_pos_err = node.publisher("balls_relative", BallArray, 1)
        self.timer = node.timer(self.dt, self.step)

    def step(self):
        # Step the ball
        self.velocity = np.clip(
            self.velocity + self.gen_acceleration() * self.dt, -self.max_velocity, self.max_velocity
        )
        self.position += self.velocity * self.dt
        p_err = self.position + self.gen_error()

        # Publish results
        self.pub_pos_viz.publish(self.gen_pose_cov_stamped_msg(self.position[0], self.position[1]))
        self.pub_pos_err_viz.publish(self.gen_pose_cov_stamped_msg(p_err[0], p_err[1]))
        self.pub_pos_err.publish(self.gen_ball_array_msg(p_err[0], p_err[1]))

    def gen_error(self):
        return np.multiply(np.random.rand(2) * 2 - 1, self.max_error)

    def gen_acceleration(self):
        return np.clip(np.random.randn(2), -self.max_acceleration, self.max_acceleration)

    def gen_pose_cov_stamped_msg(self, x, y):
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.node.now().to_msg()
        pose_msg.header.frame_id = "odom"
        pose_msg.pose.pose.position.x = float(x)
        pose_msg.pose.pose.position.y = float(y)
        pose_msg.pose.pose.orientation.w = 1.0
        return pose_msg

    def gen_ball_array_msg(self, x, y):
        ball_msg = Ball()
        ball_msg.center.x = float(x)
        ball_msg.center.y = float(y)
        ball_msg.confidence.confidence = 0.9

        ball_array_msg = BallArray()
        ball_array_msg.header.stamp = self.node.now().to_msg()
        ball_array_msg.header.frame_id = "odom"
        ball_array_msg.balls.append(ball_msg)
        return ball_array_msg


def main():
    node = Node("ball_sim_node", mode="single")
    SimBall(node)

    try:
        node.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
