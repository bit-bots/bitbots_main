import math
from typing import Optional

from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_utils.transforms import quat_from_yaw
from dynamic_stack_decider.abstract_action_element import AbstractActionElement
from geometry_msgs.msg import PoseStamped, Twist


class TurnAround(AbstractActionElement):
    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self.blackboard: BodyBlackboard

        self.orientation_thresh = parameters.get("thresh", 0.5)
        pose = self.blackboard.world_model.get_current_position()

        if pose is None:
            self.pop()
            return
        x, y, theta = pose

        self.theta = theta + math.pi

        self.pose_msg = self.create_pose_msg(self.blackboard.map_frame, x, y, self.theta)

    def create_pose_msg(self, frame, x, y, theta):
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.blackboard.node.get_clock().now().to_msg()
        pose_msg.header.frame_id = frame
        pose_msg.pose.position.x = x
        pose_msg.pose.position.y = y
        pose_msg.pose.orientation = quat_from_yaw(theta)

        return pose_msg

    def perform(self, reevaluate=False):
        pose = self.blackboard.world_model.get_current_position()
        if pose is None:
            self.blackboard.node.get_logger().warn("Current position is unknown, trying again next tick")
            return
        theta = pose[2]

        self.blackboard.pathfinding.publish(self.pose_msg)
        if (self.theta - theta + math.tau) % math.tau < self.orientation_thresh:
            self.pop()


class Turn(AbstractActionElement):
    """
    Turns with up to max speed for a given duration.
    The sign of max speed indicates the direction (positive = left, negative = right).
    """

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self.blackboard: BodyBlackboard
        self.current_rotation_vel = 0.0
        self.max_speed = parameters.get("max_speed", 0.99)

        # Check if the have a duration
        self.duration: Optional[float] = float(parameters["duration"]) if "duration" in parameters else None
        self.start_time = self.blackboard.node.get_clock().now()

    def perform(self, reevaluate=False):
        # Increase the rotation speed if we are not at max speed
        if abs(self.current_rotation_vel) < abs(self.max_speed):
            self.current_rotation_vel += math.copysign(0.05, self.max_speed)

        # Create the cmd_vel message
        cmd_vel = Twist()
        cmd_vel.angular.z = self.current_rotation_vel

        # Cancel the path planning if it is running
        self.blackboard.pathfinding.cancel_goal()

        # Send the rotation speed
        self.blackboard.pathfinding.direct_cmd_vel_pub.publish(cmd_vel)

        if self.duration is not None:
            # Check if the duration is over
            if (self.blackboard.node.get_clock().now() - self.start_time).nanoseconds / 1e9 > self.duration:
                self.pop()


class TurnLastSeenBallSide(Turn):
    """
    Turns to the side where the ball was last seen for a given duration.
    If there never was a ball, it turns in the direction given by the sign of max speed.
    """

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        if self.blackboard.world_model.is_ball_position_known():
            self.max_speed = math.copysign(abs(self.max_speed), self.blackboard.world_model.get_ball_position_uv()[1])
        else:
            self.blackboard.node.get_logger().info("No last ball position to turn to, using the default direction")
