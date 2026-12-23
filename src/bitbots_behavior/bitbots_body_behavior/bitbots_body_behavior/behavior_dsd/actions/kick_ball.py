import math

from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_blackboard.capsules.kick_capsule import KickCapsule
from dynamic_stack_decider.abstract_action_element import AbstractActionElement


class AbstractKickAction(AbstractActionElement):
    blackboard: BodyBlackboard

    def on_pop(self):
        # The action is popped when the kick ended, or when the behavior decides to do
        # something else (e.g. the ball is too far away or lost). Then the kick must stop.
        # The ball is not forgotten here, so it can still be tracked and approached again.
        self.blackboard.kick.stop_rl_kick()
        super().on_pop()


class WalkKick(AbstractKickAction):
    target: KickCapsule.WalkKickTargets

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        if "foot" not in parameters.keys():
            raise ValueError("No foot specified for walk kick")
        elif "right" == parameters["foot"]:
            self.target = KickCapsule.WalkKickTargets.RIGHT
        elif "left" == parameters["foot"]:
            self.target = KickCapsule.WalkKickTargets.LEFT
        else:
            raise ValueError(f"Invalid foot specified for walk kick: {parameters['foot']}")

    def perform(self, reevaluate=False):
        self.blackboard.kick.walk_kick(self.target)
        self.pop()


# Currently kicking in no specific direction
class RLKick(AbstractKickAction):
    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self._direction_deg_map = parameters.get("direction_deg_map", 0.0)
        self._strength = parameters.get("strength", 2.0)
        self._start_time = None

    def perform(self, reevaluate=False):
        # transform map to robot relative
        if self._start_time is None:
            self._start_time = self.blackboard.node.get_clock().now()
            self.blackboard.kick.start_rl_kick(self._direction_deg_map, self._strength)

        if not self.blackboard.kick.is_currently_kicking:
            self.pop()


class RLKickTowardsGoal(AbstractKickAction):
    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self._strength = parameters.get("strength", 2.0)
        self._start_time = None

    def perform(self, reevaluate=False):
        _, _, kick_dir_rad_in_map, _ = self.blackboard.pathfinding.get_map_goal(
            distance=0.5, side_offset=0.0, goal_offset=self.blackboard.config["rl_kick"]["goal_kick_dir_inset"]
        )
        kick_dir_deg_in_map = math.degrees(kick_dir_rad_in_map)
        # transform map to robot relative
        if self._start_time is None:
            self._start_time = self.blackboard.node.get_clock().now()
            self.blackboard.kick.start_rl_kick(kick_dir_deg_in_map, self._strength)

        if not self.blackboard.kick.is_currently_kicking:
            self.pop()


class RLPlayPass(AbstractKickAction):
    """Pass to the positioning capsule's receiver using the RL kick interface."""

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self._strength_distance_factor = float(self.blackboard.config["rl_kick"]["strength_distance_factor"])
        self._started = False

    def perform(self, reevaluate=False):
        if not self._started:
            if not self.blackboard.world_model.ball_has_been_seen():
                self.blackboard.node.get_logger().warn(
                    "Waiting for a valid ball position to pass", throttle_duration_sec=2.0
                )
                return
            goal = self.blackboard.positioning.get_pass_goal()
            if goal is None:
                return
            ball_x, ball_y = self.blackboard.world_model.get_ball_position_xy()
            if not all(math.isfinite(value) for value in (*goal, ball_x, ball_y)):
                self.blackboard.node.get_logger().error(
                    "Cannot pass: invalid ball or target position", throttle_duration_sec=2.0
                )
                return
            dx, dy = goal[0] - ball_x, goal[1] - ball_y
            distance = math.hypot(dx, dy)
            if distance <= 1e-6:
                self.blackboard.node.get_logger().warn(
                    "Cannot pass: target coincides with ball", throttle_duration_sec=2.0
                )
                return

            # Constant rolling deceleration gives speed squared proportional to distance.
            strength = math.sqrt(self._strength_distance_factor * distance)
            direction_deg_map = math.degrees(math.atan2(dy, dx))
            self._started = self.blackboard.kick.start_rl_kick(direction_deg_map, strength)
            return

        if not self.blackboard.kick.is_currently_kicking:
            self.pop()


class RLKickAngleRobot(AbstractKickAction):
    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self._strength = parameters.get("strength", 2.0)
        self.angle_deg_robot = parameters.get("angle_deg_robot", 0.0)
        self._start_time = None

    def perform(self, reevaluate=False):
        # transform robot to map relative
        _, _, robot_facing = self.blackboard.world_model.get_current_position()
        angle_deg_map = math.degrees(robot_facing) + self.angle_deg_robot
        if self._start_time is None:
            self._start_time = self.blackboard.node.get_clock().now()
            self.blackboard.kick.start_rl_kick(angle_deg_map, self._strength)

        if not self.blackboard.kick.is_currently_kicking:
            self.pop()
