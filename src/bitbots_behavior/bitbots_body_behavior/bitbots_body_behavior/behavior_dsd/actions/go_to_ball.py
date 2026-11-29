from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_blackboard.capsules.pathfinding_capsule import BallGoalType
from bitbots_core.msgs.foxglove import Color, Pose, SceneEntity, SceneUpdate, SpherePrimitive, Vector3
from dynamic_stack_decider.abstract_action_element import AbstractActionElement


class GoToBall(AbstractActionElement):
    blackboard: BodyBlackboard

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)

        if "target" not in parameters.keys():
            self.blackboard.node.log.error(
                'The parameter "target" could not be used to decide whether map information is accessible'
            )
        else:
            self.target = BallGoalType(parameters["target"])

        self.blocking = parameters.get("blocking", True)
        self.distance = parameters.get("distance", self.blackboard.config["ball_approach_dist"])
        # Offset so we kick the ball with one foot instead of the center between the feet
        self.side_offset = parameters.get("side_offset", 0.00)

    def perform(self, reevaluate=False):
        pose_msg = self.blackboard.pathfinding.get_ball_goal(self.target, self.distance, self.side_offset)
        self.blackboard.pathfinding.publish(pose_msg)

        if self.target != BallGoalType.RL_KICK:
            # White sphere at the approach point (replaces the RViz marker with id 1)
            approach_marker = SceneEntity(
                timestamp=self.blackboard.node.now().to_timestamp(),
                frame_id=self.blackboard.world_model.base_footprint_frame,
                id="1",
                spheres=[
                    SpherePrimitive(
                        pose=Pose(position=Vector3(x=self.distance, y=self.side_offset)),
                        size=Vector3(x=0.2, y=0.2, z=0.2),
                        color=Color(r=1.0, g=1.0, b=1.0, a=1.0),
                    )
                ],
            )
            self.blackboard.pathfinding.approach_marker_pub.publish(SceneUpdate(entities=[approach_marker]))

        if not self.blocking:
            self.pop()
