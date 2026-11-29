from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_core.msgs.bitbots_msgs import Strategy
from dynamic_stack_decider.abstract_action_element import AbstractActionElement


class ChangeAction(AbstractActionElement):
    """
    Changes the action communicated to the other robots.
    This action determines the behavior of the robot on a very high level
    and should not be confused with the DSD actions.
    """

    blackboard: BodyBlackboard

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self.blackboard = blackboard

        self.action = parameters.get("action", None)
        self.actions = {
            "undefined": Strategy.ACTION_UNDEFINED,
            "positioning": Strategy.ACTION_POSITIONING,
            "going_to_ball": Strategy.ACTION_GOING_TO_BALL,
            "kicking": Strategy.ACTION_KICKING,
            "searching": Strategy.ACTION_SEARCHING,
            "localizing": Strategy.ACTION_LOCALIZING,
            "trying_to_score": Strategy.ACTION_TRYING_TO_SCORE,
            "waiting": Strategy.ACTION_WAITING,
            "passive": Strategy.ACTION_PASSIVE,
        }

    def perform(self, reevaluate=False):
        self.blackboard.team_data.set_action(self.actions[self.action])
        self.pop()
