from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_core.msgs.std_msgs import Bool
from dynamic_stack_decider.abstract_action_element import AbstractActionElement


class DeactivateHCM(AbstractActionElement):
    blackboard: BodyBlackboard

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)

    def perform(self, reevaluate=False):
        self.blackboard.misc.hcm_deactivate_pub.publish(Bool(data=True))
        self.pop()
