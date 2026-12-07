from bitbots_blackboard.body_blackboard import BodyBlackboard
from dynamic_stack_decider.abstract_decision_element import AbstractDecisionElement


class KickOffOver(AbstractDecisionElement):
    """
    Decides whether we may play the ball after a whistle signalled the opponent's kick-off.

    It is meant for the time after the whistle while the game controller still reports SET.
    The kick-off counts as over once the ball has left the center.
    The result latches, so that a ball that is lost or rolls back to the center does not freeze the robot again.
    """

    blackboard: BodyBlackboard

    def __init__(self, blackboard, dsd, parameters):
        super().__init__(blackboard, dsd, parameters)
        self.kickoff_min_ball_movement = self.blackboard.config["kickoff_min_ball_movement"]
        self.kick_off_over = False

    def perform(self, reevaluate=False):
        if self.kick_off_over:
            return "YES"

        if not self.blackboard.world_model.ball_has_been_seen():
            self.publish_debug_data("Reason", "Opp has kick off, ball position unknown")
            return "NO"

        ball_x, ball_y = self.blackboard.world_model.get_ball_position_xy()
        if abs(ball_x) > self.kickoff_min_ball_movement or abs(ball_y) > self.kickoff_min_ball_movement:
            self.publish_debug_data("Reason", "Opp kick off ball moved")
            self.kick_off_over = True
            return "YES"

        self.publish_debug_data("Reason", "Opp has kick off")
        return "NO"

    def get_reevaluate(self):
        return True
