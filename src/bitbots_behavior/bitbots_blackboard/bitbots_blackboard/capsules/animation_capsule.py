from bitbots_blackboard.capsules import AbstractBlackboardCapsule
from bitbots_core.msgs.bitbots_msgs import LookAt, PlayAnimation


class AnimationCapsule(AbstractBlackboardCapsule):
    """Communicates with the animation action server to play animations."""

    def __init__(self, node, blackboard):
        super().__init__(node, blackboard)
        self.active = False

        # Config
        self.grab_ball_animation: str = self._node.get_param("Animations.Throw_in.grabBall")
        self.throw_animation: str = self._node.get_param("Animations.Throw_in.throw")
        self.goalie_arms_animation: str = self._node.get_param("Animations.Goalie.goalieArms")
        self.goalie_falling_right_animation: str = self._node.get_param("Animations.Goalie.fallRight")
        self.goalie_falling_left_animation: str = self._node.get_param("Animations.Goalie.fallLeft")
        self.goalie_falling_center_animation: str = self._node.get_param("Animations.Goalie.fallCenter")
        self.cheering_animation: str = self._node.get_param("Animations.Misc.cheering")

        self.animation_client = self._node.action_client("animation", PlayAnimation)

        self.lookat_action_client = self._node.action_client("look_at_goal", LookAt)

    def play_animation(self, animation: str, from_hcm: bool) -> bool:
        """
        plays the animation "ani" and sets the flag "BusyAnimation"

        :param animation: Name of the animation which shall be played
        :param from_hcm: Marks the action call as a call from the hcm
        :returns: True if the animation was successfully dispatched
        """
        if self.active:
            return False

        if animation is None or animation == "":
            self._node.log.warning("Tried to play an animation with an empty name!")
            return False

        if not self.animation_client.wait_for_server(10.0):
            self._node.log.error(
                "Animation Action Server not running! Motion can not work without animation action server."
            )
            return False

        goal = PlayAnimation.Goal()
        goal.animation = animation
        goal.hcm = from_hcm  # the animation is from the hcm
        self.animation_client.send_goal_async(goal).add_done_callback(
            lambda future: future.result().get_result_async().add_done_callback(lambda _: self.__done_cb())
        )

        self.active = True

        return True

    def __done_cb(self) -> None:
        self.active = False

    def is_busy(self) -> bool:
        """Checks if an animation is currently played"""
        return self.active
