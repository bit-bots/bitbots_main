from typing import Optional

from bitbots_msgs.msg import RobotControlState
from bitbots_rl_motion.handlers import Handler

WALKABLE_STATES = (
    RobotControlState.CONTROLLABLE,
    RobotControlState.WALKING,
)

KICKABLE_STATES = (
    RobotControlState.CONTROLLABLE,
    RobotControlState.KICKING,
)

# States during which the getup (standup) policy should produce motor goals.
GETUP_STATES = (RobotControlState.GETTING_UP,)


class RobotStateHandler(Handler):
    def __init__(self, node):
        self._node = node
        self._robot_state: Optional[int] = None
        self._node.create_subscription(RobotControlState, "robot_state", self._callback, 1)

    def _callback(self, msg: RobotControlState):
        self._robot_state = msg.state

    def has_data(self):
        return self._robot_state is not None

    def get_state(self) -> Optional[int]:
        """The last received ``RobotControlState.state``, or None if none yet."""
        return self._robot_state

    def is_walkable(self):
        return self._robot_state in WALKABLE_STATES

    def is_kickable(self):
        return self._robot_state in KICKABLE_STATES

    def is_getup(self):
        return self._robot_state in GETUP_STATES
