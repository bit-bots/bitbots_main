from typing import Optional

import numpy as np
from geometry_msgs.msg import Twist

from bitbots_rl_motion.handlers import Handler


class CommandHandler(Handler):
    """Velocity command handler reading a ``geometry_msgs/Twist`` from ``cmd_vel``.

    The three walked components are ``linear.x`` (vx), ``linear.y`` (vy) and
    ``angular.z`` (wz). The remaining components (``linear.z``, ``angular.x``,
    ``angular.y``) never encode a velocity here; they are used as an out-of-band
    stand request -- any of them being non-zero means "stand still" (freeze the
    gait, plant the feet). This generalizes the existing stop convention (the
    teleop's ``angular.x = -1`` full-stop) that :meth:`get_stop_signal` reads.

    ``block_until_received`` controls whether this handler gates the control loop
    until a first command arrives. The walking policies want that (they only run
    on a command); the multi-command policy does not, because it may be driven by
    a path/goal/kick alone, so it constructs the handler non-blocking and reads a
    zero twist until a command is sent.
    """

    def __init__(self, node, topic: str = "cmd_vel", block_until_received: bool = True):
        self._node = node
        self._cmd_vel: Optional[Twist] = None
        self._block_until_received = block_until_received
        # Receipt time (node clock) of the last twist that carried a meaningful
        # velocity / stand request, used for the "last command wins" arbitration.
        # A zero twist updates neither, so streaming zeros never claims a mode.
        self._last_velocity_time = None
        self._last_stand_time = None
        self._cmd_vel_sub = self._node.create_subscription(Twist, topic, self._cmd_vel_callback, 10)

    def get_command(self):
        if self._cmd_vel is None:
            assert not self._block_until_received, "cmd_vel not received yet"
            return np.zeros(3, dtype=np.float32)
        return np.array(
            [self._cmd_vel.linear.x, self._cmd_vel.linear.y, self._cmd_vel.angular.z],
            dtype=np.float32,
        )

    def get_command_with_stop(self):
        assert self._cmd_vel is not None
        stop_signal = float(self.get_stop_signal())
        return np.array(
            [self._cmd_vel.linear.x, self._cmd_vel.linear.y, self._cmd_vel.angular.z, stop_signal],
            dtype=np.float32,
        )

    def get_stop_signal(self) -> bool:
        assert self._cmd_vel is not None
        return self._cmd_vel.angular.x != 0.0

    def wants_stand(self) -> bool:
        """True when the twist requests a stand via a non-x/y/yaw component.

        Any non-zero value in ``linear.z``, ``angular.x`` or ``angular.y`` asks
        the robot to stand still instead of walking.
        """
        if self._cmd_vel is None:
            return False
        return (
            self._cmd_vel.linear.z != 0.0
            or self._cmd_vel.angular.x != 0.0
            or self._cmd_vel.angular.y != 0.0
        )

    def has_velocity_command(self) -> bool:
        """True when a velocity command has been received that is not a stand request.

        A zero twist (vx = vy = wz = 0) with no stand component still counts: in the
        multi-command policy a zero velocity command means "walk in place", which is
        a distinct behavior from standing. Standing is selected only by the stand
        components (linear.z, angular.x, angular.y) -- see :meth:`wants_stand`.
        """
        return self._cmd_vel is not None and not self.wants_stand()

    def last_velocity_time(self):
        """Node-clock time of the last non-zero velocity twist, or None."""
        return self._last_velocity_time

    def last_stand_time(self):
        """Node-clock time of the last stand-requesting twist, or None."""
        return self._last_stand_time

    def has_data(self):
        return self._cmd_vel is not None or not self._block_until_received

    def _cmd_vel_callback(self, msg):
        self._cmd_vel = msg
        now = self._node.get_clock().now()
        # Each twist is either a stand request or a (possibly zero) velocity
        # command; a zero velocity command is "walk in place", not standing.
        if self.wants_stand():
            self._last_stand_time = now
        else:
            self._last_velocity_time = now
