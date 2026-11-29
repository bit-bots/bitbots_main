"""General helpers of the former bitbots_utils.utils (the ROS parameter helpers are replaced by bitbots_core:
``node.blackboard.get_many``, ``node.params``, ``node.get_param``)."""

from beartype import BeartypeConf, BeartypeStrategy, beartype

# Create a new @nobeartype decorator disabling type-checking.
nobeartype = beartype(conf=BeartypeConf(strategy=BeartypeStrategy.O0))


class RobotNotConfiguredError(Exception):
    """Exception raised when the robot is not configured properly."""

    def __init__(self, message):
        self.message = message
        super().__init__(message)
