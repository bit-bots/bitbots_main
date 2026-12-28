from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from rclpy.time import Time

DEFAULT_HISTORY_LENGTH = 10


class GroundTruthPairer:
    """Pairs the observer pose with the poses of all robots from the same simulation step.

    Both arrive on separate topics. The observer's own entry in the pose array can only be
    identified by its position if both were sampled at the same time, because a moving robot
    has already left its previous position one step later.
    """

    def __init__(self, history_length: int = DEFAULT_HISTORY_LENGTH) -> None:
        self._history_length = history_length
        self._observers: dict[int, PoseStamped] = {}
        self._robots: dict[int, PoseArray] = {}

    @property
    def history_length(self) -> int:
        """Maximum number of unmatched stamps buffered per topic."""
        return self._history_length

    @property
    def stalled(self) -> bool:
        """Whether messages keep arriving without finding a counterpart with the same stamp."""
        return max(len(self._observers), len(self._robots)) >= self._history_length

    def add_observer(self, msg: PoseStamped) -> tuple[PoseStamped, list[Pose]] | None:
        """Add an observer pose and return the pair for its stamp if it is complete."""
        return self._add(self._observers, msg)

    def add_robots(self, msg: PoseArray) -> tuple[PoseStamped, list[Pose]] | None:
        """Add the poses of all robots and return the pair for its stamp if it is complete."""
        return self._add(self._robots, msg)

    def _add(self, pending: dict, msg: PoseStamped | PoseArray) -> tuple[PoseStamped, list[Pose]] | None:
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        # Remove an existing entry first, so that the insertion order stays the arrival order
        pending.pop(stamp, None)
        pending[stamp] = msg
        if stamp not in self._observers or stamp not in self._robots:
            if len(pending) > self._history_length:
                del pending[next(iter(pending))]
            return None

        pair = self._observers[stamp], list(self._robots[stamp].poses)
        # Drop the pair and everything that arrived before it
        for queue in (self._observers, self._robots):
            for key in list(queue):
                del queue[key]
                if key == stamp:
                    break
        return pair
