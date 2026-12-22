from abc import ABC, abstractmethod
from collections.abc import Callable

from sensor_msgs.msg import Imu


class Handler(ABC):
    @abstractmethod
    def has_data(self):
        pass


def subscribe_imu(node, callback: Callable[[Imu], None]):
    """Share a single ``imu/data`` subscription across all IMU handlers on ``node``."""
    callbacks: list[Callable[[Imu], None]] | None = getattr(node, "_shared_imu_callbacks", None)
    if callbacks is None:
        callbacks = []
        node._shared_imu_callbacks = callbacks

        def _dispatch(msg: Imu) -> None:
            for cb in callbacks:
                cb(msg)

        node._shared_imu_sub = node.create_subscription(Imu, "imu/data", _dispatch, 1)

    callbacks.append(callback)
    return node._shared_imu_sub
