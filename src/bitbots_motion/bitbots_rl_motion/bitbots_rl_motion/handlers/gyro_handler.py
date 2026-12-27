from typing import Optional

import numpy as np
from sensor_msgs.msg import Imu

from bitbots_rl_motion.handlers import Handler, subscribe_imu


class GyroHandler(Handler):
    def __init__(self, node):
        self._node = node

        self._imu_data: Optional[Imu] = None

        self._imu_sub = subscribe_imu(self._node, self._imu_callback)

    # Callables
    def _imu_callback(self, msg):
        self._imu_data = msg

    def has_data(self):
        return self._imu_data is not None

    def get_gyro(self):
        assert self._imu_data is not None
        gyro = np.array(
            [
                self._imu_data.angular_velocity.x,
                self._imu_data.angular_velocity.y,
                self._imu_data.angular_velocity.z,
            ],
            dtype=np.float32,
        )

        return gyro
