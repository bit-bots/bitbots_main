import numpy as np
from jaxtyping import Float

from bitbots_blackboard.capsules.game_status_capsule import GameStatusCapsule
from bitbots_core import Node, Time
from bitbots_core.geometry import numpify
from bitbots_core.msgs.bitbots_localization import ResetFilter, SetPaused
from bitbots_core.msgs.bitbots_msgs import RobotControlState
from bitbots_core.msgs.builtin_interfaces import Time as TimeMsg
from bitbots_core.msgs.geometry_msgs import PoseWithCovarianceStamped, Quaternion
from bitbots_core.msgs.sensor_msgs import Imu


class LocalizationBlackboard:
    def __init__(self, node: Node):
        self.node = node

        self.initialized = False

        # Get the length of the field
        self.field_length = self.node.blackboard.get_many(["field.size.x"])["field.size.x"]

        # Service clients
        self.reset_filter_proxy = node.client("reset_localization", ResetFilter)
        self.stop_filter_proxy = node.client("pause_localization", SetPaused)

        # The current pose of the robot
        self.robot_pose: PoseWithCovarianceStamped | None = None

        # GameState
        self.gamestate = GameStatusCapsule(node)

        # Robot Control State
        self.robot_control_state: RobotControlState | None = None

        # Was the last robot state one of the get up states?
        self.last_state_get_up = False

        # IMU
        self.accel: Float[np.ndarray, "3"] = np.zeros(3)
        self.imu_orientation = Quaternion(w=1.0)

        # Last time we have detected a whistle
        self.last_timestep_whistle_detected: Time | None = None

    def _callback_pose(self, msg: PoseWithCovarianceStamped):
        self.robot_pose = msg

    def _callback_robot_control_state(self, msg: RobotControlState):
        self.robot_control_state = msg.state

    def _callback_imu(self, msg: Imu):
        self.accel = numpify(msg.linear_acceleration)
        self.imu_orientation = msg.orientation

    def whistle_detection_callback(self, msg: TimeMsg) -> None:
        self.last_timestep_whistle_detected = Time.from_msg(msg)
