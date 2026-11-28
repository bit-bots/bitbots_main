from dataclasses import dataclass, field

import numpy as np

from bitbots_core import Node, param
from bitbots_core.msgs.bitbots_msgs import JointCommand
from bitbots_rl_motion.handlers.gravity_handler import GravityHandler
from bitbots_rl_motion.handlers.gyro_handler import GyroHandler
from bitbots_rl_motion.handlers.joint_handler import JointHandler
from bitbots_rl_motion.handlers.robot_state_handler import RobotStateHandler
from bitbots_rl_motion.handlers.soccer_command_handler import SoccerCommandHandler
from bitbots_rl_motion.history_buffer import HistoryBuffer
from bitbots_rl_motion.nodes.rl_node import RLNode, RLParams


@dataclass
class ObsParams:
    ang_vel_scale: float = param(0.25, "Scale of the angular velocity observation", read_only=True)
    joint_vel_scale: float = param(0.05, "Scale of the joint velocity observation", read_only=True)
    history_length: int = param(8, "Length of the observation history", min=1, read_only=True)


@dataclass
class CommandParams:
    kick_timeout: float = param(2.0, "Default duration of a kick (s) if the goal does not give one", min=0.0)
    warm_start_duration: float = param(0.3, "Duration of the warm start command before a kick (s)", min=0.0)
    post_kick_command_duration: float = param(0.5, "Duration of the command after a kick (s)", min=0.0)
    post_stabilization_stop_duration: float = param(0.2, "Duration of the stop command after a kick (s)", min=0.0)
    pub_period: int = param(5, "Control steps between ball history updates", min=1, read_only=True)
    history_samples: int = param(10, "Length of the command and ball histories", min=1, read_only=True)
    warm_start_command: list[float] = param([0.2, 0.0, 0.0], "Velocity command during the warm start")
    post_kick_command: list[float] = param([0.4, 0.0, 0.0], "Velocity command after the kick")


@dataclass
class KickParams(RLParams):
    obs: ObsParams = field(default_factory=ObsParams)
    command: CommandParams = field(default_factory=CommandParams)
    odom_frame: str = param("odom", "Frame in which the kick direction is anchored", read_only=True)
    base_footprint_frame: str = param("base_footprint", "Robot frame on the ground", read_only=True)


class KickBallNode(RLNode):
    def __init__(self):
        # Configuring self._phase, self._previous_action
        # The kick action runs while the control loop keeps running (formerly a multi threaded executor)
        super().__init__(node_name="kick_ball_node", params=KickParams, mode="threaded")

        self._ang_vel_scale = self.config.obs.ang_vel_scale
        self._joint_vel_scale = self.config.obs.joint_vel_scale
        history_length = self.config.obs.history_length

        # joint mutex handled by HCM
        self._joint_command_pub = Node.publisher(self, "kick_motor_goals", JointCommand, 10)

        self._gyro_handler = GyroHandler(self)
        self._gravity_handler = GravityHandler(self)
        self._joint_handler = JointHandler(self)
        self._robot_state_handler = RobotStateHandler(self)
        self._soccer_command_handler = SoccerCommandHandler(self)

        self._ang_vel_hist = HistoryBuffer(history_length)
        self._gravity_hist = HistoryBuffer(history_length)
        self._joint_pos_hist = HistoryBuffer(history_length)
        self._joint_vel_hist = HistoryBuffer(history_length)
        self._action_hist = HistoryBuffer(history_length)

        # loading model
        model = self.config.model
        self.load_model(model)

    def obs(self):
        # scaled single-frame terms pushed into their 8-frame histories
        self._ang_vel_hist.append(self._gyro_handler.get_gyro() * self._ang_vel_scale)
        self._gravity_hist.append(self._gravity_handler.get_gravity())
        self._joint_pos_hist.append(self._joint_handler.get_angle_data())
        self._joint_vel_hist.append(self._joint_handler.get_velocity_data() * self._joint_vel_scale)
        # previous action (a_{t-1}); RLNode keeps this up to date after each step
        self._action_hist.append(self._previous_action.get_previous_action())

        # advance the soccer command / ball histories once for this step
        self._soccer_command_handler.update()

        observation = np.hstack(
            [
                self._ang_vel_hist.buffer.flatten(),  # 3 * 8  = 24
                self._gravity_hist.buffer.flatten(),  # 3 * 8  = 24
                self._soccer_command_handler.get_soccer_command_obs(),  # 5 * 10 = 50
                self._joint_pos_hist.buffer.flatten(),  # 22 * 8 = 176
                self._joint_vel_hist.buffer.flatten(),  # 22 * 8 = 176
                self._action_hist.buffer.flatten(),  # 22 * 8 = 176
                self._soccer_command_handler.get_ball_obs(),  # 2 * 10 = 20
            ]
        ).astype(np.float32)
        return observation

    # publisher function
    def publisher(self, onnx_pred):
        joint_command = self._joint_handler.get_joint_commands(onnx_pred)
        self._joint_command_pub.publish(joint_command)

    def allowed_states(self):
        return self._robot_state_handler.is_kickable() and self._soccer_command_handler.is_kick_active()

    def initialize_observation(self):
        # Clear all 8-frame observation histories and the soccer command/ball
        # histories so the first observation after activation re-saturates them
        # with fresh sensor data instead of stale pre-activation frames.
        self._ang_vel_hist.reset()
        self._gravity_hist.reset()
        self._joint_pos_hist.reset()
        self._joint_vel_hist.reset()
        self._action_hist.reset()
        self._soccer_command_handler.reset()
        # Start the previous-action feedback term from zero on (re)activation.
        self._previous_action.set_previous_action(np.zeros_like(self._previous_action.get_previous_action()))

    def _phase_update_hook(self):
        # This policy does not use a gait phase.
        pass


def main():
    node = KickBallNode()
    node.spin()


if __name__ == "__main__":
    main()
