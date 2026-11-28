import numpy as np
from bitbots_core.msgs.bitbots_msgs import JointCommand

from bitbots_core import Node
from bitbots_rl_motion.handlers.gravity_handler import GravityHandler
from bitbots_rl_motion.handlers.gyro_handler import GyroHandler
from bitbots_rl_motion.handlers.joint_handler import JointHandler
from bitbots_rl_motion.handlers.robot_state_handler import RobotStateHandler
from bitbots_rl_motion.nodes.rl_node import RLNode, create_main


class MjLabGetupNode(RLNode):
    """Runtime for the mjlab Pi Plus getup (standup) policy.

    The policy is driven whenever the HCM reports the GETTING_UP robot state.
    """

    def __init__(self):
        # Configures self._phase, self._previous_action.
        super().__init__(node_name="mjlab_getup_node")

        # Dedicated topic so getup goals never collide with walking_motor_goals.
        self._joint_command_pub = Node.publisher(self, "getup_motor_goals", JointCommand, 10)

        # Handlers (no command/ball handler: the getup policy has no command input).
        self._gyro_handler = GyroHandler(self)
        self._gravity_handler = GravityHandler(self)
        self._joint_handler = JointHandler(self)
        self._robot_state_handler = RobotStateHandler(self)

        # Loading model.
        model = self.config.model
        self.load_model(model)

    def obs(self) -> np.ndarray:
        observation = np.hstack(
            [
                self._gyro_handler.get_gyro(),
                self._gravity_handler.get_gravity(),
                self._joint_handler.get_angle_data(),
                self._joint_handler.get_velocity_data(),
                self._previous_action.get_previous_action(),
            ]
        ).astype(np.float32)

        return observation

    def publisher(self, onnx_pred: np.ndarray):
        # This is a hack to prevent the robot from shutting itself down right at the start of the getup policy.
        # The policy still works fine if we clip the actions as it is just a short peak load.
        onnx_pred = np.clip(onnx_pred, -1.9, 1.9)
        # The getup policy uses a relative-to-current action space
        # (mjlab RelativeJointPositionAction): target = current_pos + action * scale.
        joint_command = self._joint_handler.get_joint_commands(onnx_pred, relative_to_current=True)

        # We got dangerously close to a self collision in the hip and to be safe we clip the pitch angles.
        # The policy is able to work around this limitation
        def clipping(name, pos):
            if "hip_pitch" in name:
                return np.clip(pos, -1.5, 1.5)
            else:
                return pos

        joint_command.positions = [
            clipping(name, pos) for name, pos in zip(joint_command.joint_names, joint_command.positions)
        ]

        self._joint_command_pub.publish(joint_command)

    # states in which the policy executes
    def allowed_states(self) -> bool:
        return self._robot_state_handler.is_getup()

    # getup uses no gait phase
    def _phase_update_hook(self):
        pass

    def initialize_observation(self):
        # No observation history; just start the previous-action feedback term
        # from zero on each (re)activation.
        self._previous_action.set_previous_action(np.zeros_like(self._previous_action.get_previous_action()))


main = create_main(MjLabGetupNode)


if __name__ == "__main__":
    main()
