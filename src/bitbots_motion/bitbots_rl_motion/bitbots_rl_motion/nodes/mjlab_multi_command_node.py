import csv
import math
import os
from datetime import datetime

import numpy as np
import onnxruntime as rt
import rclpy
from ament_index_python import get_package_share_directory
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Empty

from bitbots_msgs.msg import JointCommand
from bitbots_rl_motion.handlers.command_handler import CommandHandler
from bitbots_rl_motion.handlers.footstep_handler import FootstepHandler
from bitbots_rl_motion.handlers.goal_pose_handler import GoalPoseHandler
from bitbots_rl_motion.handlers.gravity_handler import GravityHandler
from bitbots_rl_motion.handlers.gyro_handler import GyroHandler
from bitbots_rl_motion.handlers.joint_handler import JointHandler
from bitbots_rl_motion.handlers.multi_kick_handler import MultiKickHandler
from bitbots_rl_motion.handlers.path_handler import PathHandler
from bitbots_rl_motion.handlers.robot_state_handler import RobotStateHandler
from bitbots_rl_motion.nodes.rl_node import RLNode

# Command types, in the observation order of the trained MultiCommand (the one-hot
# prefix and the concatenated command tail follow this order). Each block is
# zeroed unless it is the active type; the stand type carries no block of its own.
VELOCITY, PATH, FOOTSTEP, GOAL_POSE, KICK, STAND = range(6)
NUM_COMMAND_TYPES = 6
COMMAND_TYPE_NAMES = ("velocity", "path", "footstep", "goal_pose", "kick", "stand")

# Per-block widths of the command tail (stand contributes nothing).
VELOCITY_DIM = 3
PATH_DIM = 18  # 8 path points (x, y) + goal orientation (cos, sin)
FOOTSTEP_DIM = 32  # 4 footsteps x 8
GOAL_POSE_DIM = 4
KICK_DIM = 3  # [cos(dir_err), sin(dir_err), strength]
# Sensed ball state [ball_x, ball_y, ball_vx, ball_vy] (base frame). Its own
# observation term after the command, zeroed off the kick command.
BALL_DIM = 4


class MjLabMultiCommandNode(RLNode):
    """Runtime for the mjlab Pi Plus multi-command policy.

    One policy driven by any of six command types -- velocity, path, footstep,
    goal pose, kick or stand -- selected by a one-hot prefix in the command
    observation. This node arbitrates which type is active from the ROS inputs,
    fills that type's command block (zeroing the others), and runs the shared
    20-DoF (arms + legs) policy.

    Command wiring:
      * velocity : ``cmd_vel`` twist (vx, vy, wz), same as the walk policies.
      * stand    : a ``cmd_vel`` twist with a non-zero value in a component that
        is not x, y or yaw (i.e. ``linear.z``, ``angular.x`` or ``angular.y``)
        requests a stand -- the gait freezes and the feet plant.
      * path     : a ``nav_msgs/Path`` on ``path``, same as the path policy.
      * goal pose: the path-planning goal pose (``geometry_msgs/PoseStamped``) on
        its own ``goal_pose`` topic.
      * footstep : a ``nav_msgs/Path`` of footstep targets on ``footstep_plan``.
      * kick     : the ``rl_kick`` action, same interface as the kick policy.

    Arbitration is "last command wins": among the sources that currently hold a
    live command, the one whose command arrived most recently is active. When no
    command is engaged the policy stands still -- standing is its default behavior,
    so it runs whenever the robot is controllable.

    The command handlers never gate the control loop: rather than waiting for each
    input to arrive, they return good defaults (a zero velocity, an all-zero path,
    ...) so the only things that hold the policy back are the real robot sensors
    (IMU, joints) and the robot being in a controllable state.
    """

    def __init__(self):
        # Configures self._phase, self._previous_action.
        super().__init__(node_name="mjlab_multi_command_node")

        self._control_dt = float(self.get_parameter("phase.control_dt").value)
        self._gait_frequency = float(self.get_parameter("phase.gait_frequency").value)

        # Velocity command clip range, matching the training command sampling
        # ranges. Incoming commands are clamped to these bounds before entering the
        # observation so the policy is never asked for a velocity it never saw.
        vel_x = self.declare_parameter("velocity.lin_vel_x", [-0.5, 0.8]).value
        vel_y = self.declare_parameter("velocity.lin_vel_y", [-0.4, 0.4]).value
        vel_yaw = self.declare_parameter("velocity.ang_vel_z", [-math.pi, math.pi]).value
        self._velocity_low = np.array([vel_x[0], vel_y[0], vel_yaw[0]], dtype=np.float32)
        self._velocity_high = np.array([vel_x[1], vel_y[1], vel_yaw[1]], dtype=np.float32)

        # Same topic as the other walking policies; the HCM arbitrates.
        self._joint_command_pub = self.create_publisher(JointCommand, "walking_motor_goals", 10)

        # Tells the path planner to drop its goal when we switch off path-following
        # (relative topic, so it matches the planner's subscription under any
        # namespace -- "pathfinding/cancel" -> /pathfinding/cancel at the root).
        self._pathfinding_cancel_pub = self.create_publisher(Empty, "pathfinding/cancel", 1)

        # Handlers. The command handlers are non-blocking so the policy can run on
        # any single command type without the others being present.
        self._gyro_handler = GyroHandler(self)
        self._gravity_handler = GravityHandler(self)
        self._joint_handler = JointHandler(self)
        self._robot_state_handler = RobotStateHandler(self)
        self._command_handler = CommandHandler(self, block_until_received=False)
        self._path_handler = PathHandler(self, block_until_received=False)
        self._goal_pose_handler = GoalPoseHandler(self)
        self._footstep_handler = FootstepHandler(self)
        self._kick_handler = MultiKickHandler(self)

        # Free-running, monotonic gait clock in seconds (advanced while active).
        # The gait phase and the footstep step index are both read off it, so the
        # two can never drift apart -- exactly as in training.
        self._gait_time = 0.0

        # Active command type for the current step, decided in allowed_states().
        self._active_type = STAND

        # CSV log of the raw policy output, always written to a timestamped file in
        # the current working directory. Each control step logs the ROS time, the
        # active command type and the network's raw (pre-scaling) action.
        self._action_log_path = f"multi_command_actions_{datetime.now():%Y%m%d_%H%M%S}.csv"
        self._action_log_file = None
        self._action_log_writer = None

        # Per-command specialist models (experiment mode). `enabled` turns it on;
        # each per-type entry is a model filename (under the package's models/ dir)
        # or "" to fall back to the default model for that command type.
        self.declare_parameter("per_command_models.enabled", False)
        for _name in COMMAND_TYPE_NAMES:
            self.declare_parameter(f"per_command_models.{_name}", "")

        # Loading model. This sets self._onnx_session and the input/output names
        # used by the base _timer_callback.
        model = self.get_parameter("model").value
        self.load_model(model)

        # Experiment mode: instead of one policy handling every command type, load a
        # separate specialist model per command type (each still using the full
        # multi-command observation interface, so obs() is unchanged) and switch the
        # active ONNX session by command type at runtime. Types without a dedicated
        # model fall back to the default `model` above. This is only wired up for
        # this node; the other RL nodes are unaffected.
        self._default_session = (self._onnx_session, self._onnx_input_name, self._onnx_output_name)
        self._per_command_models_enabled = bool(self.get_parameter("per_command_models.enabled").value)
        self._command_sessions: dict[int, tuple] = {}
        if self._per_command_models_enabled:
            self._load_per_command_models()

        self._open_action_log()

    # ------------------------------------------------------------------ #
    # raw policy output logging
    # ------------------------------------------------------------------ #
    def _open_action_log(self) -> None:
        try:
            self._action_log_file = open(self._action_log_path, "w", newline="")
        except OSError as e:
            self.get_logger().error(f"Could not open action log '{self._action_log_path}': {e}")
            self._action_log_file = None
            return
        self._action_log_writer = csv.writer(self._action_log_file)
        self._num_action_joints = len(self.get_parameter("joints.ordered_relevant_joint_names").value)
        self._action_log_writer.writerow(
            ["stamp_ns", "command_type", "robot_state", *(f"action_{i}" for i in range(self._num_action_joints))]
        )
        self.get_logger().info(f"Logging raw policy output to {self._action_log_path}")

    def _log_action(self, onnx_pred: np.ndarray | None = None) -> None:
        """Log one row of raw policy output.

        ``onnx_pred`` is None when the policy did not run (e.g. the robot is not
        walkable, such as while fallen); the action columns are then left empty so
        the row still records the command type and robot state at that time.
        """
        if self._action_log_writer is None:
            return
        stamp_ns = self.get_clock().now().nanoseconds
        robot_state = self._robot_state_handler.get_state()
        if onnx_pred is None:
            actions = ["" for _ in range(self._num_action_joints)]
        else:
            actions = [f"{v:.6f}" for v in onnx_pred]
        self._action_log_writer.writerow(
            [
                stamp_ns,
                COMMAND_TYPE_NAMES[self._active_type],
                "" if robot_state is None else robot_state,
                *actions,
            ]
        )
        self._action_log_file.flush()

    def destroy_node(self) -> None:
        if self._action_log_file is not None:
            self._action_log_file.close()
            self._action_log_file = None
        super().destroy_node()

    # ------------------------------------------------------------------ #
    # per-command specialist models (experiment mode)
    # ------------------------------------------------------------------ #
    def _load_session(self, model_file: str) -> tuple:
        """Load one ONNX session and its input/output names for a model file."""
        path_to_model = os.path.join(get_package_share_directory("bitbots_rl_motion"), "models", model_file)
        session = rt.InferenceSession(path_to_model, providers=self.get_parameter("providers").value)
        input_names = [inp.name for inp in session.get_inputs()]
        output_names = [out.name for out in session.get_outputs()]
        return session, input_names, output_names

    def _load_per_command_models(self) -> None:
        """Load a specialist session per command type that names a model file."""
        for cmd_type, name in enumerate(COMMAND_TYPE_NAMES):
            model_name = str(self.get_parameter(f"per_command_models.{name}").value)
            model_file = os.path.join(get_package_share_directory("bitbots_rl_motion"), "models", model_name)
            if not os.path.exists(model_file):
                self.get_logger().warning(
                    f"Per-command model for '{name}' not found: {model_file}; using default model."
                )
                continue
            self._command_sessions[cmd_type] = self._load_session(model_file)
            self.get_logger().warning(f"Per-command model for '{name}': {model_file}")
        if not self._command_sessions:
            self.get_logger().warning(
                "per_command_models.enabled is True but no per-type model was given; "
                "using the default model for every command type."
            )

    def _select_session(self) -> None:
        """Point the active ONNX session at the model for the current command type.

        Falls back to the default model for types without a dedicated one.
        """
        if not self._per_command_models_enabled:
            return
        session = self._command_sessions.get(self._active_type, self._default_session)
        self._onnx_session, self._onnx_input_name, self._onnx_output_name = session

    # ------------------------------------------------------------------ #
    # gait clock (read by the footstep handler)
    # ------------------------------------------------------------------ #
    def gait_step(self) -> int:
        """Index of the next footstep touchdown, from the gait clock.

        Two footsteps land per gait period, so this is ``floor(2 * f * t)``.
        """
        return int(math.floor(2.0 * self._gait_frequency * self._gait_time))

    def _gait_phase_obs(self) -> np.ndarray:
        """[sin, cos] of the gait clock, zeroed while the command asks to stand.

        Mirrors the training-time phase term (``observations.phase``): the clock
        runs freely, and the observation is zeroed under the stand command so the
        policy plants its feet instead of marching on the spot.
        """
        if self._active_type == STAND:
            return np.zeros(2, dtype=np.float32)
        theta = 2.0 * np.pi * self._gait_frequency * self._gait_time
        return np.array([np.sin(theta), np.cos(theta)], dtype=np.float32)

    # ------------------------------------------------------------------ #
    # arbitration
    # ------------------------------------------------------------------ #
    def _select_active_type(self):
        """Pick the active command type by which command was received most recently.

        Every command source that currently holds a live command (an active kick,
        a set path/goal/footstep-plan, a non-zero velocity or stand twist) is a
        candidate; the one whose command arrived last wins. This replaces a fixed
        priority order, so switching modes is just a matter of sending a newer
        command of another type. When nothing is live the policy stands -- standing
        is its default behavior, so the runner is never idle while controllable.
        """
        # (last-received time, command type) for every source that is live now.
        candidates = []
        if self._kick_handler.is_kick_active():
            candidates.append((self._kick_handler.last_command_time(), KICK))
        if self._path_handler.has_path():
            candidates.append((self._path_handler.last_command_time(), PATH))
        if self._goal_pose_handler.has_goal():
            candidates.append((self._goal_pose_handler.last_command_time(), GOAL_POSE))
        if self._footstep_handler.has_plan():
            candidates.append((self._footstep_handler.last_command_time(), FOOTSTEP))
        if self._command_handler.wants_stand():
            candidates.append((self._command_handler.last_stand_time(), STAND))
        if self._command_handler.has_velocity_command():
            candidates.append((self._command_handler.last_velocity_time(), VELOCITY))

        candidates = [(t, kind) for t, kind in candidates if t is not None]
        if not candidates:
            return STAND
        # Newest receipt time wins; the type index breaks the (unlikely) exact tie.
        return max(candidates, key=lambda c: (c[0].nanoseconds, c[1]))[1]

    def _command_obs(self) -> np.ndarray:
        one_hot = np.zeros(NUM_COMMAND_TYPES, dtype=np.float32)
        one_hot[self._active_type] = 1.0

        velocity = np.zeros(VELOCITY_DIM, dtype=np.float32)
        path = np.zeros(PATH_DIM, dtype=np.float32)
        footstep = np.zeros(FOOTSTEP_DIM, dtype=np.float32)
        goal_pose = np.zeros(GOAL_POSE_DIM, dtype=np.float32)
        kick = np.zeros(KICK_DIM, dtype=np.float32)

        if self._active_type == VELOCITY:
            velocity = np.clip(self._command_handler.get_command(), self._velocity_low, self._velocity_high)
        elif self._active_type == PATH:
            path = self._path_handler.get_command()
        elif self._active_type == FOOTSTEP:
            self._footstep_handler.update(self.gait_step())
            footstep = self._footstep_handler.get_command()
        elif self._active_type == GOAL_POSE:
            goal_pose = self._goal_pose_handler.get_command()
        elif self._active_type == KICK:
            kick = self._kick_handler.get_command()
        # STAND contributes only the one-hot.

        return np.hstack([one_hot, velocity, path, footstep, goal_pose, kick]).astype(np.float32)

    def _ball_obs(self) -> np.ndarray:
        """Sensed ball state, its own term after the command; zeroed off kick."""
        if self._active_type == KICK:
            return self._kick_handler.get_ball_state()
        return np.zeros(BALL_DIM, dtype=np.float32)

    # ------------------------------------------------------------------ #
    # RLNode hooks
    # ------------------------------------------------------------------ #
    def obs(self) -> np.ndarray:
        observation = np.hstack(
            [
                self._gyro_handler.get_gyro(),
                self._gravity_handler.get_gravity(),
                self._joint_handler.get_angle_data(),
                self._joint_handler.get_velocity_data(),
                self._previous_action.get_previous_action(),
                self._gait_phase_obs(),
                self._command_obs(),
                self._ball_obs(),
            ]
        ).astype(np.float32)
        return observation

    def publisher(self, onnx_pred: np.ndarray) -> None:
        joint_command = self._joint_handler.get_joint_commands(onnx_pred)
        self._joint_command_pub.publish(joint_command)
        self._log_action(onnx_pred)

    def allowed_states(self) -> bool:
        # The command handlers never gate the loop -- they return good defaults
        # (see their has_data) so the policy runs on the real sensors alone and
        # falls back to standing when nothing is commanded. Only the robot being
        # controllable actually gates it.
        if not self._robot_state_handler.is_walkable():
            # The policy does not run in this state (e.g. fallen), so no action is
            # produced -- still log the robot state so those periods are visible.
            self._log_action(None)
            return False
        new_active = self._select_active_type()
        # Leaving path-following for any other command: tell the planner to drop
        # its goal and forget the local path, so a stale path is not resumed once
        # the other command ends.
        if self._active_type == PATH and new_active != PATH:
            self._cancel_pathfinding()
        self._active_type = new_active
        # In experiment mode, run the specialist model for this command type.
        self._select_session()
        return True

    def _cancel_pathfinding(self) -> None:
        self._pathfinding_cancel_pub.publish(Empty())
        self._path_handler.cancel()
        self.get_logger().info("Another command activated; cancelling path planning.")

    def _phase_update_hook(self) -> None:
        # The gait clock keeps advancing under every command type; only the phase
        # observation is zeroed under the stand command, exactly as in training.
        self._gait_time += self._control_dt

    def initialize_observation(self) -> None:
        # Restart the gait clock, as an episode does in training, and start the
        # previous-action feedback term from zero.
        self._gait_time = 0.0
        self._previous_action.set_previous_action(np.zeros_like(self._previous_action.get_previous_action()))


def main():
    rclpy.init()

    node = MjLabMultiCommandNode()

    # MultiThreadedExecutor so the kick action's timed execute callback (its own
    # reentrant callback group) runs concurrently with the control timer.
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
