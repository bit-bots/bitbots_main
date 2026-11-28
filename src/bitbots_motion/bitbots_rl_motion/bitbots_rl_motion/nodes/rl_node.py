import os
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

import numpy as np
import onnxruntime as rt

from bitbots_core import Node, param
from bitbots_core.paths import find_package
from bitbots_rl_motion.handlers import Handler
from bitbots_rl_motion.handlers.phase import PhaseHandler
from bitbots_rl_motion.handlers.previous_action import PreviousActionHandler


@dataclass
class PhaseParams:
    control_dt: float = param(0.0, "Period of the control loop (s)", min=0.0, read_only=True)
    gait_frequency: float = param(0.0, "Gait frequency (Hz)", min=0.0, read_only=True)
    use_phase: bool = param(False, "Whether the policy observes a gait phase", read_only=True)
    initial_phase: list[float] = param([0.0, np.pi], "Initial gait phase", read_only=True)


@dataclass
class JointParams:
    ordered_relevant_joint_names: list[str] = param([""], "Joints in the order of the policy", read_only=True)
    walkready_state: list[float] = param([0.0], "Default joint positions of the policy", read_only=True)
    action_scales: list[float] = param([], "Action scale per joint (empty: 0.5 for every joint)", read_only=True)
    kp: list[float] = param([], "Position gain per joint (empty: 55 for every joint)", read_only=True)
    kd: list[float] = param([], "Damping gain per joint (empty: 0.6 for every joint)", read_only=True)
    # Per-joint sign to convert between the robot's joint convention and the
    # policy's joint convention. Applied to joint pos/vel on read and to the
    # joint target on write. Default +1 (no flip) keeps existing nodes unchanged.
    joint_signs: list[float] = param([], "Sign per joint (empty: +1 for every joint)", read_only=True)
    # Joints that are observed but excluded from the published JointCommand
    # (left to other controllers, e.g. the head behavior). Default [""]
    # matches no joint, so nothing is excluded.
    uncontrolled_joint_names: list[str] = param([""], "Observed joints that are not commanded", read_only=True)


@dataclass
class RLParams:
    model: str = param("", "ONNX model file in the models directory", read_only=True)
    providers: list[str] = param(["CPUExecutionProvider"], "ONNX runtime execution providers", read_only=True)
    phase: PhaseParams = field(default_factory=PhaseParams)
    joints: JointParams = field(default_factory=JointParams)


class RLNode(Node, ABC):
    """Node to control the wolfgang humanoid."""

    def __init__(
        self,
        node_name: str,
        params: type[RLParams] = RLParams,
        mode: Literal["threaded", "single"] = "single",
    ):
        # The single threaded mode matches the events executor the nodes used before
        super().__init__(f"{node_name}", mode=mode)

        self.config = self.params(params).value
        # Fallback values if parameters don't exist in config file (one per joint)
        joints = self.config.joints
        n = len(joints.ordered_relevant_joint_names)
        joints.action_scales = joints.action_scales or [0.5] * n
        joints.kp = joints.kp or [55.0] * n
        joints.kd = joints.kd or [0.6] * n
        joints.joint_signs = joints.joint_signs or [1.0] * n

        model = self.config.model
        self.log.info(f"Loaded model: {model}")

        # Phase is optional - if phase shouldn't be used, than self._phase.get_phase() will return None
        self._phase = PhaseHandler(self)
        self._previous_action = PreviousActionHandler(self)

        # Tracks whether the policy was running on the previous step so that the
        # transition from inactive -> active can be detected and the observation
        # state (re)initialized exactly once per activation.
        self._policy_active = False

    def _timer_callback(self):
        # Check whether all subscribers received at least one message

        sensors_ready, missing_handler = self._all_sensors_ready()
        if not sensors_ready:
            self.log.warning(
                f"Waiting for all sensors to be available. Following handler hasn't got the needed information: {missing_handler}",
                throttle_duration_sec=10.0,
            )
            return

        # Only run the policy while it is in an allowed (active) state. When it is
        # not active nothing is observed, inferred or published; the next
        # activation starts from a clean observation state.
        if not self.allowed_states():
            self._policy_active = False
            return

        # First step of a (re)activation: let the node initialize its observation
        # state (e.g. fill/clear history buffers) before any inference runs, so
        # the history does not start saturated with stale pre-activation data.
        if not self._policy_active:
            self.initialize_observation()
            self._policy_active = True

        # TODO consider IMU mounting offset

        if self._phase.check_phase_set():
            self._phase.set_obs_phase(
                np.array(
                    [np.cos(self._phase.get_phase()), np.sin(self._phase.get_phase())],
                    dtype=np.float32,
                ).flatten()
            )

        observation = self.obs()

        # Guard against non-finite observations. A single NaN/inf would be fed
        # through the network and, via the previous-action term, poison the
        # feedback loop for every following step. Skip without updating
        # previous_action and report where it is so the source can be found.
        if not np.all(np.isfinite(observation)):
            bad = np.where(~np.isfinite(observation))[0]
            self.log.error(
                f"Non-finite observation: {bad.size} value(s), first indices {bad[:8].tolist()}. Skipping inference.",
                throttle_duration_sec=2.0,
            )
            return

        # Run the ONNX model
        onnx_input = {self._onnx_input_name[0]: observation.reshape(1, -1)}
        onnx_pred = self._onnx_session.run(self._onnx_output_name, onnx_input)[0][0]

        # Guard against a non-finite action: do not feed it back into the
        # observation history and do not publish it. Reset the previous action
        # so the loop can recover instead of staying poisoned.
        if not np.all(np.isfinite(onnx_pred)):
            self.log.error(
                "Network produced a non-finite action; skipping publish and resetting previous action.",
                throttle_duration_sec=2.0,
            )
            self._previous_action.set_previous_action(np.zeros_like(onnx_pred))
            return

        self._previous_action.set_previous_action(onnx_pred)
        self.publisher(onnx_pred)
        self._phase_update_hook()

    @abstractmethod
    def _phase_update_hook(self) -> None:
        pass

    @abstractmethod
    def initialize_observation(self):
        """Reset/seed the observation state at the start of each activation.

        Called once on every inactive -> active transition, before the first
        inference of that activation. Stateful nodes (e.g. ones with observation
        history buffers) must clear their state here so the history is rebuilt
        from fresh sensor data instead of stale pre-activation values. Stateless
        nodes can implement this as a no-op.
        """
        pass

    def _all_sensors_ready(self) -> tuple[bool, str]:
        for handler in self._handlers:
            if not handler.has_data():
                return False, type(handler).__name__

        return True, "No missing handler"

    def load_model(self, model) -> None:
        path_to_model = os.path.join(find_package("bitbots_rl_motion"), "models", model)

        self._onnx_model_path = Path(path_to_model)
        self.log.warning(f"Loading ONNX model from {self._onnx_model_path}")
        # Load the ONNX model
        # The thread pool workers of ONNX Runtime busy wait for the next run by default. The policies run only at the
        # control rate and take a fraction of a millisecond, so the spinning would occupy cores for nothing.
        options = rt.SessionOptions()
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        options.add_session_config_entry("session.inter_op.allow_spinning", "0")
        self._onnx_session = rt.InferenceSession(self._onnx_model_path, options, providers=self.config.providers)

        self._onnx_input_name = [inp.name for inp in self._onnx_session.get_inputs()]
        self._onnx_output_name = [out.name for out in self._onnx_session.get_outputs()]

        self._handlers = []

        for _, value in self.__dict__.items():
            if isinstance(value, Handler):
                self._handlers.append(value)

        self._timer = self.timer(self.config.phase.control_dt, self._timer_callback)

    @abstractmethod
    def publisher(self, action: np.ndarray) -> None:
        pass

    @abstractmethod
    def obs(self) -> np.ndarray:
        pass

    @abstractmethod
    def allowed_states(self) -> bool:
        pass


def create_main(input_node):
    def main():
        node = input_node()
        node.spin()

    return main
