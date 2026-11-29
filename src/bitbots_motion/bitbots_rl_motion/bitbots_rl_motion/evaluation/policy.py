"""Policy configuration loading and ONNX inference matching the ROS RL walk nodes."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Literal, cast

import numpy as np
import onnxruntime as rt
import yaml  # type: ignore[import-untyped]
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

PolicyType = Literal["walk_node", "mjlab_walk_node"]
SUPPORTED_POLICY_TYPES: tuple[PolicyType, ...] = ("walk_node", "mjlab_walk_node")
DEFAULT_CONFIG_FILENAME = "playground_walk_model.yaml"


class NonFinitePolicyError(RuntimeError):
    """Raised when an observation or policy output contains NaN or Inf values."""


def _resolve_package_share(package_name: str, fallback_relative: Path | None = None) -> Path:
    try:
        return Path(get_package_share_directory(package_name))
    except PackageNotFoundError as exc:
        if fallback_relative is not None and fallback_relative.is_dir():
            return fallback_relative
        raise FileNotFoundError(
            f"ROS package '{package_name}' not found via ament_index and no fallback directory exists."
        ) from exc


def resolve_default_config_path() -> Path:
    """Resolve the default walk model YAML shipped with bitbots_rl_motion."""
    package_root = Path(__file__).resolve().parents[2]
    share_dir = _resolve_package_share("bitbots_rl_motion", fallback_relative=package_root)
    config_path = share_dir / "configs" / DEFAULT_CONFIG_FILENAME
    if not config_path.is_file():
        raise FileNotFoundError(f"Default walk policy config not found at {config_path}")
    return config_path


@dataclass(frozen=True)
class WalkPolicyConfig:
    """Validated parameters for a walk policy, mirroring RLNode + JointHandler + PhaseHandler."""

    policy_type: PolicyType
    config_path: Path
    model_path: Path
    joint_names: tuple[str, ...]
    uncontrolled_joint_names: tuple[str, ...]
    walkready_state: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    action_scales: np.ndarray
    joint_signs: np.ndarray
    control_dt: float
    use_phase: bool
    gait_frequency: float
    initial_phase: np.ndarray
    providers: tuple[str, ...]

    @property
    def num_joints(self) -> int:
        return len(self.joint_names)

    @property
    def publish_indices(self) -> list[int]:
        uncontrolled = set(self.uncontrolled_joint_names)
        return [i for i, name in enumerate(self.joint_names) if name not in uncontrolled]

    @property
    def published_joint_names(self) -> list[str]:
        return [self.joint_names[i] for i in self.publish_indices]

    @property
    def expected_obs_dim(self) -> int:
        if self.policy_type == "walk_node":
            phase_dim = 2 * len(self.initial_phase) if self.use_phase else 0
            # gyro(3) + gravity(3) + cmd_with_stop(4) + q_rel(N) + zeros(N) + prev_action(N) + phase
            return 3 + 3 + 4 + 3 * self.num_joints + phase_dim
        # mjlab_walk_node: gyro(3) + gravity(3) + q_rel(N) + dq(N) + prev_action(N) + cmd(3)
        return 3 + 3 + 3 * self.num_joints + 3

    @property
    def expected_action_dim(self) -> int:
        return self.num_joints


def _resolve_model_path(model_value: str, config_path: Path, model_override: Path | None) -> Path:
    if model_override is not None:
        resolved = model_override.expanduser().resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"Requested ONNX model override does not exist: {resolved}")
        return resolved

    if not model_value:
        raise ValueError(f"Policy config {config_path} is missing a non-empty 'model' parameter.")

    raw = Path(model_value)
    candidates: list[Path] = []
    if raw.is_absolute():
        candidates.append(raw)
    else:
        package_root = Path(__file__).resolve().parents[2]
        try:
            share_dir = _resolve_package_share("bitbots_rl_motion", fallback_relative=package_root)
            candidates.append(share_dir / "models" / model_value)
        except FileNotFoundError:
            pass
        candidates.append(config_path.resolve().parent.parent / "models" / model_value)
        candidates.append(config_path.resolve().parent / model_value)

    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()

    searched = ", ".join(str(c) for c in candidates)
    raise FileNotFoundError(f"ONNX model '{model_value}' not found. Searched: {searched}")


def _validate_joint_vector(
    name: str, values: list[float] | np.ndarray, expected_len: int, config_path: Path
) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float32)
    if arr.ndim != 1 or arr.shape[0] != expected_len:
        raise ValueError(
            f"Parameter 'joints.{name}' in {config_path} has length {arr.shape[0] if arr.ndim == 1 else arr.shape}, "
            f"expected {expected_len}."
        )
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"Parameter 'joints.{name}' in {config_path} contains non-finite values.")
    return arr


def load_walk_policy_config(
    config_path: Path | None = None,
    model_path: Path | None = None,
    policy_type: PolicyType | None = None,
) -> WalkPolicyConfig:
    """Load and validate a walk policy ROS YAML config file."""
    resolved_config = (config_path or resolve_default_config_path()).expanduser().resolve()
    if not resolved_config.is_file():
        raise FileNotFoundError(f"Walk policy config file not found: {resolved_config}")

    with open(resolved_config, encoding="utf-8") as f:
        raw_yaml = yaml.safe_load(f)

    if not isinstance(raw_yaml, dict) or not raw_yaml:
        raise ValueError(f"Walk policy config {resolved_config} must be a non-empty YAML mapping.")

    if policy_type is None:
        matching_keys = [k for k in SUPPORTED_POLICY_TYPES if k in raw_yaml]
        if len(matching_keys) != 1:
            raise ValueError(
                f"Could not uniquely determine walk policy type in {resolved_config}. "
                f"Found top-level keys {list(raw_yaml.keys())}; expected one of {list(SUPPORTED_POLICY_TYPES)}."
            )
        detected_type: PolicyType = matching_keys[0]
    else:
        if policy_type not in SUPPORTED_POLICY_TYPES:
            raise ValueError(f"Unsupported policy_type '{policy_type}'. Expected one of {SUPPORTED_POLICY_TYPES}.")
        if policy_type not in raw_yaml:
            raise ValueError(
                f"Policy type '{policy_type}' not found as top-level key in {resolved_config}. "
                f"Available keys: {list(raw_yaml.keys())}."
            )
        detected_type = policy_type

    node_section = raw_yaml[detected_type]
    if not isinstance(node_section, dict) or "ros__parameters" not in node_section:
        raise ValueError(f"Missing 'ros__parameters' under '{detected_type}' in {resolved_config}.")

    params = node_section["ros__parameters"]
    joints_cfg = params.get("joints")
    if not isinstance(joints_cfg, dict):
        raise ValueError(f"Missing 'joints' section in {resolved_config}.")

    joint_names_raw = joints_cfg.get("ordered_relevant_joint_names")
    if (
        not isinstance(joint_names_raw, list)
        or not joint_names_raw
        or not all(isinstance(n, str) for n in joint_names_raw)
    ):
        raise ValueError(
            f"'joints.ordered_relevant_joint_names' in {resolved_config} must be a non-empty list of strings."
        )
    joint_names = tuple(joint_names_raw)
    n_joints = len(joint_names)

    uncontrolled_raw = joints_cfg.get("uncontrolled_joint_names", [])
    uncontrolled = tuple(n for n in uncontrolled_raw if isinstance(n, str) and n)

    walkready_state = _validate_joint_vector(
        "walkready_state", joints_cfg["walkready_state"], n_joints, resolved_config
    )
    kp = _validate_joint_vector("kp", joints_cfg.get("kp", [55.0] * n_joints), n_joints, resolved_config)
    kd = _validate_joint_vector("kd", joints_cfg.get("kd", [0.6] * n_joints), n_joints, resolved_config)
    action_scales = _validate_joint_vector(
        "action_scales", joints_cfg.get("action_scales", [0.5] * n_joints), n_joints, resolved_config
    )
    joint_signs = _validate_joint_vector(
        "joint_signs", joints_cfg.get("joint_signs", [1.0] * n_joints), n_joints, resolved_config
    )

    phase_cfg = params.get("phase", {})
    control_dt = float(phase_cfg.get("control_dt", 0.0))
    if control_dt <= 0.0:
        raise ValueError(f"'phase.control_dt' in {resolved_config} must be > 0, got {control_dt}.")

    use_phase = bool(phase_cfg.get("use_phase", False))
    gait_frequency = float(phase_cfg.get("gait_frequency", 0.0))
    initial_phase = np.asarray(phase_cfg.get("initial_phase", [0.0, np.pi]), dtype=np.float32)

    providers_raw = params.get("providers", ["CPUExecutionProvider"])
    providers = tuple(str(p) for p in providers_raw)

    resolved_model = _resolve_model_path(str(params.get("model", "")), resolved_config, model_path)

    return WalkPolicyConfig(
        policy_type=detected_type,
        config_path=resolved_config,
        model_path=resolved_model,
        joint_names=joint_names,
        uncontrolled_joint_names=uncontrolled,
        walkready_state=walkready_state,
        kp=kp,
        kd=kd,
        action_scales=action_scales,
        joint_signs=joint_signs,
        control_dt=control_dt,
        use_phase=use_phase,
        gait_frequency=gait_frequency,
        initial_phase=initial_phase,
        providers=providers,
    )


@dataclass
class WalkPolicyState:
    """Mutable recurrent/phase state of a walk policy, safe to snapshot and restore."""

    previous_action: np.ndarray
    phase: np.ndarray | None

    def copy(self) -> WalkPolicyState:
        return WalkPolicyState(
            previous_action=self.previous_action.copy(),
            phase=None if self.phase is None else self.phase.copy(),
        )


class WalkPolicyRunner:
    """Runs ONNX walk policy inference with the exact observation/action semantics of bitbots_rl_motion."""

    def __init__(self, config: WalkPolicyConfig, intra_op_threads: int = 1):
        self.config = config

        sess_options = rt.SessionOptions()
        if intra_op_threads > 0:
            sess_options.intra_op_num_threads = intra_op_threads
            sess_options.inter_op_num_threads = 1

        self._session = rt.InferenceSession(
            str(config.model_path),
            sess_options=sess_options,
            providers=list(config.providers),
        )
        inputs = self._session.get_inputs()
        outputs = self._session.get_outputs()
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError(
                f"Expected single-input, single-output ONNX model at {config.model_path}, "
                f"got {len(inputs)} inputs and {len(outputs)} outputs."
            )
        self._input_name = inputs[0].name
        self._output_name = outputs[0].name

        in_shape = inputs[0].shape
        out_shape = outputs[0].shape
        if isinstance(in_shape[-1], int) and in_shape[-1] != config.expected_obs_dim:
            raise ValueError(
                f"ONNX model {config.model_path} expects observation dim {in_shape[-1]}, "
                f"but config '{config.policy_type}' produces {config.expected_obs_dim}."
            )
        if isinstance(out_shape[-1], int) and out_shape[-1] != config.expected_action_dim:
            raise ValueError(
                f"ONNX model {config.model_path} outputs action dim {out_shape[-1]}, "
                f"but config defines {config.expected_action_dim} joints."
            )

        self._phase_dt = float(2.0 * np.pi * config.gait_frequency * config.control_dt)
        self._publish_indices = config.publish_indices
        self._state = WalkPolicyState(
            previous_action=np.zeros(config.num_joints, dtype=np.float32),
            phase=config.initial_phase.copy() if config.use_phase else None,
        )

    def reset(self) -> None:
        self._state = WalkPolicyState(
            previous_action=np.zeros(self.config.num_joints, dtype=np.float32),
            phase=self.config.initial_phase.copy() if self.config.use_phase else None,
        )

    def get_state(self) -> WalkPolicyState:
        return self._state.copy()

    def set_state(self, state: WalkPolicyState) -> None:
        self._state = state.copy()

    def build_observation(
        self,
        gyro: np.ndarray,
        gravity: np.ndarray,
        joint_pos: np.ndarray,
        joint_vel: np.ndarray,
        cmd_vel: tuple[float, float, float],
        stop_signal: bool = False,
    ) -> np.ndarray:
        cfg = self.config
        q_rel = np.asarray(joint_pos, dtype=np.float32) * cfg.joint_signs - cfg.walkready_state
        gyro_f32 = np.asarray(gyro, dtype=np.float32)
        grav_f32 = np.asarray(gravity, dtype=np.float32)

        if cfg.policy_type == "walk_node":
            cmd = np.array([cmd_vel[0], cmd_vel[1], cmd_vel[2], float(stop_signal)], dtype=np.float32)
            parts: list[np.ndarray] = [
                gyro_f32,
                grav_f32,
                cmd,
                q_rel,
                np.zeros_like(q_rel),
                self._state.previous_action,
            ]
            if cfg.use_phase:
                assert self._state.phase is not None
                obs_phase = np.array(
                    [np.cos(self._state.phase), np.sin(self._state.phase)],
                    dtype=np.float32,
                ).flatten()
                parts.append(obs_phase)
            return np.hstack(parts).astype(np.float32)

        # mjlab_walk_node
        dq = np.asarray(joint_vel, dtype=np.float32) * cfg.joint_signs
        cmd3 = np.array([cmd_vel[0], cmd_vel[1], cmd_vel[2]], dtype=np.float32)
        return np.hstack(
            [
                gyro_f32,
                grav_f32,
                q_rel,
                dq,
                self._state.previous_action,
                cmd3,
            ]
        ).astype(np.float32)

    def _update_phase(self, stop_signal: bool) -> None:
        if self.config.policy_type != "walk_node" or not self.config.use_phase:
            return
        assert self._state.phase is not None
        phase = self._state.phase
        if stop_signal:
            anchors = [
                np.array([0.0, np.pi], dtype=np.float32),
                np.array([np.pi, 0.0], dtype=np.float32),
            ]
            nearest = min(anchors, key=lambda a: float(np.linalg.norm(phase - a)))
            if float(np.linalg.norm(phase - nearest)) < 0.1:
                self._state.phase = nearest
                return
        phase_tp1 = phase + self._phase_dt
        self._state.phase = cast(np.ndarray, np.fmod(phase_tp1 + np.pi, 2.0 * np.pi) - np.pi).astype(np.float32)

    def step(
        self,
        gyro: np.ndarray,
        gravity: np.ndarray,
        joint_pos: np.ndarray,
        joint_vel: np.ndarray,
        cmd_vel: tuple[float, float, float],
        stop_signal: bool = False,
    ) -> np.ndarray:
        """Run one policy control step and return published target joint positions (in robot joint convention)."""
        obs = self.build_observation(
            gyro=gyro,
            gravity=gravity,
            joint_pos=joint_pos,
            joint_vel=joint_vel,
            cmd_vel=cmd_vel,
            stop_signal=stop_signal,
        )
        if not np.all(np.isfinite(obs)):
            bad = np.where(~np.isfinite(obs))[0]
            raise NonFinitePolicyError(
                f"Non-finite observation ({bad.size} value(s), first indices {bad[:8].tolist()})."
            )

        onnx_out = self._session.run([self._output_name], {self._input_name: obs.reshape(1, -1)})[0][0]
        action = np.asarray(onnx_out, dtype=np.float32)
        if not np.all(np.isfinite(action)):
            raise NonFinitePolicyError("Policy ONNX network produced non-finite actions.")

        self._state.previous_action = action
        self._update_phase(stop_signal=stop_signal)

        cfg = self.config
        full_targets = (action * cfg.action_scales + cfg.walkready_state) * cfg.joint_signs
        return full_targets[self._publish_indices]
