"""Policy configuration loading and ONNX inference matching the ROS RL kick nodes."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np
import onnxruntime as rt
import yaml  # type: ignore[import-untyped]

from bitbots_rl_motion.evaluation.policy import (
    NonFinitePolicyError,
    _resolve_model_path,
    _resolve_package_share,
    _validate_vector,
)
from bitbots_rl_motion.history_buffer import HistoryBuffer
from bitbots_rl_motion.piplus_amp_utils import (
    ActionLimiter,
    bounded_ball_position,
    kick_frame,
    kick_intensity_from_strength,
    parse_optional_scale,
)

KickPolicyType = Literal["piplus_amp_kick_node", "kick_ball_node"]
SUPPORTED_KICK_POLICY_TYPES: tuple[KickPolicyType, ...] = ("piplus_amp_kick_node", "kick_ball_node")
DEFAULT_KICK_CONFIG_FILENAME = "piplus_amp_kick_model.yaml"


def resolve_default_kick_config_path() -> Path:
    """Resolve the default kick model YAML shipped with bitbots_rl_motion."""
    package_root = Path(__file__).resolve().parents[2]
    share_dir = _resolve_package_share("bitbots_rl_motion", fallback_relative=package_root)
    config_path = share_dir / "configs" / DEFAULT_KICK_CONFIG_FILENAME
    if not config_path.is_file():
        raise FileNotFoundError(f"Default kick policy config not found at {config_path}")
    return config_path


@dataclass(frozen=True)
class AmpKickParams:
    """Additional parameters specific to piplus_amp_kick_node."""

    history_length: int
    anchor_frame: str
    distance_frame: str
    max_kick_distance: float
    position_clip: float
    pos_tanh_scale: float | None
    max_kick_intensity: float
    position_limits_lower: np.ndarray
    position_limits_upper: np.ndarray
    soft_limit_factor: float
    action_limit: float
    ball_timeout: float = 0.5
    ball_max_covariance: float = 2.0


@dataclass(frozen=True)
class KickBallParams:
    """Additional parameters specific to kick_ball_node."""

    ang_vel_scale: float
    joint_vel_scale: float
    history_length: int
    kick_timeout: float
    warm_start_duration: float
    warm_start_command: np.ndarray
    post_kick_command_duration: float
    post_kick_command: np.ndarray
    post_stabilization_stop_duration: float
    pub_period: int
    history_samples: int


@dataclass(frozen=True)
class KickPolicyConfig:
    """Validated parameters for a kick policy, mirroring PiplusAmpKickNode and KickBallNode."""

    policy_type: KickPolicyType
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
    providers: tuple[str, ...]
    amp_kick_params: AmpKickParams | None = None
    kick_ball_params: KickBallParams | None = None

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
        if self.policy_type == "piplus_amp_kick_node":
            assert self.amp_kick_params is not None
            # gyro(3) + gravity(3) + q_rel(N) + dq(N) + last_action(N) + ball_pos(3) + kick_dir(2) + intensity(1)
            frame_dim = 3 + 3 + 3 * self.num_joints + 3 + 2 + 1
            return self.amp_kick_params.history_length * frame_dim
        assert self.kick_ball_params is not None
        h = self.kick_ball_params.history_length
        hs = self.kick_ball_params.history_samples
        # ang_vel(3*h) + gravity(3*h) + soccer_cmd(5*hs) + q_rel(N*h) + dq(N*h) + action(N*h) + ball(2*hs)
        return (3 + 3 + 3 * self.num_joints) * h + (5 + 2) * hs

    @property
    def expected_action_dim(self) -> int:
        return self.num_joints


def _load_amp_kick_params(params: dict, joints_cfg: dict, n_joints: int, config_path: Path) -> AmpKickParams:
    obs_cfg = params.get("obs", {})
    history_length = int(obs_cfg.get("history_length", 4))
    if history_length < 1:
        raise ValueError(f"'obs.history_length' in {config_path} must be >= 1, got {history_length}.")

    ball_cfg = params.get("ball", {})
    anchor_frame = str(ball_cfg.get("anchor_frame", "torso_link"))
    distance_frame = str(ball_cfg.get("distance_frame", "base_footprint"))
    max_kick_distance = float(ball_cfg.get("max_kick_distance", 1.0))
    position_clip = float(ball_cfg.get("position_clip", 10.0))
    pos_tanh_scale = parse_optional_scale(ball_cfg.get("pos_tanh_scale", None))

    cmd_cfg = params.get("command", {})
    max_kick_intensity = float(cmd_cfg.get("max_kick_intensity", 1.0))
    if not (0.0 <= max_kick_intensity <= 1.0):
        raise ValueError(f"'command.max_kick_intensity' in {config_path} must be in [0, 1], got {max_kick_intensity}.")

    limits_lower = _validate_vector(
        "joints.position_limits_lower",
        joints_cfg.get("position_limits_lower", [-1e6] * n_joints),
        n_joints,
        config_path,
    )
    limits_upper = _validate_vector(
        "joints.position_limits_upper",
        joints_cfg.get("position_limits_upper", [1e6] * n_joints),
        n_joints,
        config_path,
    )
    soft_limit_factor = float(joints_cfg.get("soft_limit_factor", 1.0))
    action_limit = float(joints_cfg.get("action_limit", 1e6))
    ball_timeout = float(ball_cfg.get("timeout", 0.5))
    ball_max_covariance = float(ball_cfg.get("max_covariance", 2.0))

    return AmpKickParams(
        history_length=history_length,
        anchor_frame=anchor_frame,
        distance_frame=distance_frame,
        max_kick_distance=max_kick_distance,
        position_clip=position_clip,
        pos_tanh_scale=pos_tanh_scale,
        max_kick_intensity=max_kick_intensity,
        position_limits_lower=limits_lower,
        position_limits_upper=limits_upper,
        soft_limit_factor=soft_limit_factor,
        action_limit=action_limit,
        ball_timeout=ball_timeout,
        ball_max_covariance=ball_max_covariance,
    )


def _load_kick_ball_params(params: dict, config_path: Path) -> KickBallParams:
    obs_cfg = params.get("obs", {})
    ang_vel_scale = float(obs_cfg.get("ang_vel_scale", 0.25))
    joint_vel_scale = float(obs_cfg.get("joint_vel_scale", 0.05))
    history_length = int(obs_cfg.get("history_length", 8))
    if history_length < 1:
        raise ValueError(f"'obs.history_length' in {config_path} must be >= 1, got {history_length}.")

    cmd_cfg = params.get("command", {})
    kick_timeout = float(cmd_cfg.get("kick_timeout", 2.0))
    warm_start_duration = float(cmd_cfg.get("warm_start_duration", 0.3))
    warm_start_command = _validate_vector(
        "command.warm_start_command", cmd_cfg.get("warm_start_command", [0.2, 0.0, 0.0]), 3, config_path
    )
    post_kick_command_duration = float(cmd_cfg.get("post_kick_command_duration", 0.5))
    post_kick_command = _validate_vector(
        "command.post_kick_command", cmd_cfg.get("post_kick_command", [0.4, 0.0, 0.0]), 3, config_path
    )
    post_stabilization_stop_duration = float(cmd_cfg.get("post_stabilization_stop_duration", 0.2))
    pub_period = max(1, int(cmd_cfg.get("pub_period", 5)))
    history_samples = max(1, int(cmd_cfg.get("history_samples", 10)))

    return KickBallParams(
        ang_vel_scale=ang_vel_scale,
        joint_vel_scale=joint_vel_scale,
        history_length=history_length,
        kick_timeout=kick_timeout,
        warm_start_duration=warm_start_duration,
        warm_start_command=warm_start_command,
        post_kick_command_duration=post_kick_command_duration,
        post_kick_command=post_kick_command,
        post_stabilization_stop_duration=post_stabilization_stop_duration,
        pub_period=pub_period,
        history_samples=history_samples,
    )


def load_kick_policy_config(
    config_path: Path | None = None,
    model_path: Path | None = None,
    policy_type: KickPolicyType | None = None,
) -> KickPolicyConfig:
    """Load and validate a kick policy ROS YAML config file."""
    resolved_config = (config_path or resolve_default_kick_config_path()).expanduser().resolve()
    if not resolved_config.is_file():
        raise FileNotFoundError(f"Kick policy config file not found: {resolved_config}")

    with open(resolved_config, encoding="utf-8") as f:
        raw_yaml = yaml.safe_load(f)

    if not isinstance(raw_yaml, dict) or not raw_yaml:
        raise ValueError(f"Kick policy config {resolved_config} must be a non-empty YAML mapping.")

    if policy_type is None:
        matching_keys = [k for k in SUPPORTED_KICK_POLICY_TYPES if k in raw_yaml]
        if len(matching_keys) != 1:
            raise ValueError(
                f"Could not uniquely determine kick policy type in {resolved_config}. "
                f"Found top-level keys {list(raw_yaml.keys())}; expected one of {list(SUPPORTED_KICK_POLICY_TYPES)}."
            )
        detected_type: KickPolicyType = matching_keys[0]
    else:
        if policy_type not in SUPPORTED_KICK_POLICY_TYPES:
            raise ValueError(f"Unsupported kick policy_type '{policy_type}'. Expected {SUPPORTED_KICK_POLICY_TYPES}.")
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

    walkready_state = _validate_vector(
        "joints.walkready_state", joints_cfg["walkready_state"], n_joints, resolved_config
    )
    kp = _validate_vector("joints.kp", joints_cfg.get("kp", [55.0] * n_joints), n_joints, resolved_config)
    kd = _validate_vector("joints.kd", joints_cfg.get("kd", [0.6] * n_joints), n_joints, resolved_config)
    action_scales = _validate_vector(
        "joints.action_scales", joints_cfg.get("action_scales", [0.5] * n_joints), n_joints, resolved_config
    )
    joint_signs = _validate_vector(
        "joints.joint_signs", joints_cfg.get("joint_signs", [1.0] * n_joints), n_joints, resolved_config
    )

    phase_cfg = params.get("phase", {})
    control_dt = float(phase_cfg.get("control_dt", 0.0))
    if control_dt <= 0.0:
        raise ValueError(f"'phase.control_dt' in {resolved_config} must be > 0, got {control_dt}.")

    providers_raw = params.get("providers", ["CPUExecutionProvider"])
    providers = tuple(str(p) for p in providers_raw)

    amp_kick_params = (
        _load_amp_kick_params(params, joints_cfg, n_joints, resolved_config)
        if detected_type == "piplus_amp_kick_node"
        else None
    )
    kick_ball_params = _load_kick_ball_params(params, resolved_config) if detected_type == "kick_ball_node" else None

    resolved_model = _resolve_model_path(str(params.get("model", "")), resolved_config, model_path)

    return KickPolicyConfig(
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
        providers=providers,
        amp_kick_params=amp_kick_params,
        kick_ball_params=kick_ball_params,
    )


class KickPolicyRunner:
    """Runs ONNX kick policy inference matching PiplusAmpKickNode or KickBallNode."""

    def __init__(self, config: KickPolicyConfig, intra_op_threads: int = 1):
        self.config = config

        sess_options = rt.SessionOptions()
        sess_options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        sess_options.add_session_config_entry("session.inter_op.allow_spinning", "0")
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
                f"but config '{config.policy_type}' expects {config.expected_action_dim}."
            )

        self._publish_indices = config.publish_indices
        self._previous_action = np.zeros(config.num_joints, dtype=np.float32)

        # AMP kick specific state.
        self._action_limiter: ActionLimiter | None = None
        self._amp_history: HistoryBuffer | None = None
        if config.policy_type == "piplus_amp_kick_node":
            assert config.amp_kick_params is not None
            amp = config.amp_kick_params
            self._action_limiter = ActionLimiter(
                amp.position_limits_lower.tolist(),
                amp.position_limits_upper.tolist(),
                amp.soft_limit_factor,
                config.walkready_state.tolist(),
                config.action_scales.tolist(),
                amp.action_limit,
            )
            self._amp_history = HistoryBuffer(amp.history_length)

        # KickBallNode specific state.
        self._ang_vel_hist: HistoryBuffer | None = None
        self._gravity_hist: HistoryBuffer | None = None
        self._joint_pos_hist: HistoryBuffer | None = None
        self._joint_vel_hist: HistoryBuffer | None = None
        self._action_hist: HistoryBuffer | None = None
        self._clean_hist: np.ndarray | None = None
        self._soccer_hist: np.ndarray | None = None
        self._pub_counter = 0
        if config.policy_type == "kick_ball_node":
            assert config.kick_ball_params is not None
            hlen = config.kick_ball_params.history_length
            self._ang_vel_hist = HistoryBuffer(hlen)
            self._gravity_hist = HistoryBuffer(hlen)
            self._joint_pos_hist = HistoryBuffer(hlen)
            self._joint_vel_hist = HistoryBuffer(hlen)
            self._action_hist = HistoryBuffer(hlen)

    def reset(self) -> None:
        """Reset all observation histories and previous action to a clean episode start."""
        self._previous_action = np.zeros(self.config.num_joints, dtype=np.float32)
        if self._amp_history is not None:
            self._amp_history.reset()
        for buf in (
            self._ang_vel_hist,
            self._gravity_hist,
            self._joint_pos_hist,
            self._joint_vel_hist,
            self._action_hist,
        ):
            if buf is not None:
                buf.reset()
        self._clean_hist = None
        self._soccer_hist = None
        self._pub_counter = 0

    def step(
        self,
        gyro: np.ndarray,
        gravity: np.ndarray,
        joint_pos: np.ndarray,
        joint_vel: np.ndarray,
        ball_pos_anchor: np.ndarray,
        ball_xy_footprint: tuple[float, float],
        kick_dir_body_rad: float,
        kick_strength: float,
        elapsed_time: float,
    ) -> np.ndarray:
        """Run one kick policy control step and return published target joint positions."""
        cfg = self.config
        q_rel = np.asarray(joint_pos, dtype=np.float32) * cfg.joint_signs - cfg.walkready_state
        dq = np.asarray(joint_vel, dtype=np.float32) * cfg.joint_signs
        gyro_f32 = np.asarray(gyro, dtype=np.float32)
        grav_f32 = np.asarray(gravity, dtype=np.float32)

        if cfg.policy_type == "piplus_amp_kick_node":
            assert cfg.amp_kick_params is not None
            assert self._amp_history is not None
            assert self._action_limiter is not None
            amp = cfg.amp_kick_params

            ball_obs = bounded_ball_position(
                np.asarray(ball_pos_anchor, dtype=np.float32),
                amp.position_clip,
                amp.pos_tanh_scale,
            )
            kick_dir_vec = np.array(
                [math.cos(kick_dir_body_rad), math.sin(kick_dir_body_rad)],
                dtype=np.float32,
            )
            intensity = np.array(
                [kick_intensity_from_strength(kick_strength, amp.max_kick_intensity)],
                dtype=np.float32,
            )
            frame = kick_frame(
                gyro_f32,
                grav_f32,
                q_rel,
                dq,
                self._previous_action,
                ball_obs,
                kick_dir_vec,
                intensity,
            )
            self._amp_history.append(frame)
            obs = self._amp_history.buffer.flatten()
        else:
            assert cfg.kick_ball_params is not None
            assert self._ang_vel_hist is not None
            assert self._gravity_hist is not None
            assert self._joint_pos_hist is not None
            assert self._joint_vel_hist is not None
            assert self._action_hist is not None
            kb = cfg.kick_ball_params

            self._ang_vel_hist.append(gyro_f32 * kb.ang_vel_scale)
            self._gravity_hist.append(grav_f32)
            self._joint_pos_hist.append(q_rel)
            self._joint_vel_hist.append(dq * kb.joint_vel_scale)
            self._action_hist.append(self._previous_action)

            # Follow KickBallNode's SoccerCommandHandler phase timeline.
            t_warm_end = kb.warm_start_duration
            t_kick_end = t_warm_end + kb.kick_timeout
            t_post_end = t_kick_end + kb.post_kick_command_duration

            if elapsed_time < t_warm_end:
                vx, vy, wz = (
                    float(kb.warm_start_command[0]),
                    float(kb.warm_start_command[1]),
                    float(kb.warm_start_command[2]),
                )
                cmd7 = np.array([vx, vy, wz, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
            elif elapsed_time < t_kick_end:
                cmd7 = np.array(
                    [0.0, 0.0, 0.0, ball_xy_footprint[0], ball_xy_footprint[1], kick_dir_body_rad, kick_strength],
                    dtype=np.float32,
                )
            elif elapsed_time < t_post_end:
                vx, vy, wz = (
                    float(kb.post_kick_command[0]),
                    float(kb.post_kick_command[1]),
                    float(kb.post_kick_command[2]),
                )
                cmd7 = np.array([vx, vy, wz, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
            else:
                cmd7 = np.zeros(7, dtype=np.float32)

            if self._clean_hist is None:
                self._clean_hist = np.tile(cmd7, (kb.history_samples, 1)).astype(np.float32)
                self._soccer_hist = np.tile(cmd7, (kb.history_samples, 1)).astype(np.float32)
                self._pub_counter = 0
            assert self._clean_hist is not None and self._soccer_hist is not None
            self._clean_hist[:-1] = self._clean_hist[1:]
            self._clean_hist[-1] = cmd7
            if self._pub_counter % kb.pub_period == 0:
                self._soccer_hist[:-1] = self._soccer_hist[1:]
                self._soccer_hist[-1] = cmd7
            self._pub_counter += 1

            soccer_cmd_obs = np.delete(self._clean_hist, [3, 4], axis=1).reshape(-1)
            ball_obs_2d = self._soccer_hist[:, 3:5].reshape(-1)

            obs = np.hstack(
                [
                    self._ang_vel_hist.buffer.flatten(),
                    self._gravity_hist.buffer.flatten(),
                    soccer_cmd_obs,
                    self._joint_pos_hist.buffer.flatten(),
                    self._joint_vel_hist.buffer.flatten(),
                    self._action_hist.buffer.flatten(),
                    ball_obs_2d,
                ]
            ).astype(np.float32)

        if not np.all(np.isfinite(obs)):
            bad = np.where(~np.isfinite(obs))[0]
            raise NonFinitePolicyError(
                f"Non-finite kick observation ({bad.size} value(s), first indices {bad[:8].tolist()})."
            )

        onnx_out = self._session.run([self._output_name], {self._input_name: obs.reshape(1, -1)})[0][0]
        action = np.asarray(onnx_out, dtype=np.float32)
        if not np.all(np.isfinite(action)):
            raise NonFinitePolicyError("Kick ONNX policy produced non-finite actions.")

        if cfg.policy_type == "piplus_amp_kick_node":
            assert self._action_limiter is not None
            # Training observes the clipped action (last_action_clipped).
            joint_action, _ = self._action_limiter.clip_joint_action(action)
            self._previous_action = joint_action
            full_targets = (joint_action * cfg.action_scales + cfg.walkready_state) * cfg.joint_signs
        else:
            self._previous_action = action
            full_targets = (action * cfg.action_scales + cfg.walkready_state) * cfg.joint_signs

        return full_targets[self._publish_indices]
