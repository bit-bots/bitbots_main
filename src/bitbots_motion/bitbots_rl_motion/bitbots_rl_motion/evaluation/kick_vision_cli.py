"""CLI entry point for full-system RL kick evaluation with real ROS 2 vision, IPM, TF, and ball filter."""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any, cast

from rich.console import Console

from bitbots_rl_motion.evaluation.cli import SIM_DEFAULT_GYRO_NOISE
from bitbots_rl_motion.evaluation.kick_cli import _normalize_negative_spec_args, _resolve_target_dir
from bitbots_rl_motion.evaluation.kick_envelope import KickEnvelope, KickValidityCriteria
from bitbots_rl_motion.evaluation.kick_policy import (
    SUPPORTED_KICK_POLICY_TYPES,
    KickPolicyConfig,
    KickPolicyType,
    load_kick_policy_config,
)
from bitbots_rl_motion.evaluation.kick_reporting import (
    print_kick_envelope_summary,
    save_kick_envelope,
    save_kick_envelope_plots,
)
from bitbots_rl_motion.evaluation.kick_sweep import (
    DEFAULT_BALL_X,
    DEFAULT_BALL_Y,
    DEFAULT_ENVELOPE_BALL_X,
    DEFAULT_ENVELOPE_BALL_Y,
    DEFAULT_ENVELOPE_KICK_ANGLES,
    DEFAULT_ENVELOPE_KICK_STRENGTHS,
    DEFAULT_KICK_ANGLES,
    DEFAULT_KICK_STRENGTHS,
    KickPresetName,
    KickScenario,
    KickSweepConfig,
    build_kick_preset,
    parse_float_spec,
)
from bitbots_rl_motion.evaluation.kick_vision_reporting import (
    print_vision_kick_summary,
    save_vision_kick_plots,
)
from bitbots_rl_motion.evaluation.kick_vision_simulator import (
    HeadModeName,
    VisionStackConfig,
)
from bitbots_rl_motion.evaluation.kick_vision_sweep import (
    VisionKickScenarioSummary,
    run_vision_kick_benchmark,
)
from bitbots_rl_motion.evaluation.policy import WalkPolicyConfig, load_walk_policy_config
from bitbots_rl_motion.evaluation.simulator import FallCriteria, NoiseConfig, StanceSpec
from bitbots_rl_motion.evaluation.state import (
    STATUS_FILENAME,
    ConflictingStatusError,
    CorruptStatusError,
    fall_criteria_from_dict,
    kick_scenario_from_dict,
    load_status_file,
    noise_config_from_dict,
    send_desktop_notification,
    stance_from_dict,
    vision_stack_config_from_dict,
)

_USE_OUTPUT_DIR = "__USE_OUTPUT_DIR__"


def build_kick_vision_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="measure_kick_system",
        description=(
            "Full-system RL kick evaluation running headless MuJoCo (kid_field.xml) coupled to the "
            "real ROS 2 perception stack (bitbots_vision, soccer_ipm, bitbots_ball_filter, "
            "robot_state_publisher, humanoid_base_footprint, bitbots_odometry) so end-to-end "
            "vision, IPM, TF, and ball-filter errors are included in kick measurements."
        ),
    )

    policy_group = parser.add_argument_group("policy and robot")
    policy_group.add_argument(
        "--config",
        type=Path,
        default=None,
        help="Path to kick policy ROS parameter YAML (defaults to piplus_amp_kick_model.yaml).",
    )
    policy_group.add_argument(
        "--model",
        type=Path,
        default=None,
        help="Optional path to an ONNX kick model overriding the YAML 'model' field.",
    )
    policy_group.add_argument(
        "--policy-type",
        choices=SUPPORTED_KICK_POLICY_TYPES,
        default=None,
        help="Kick policy node type (auto-detected from YAML when omitted).",
    )
    policy_group.add_argument(
        "--robot-xml",
        type=Path,
        default=None,
        help="Optional path to robot MuJoCo XML (defaults to pi_plus.xml from bitbots_mujoco_sim).",
    )
    policy_group.add_argument(
        "--world-xml",
        type=Path,
        default=None,
        help="Optional path to MuJoCo soccer field world XML (defaults to kid_field.xml from bitbots_mujoco_sim).",
    )

    vision_group = parser.add_argument_group("vision, IPM, and head tracking")
    vision_group.add_argument(
        "--vision-config",
        type=Path,
        default=None,
        help="Path to bitbots_vision parameter YAML (defaults to bitbots_vision/config/visionparams.yaml).",
    )
    vision_group.add_argument(
        "--ipm-config",
        type=Path,
        default=None,
        help="Path to soccer_ipm parameter YAML (defaults to bitbots_ipm/config/soccer_ipm.yaml).",
    )
    vision_group.add_argument(
        "--extrinsic-config",
        type=Path,
        default=None,
        help="Path to extrinsic calibration YAML (defaults to bitbots_extrinsic_calibration/config/default.yaml).",
    )
    vision_group.add_argument(
        "--odometry-config",
        type=Path,
        default=None,
        help="Path to bitbots_odometry parameter YAML (defaults to odometry_config_default.yaml).",
    )
    vision_group.add_argument(
        "--ball-diameter",
        type=float,
        default=None,
        help="Override soccer_ipm balls.ball_diameter parameter in meters (defaults to soccer_ipm.yaml).",
    )
    vision_group.add_argument(
        "--ball-conf-threshold",
        type=float,
        default=None,
        help="Override bitbots_vision rfdetr.ball_conf_threshold in [0, 1] (defaults to visionparams.yaml).",
    )
    vision_group.add_argument(
        "--camera-period-steps",
        type=int,
        default=None,
        help="Control steps between rendered camera frames (default: 3).",
    )
    vision_group.add_argument(
        "--pre-kick-frames",
        type=int,
        default=None,
        help="Number of vision+IPM frames rendered before starting the kick so ball_filter converges (default: 5).",
    )
    vision_group.add_argument(
        "--head-mode",
        choices=("track_ball", "gt_track", "fixed"),
        default=None,
        help=(
            "Head gaze strategy during rollouts: 'track_ball' (track filtered perceived ball), "
            "'gt_track' (oracle head pointing at true ball), or 'fixed' (constant yaw/pitch) (default: track_ball)."
        ),
    )
    vision_group.add_argument(
        "--head-yaw",
        type=float,
        default=None,
        help="Fixed/initial head yaw angle in radians (default: 0.0).",
    )
    vision_group.add_argument(
        "--head-pitch",
        type=float,
        default=None,
        help="Fixed/initial head pitch angle in radians, positive looks down (default: 0.85).",
    )
    vision_group.add_argument(
        "--head-max-speed",
        type=float,
        default=None,
        help="Maximum head joint slew speed in rad/s when tracking (default: 3.0).",
    )
    vision_group.add_argument(
        "--no-abort-on-ball-loss",
        action="store_true",
        default=None,
        help="Continue kicking using last perceived ball position if ball_filter times out before contact.",
    )
    vision_group.add_argument(
        "--robot-spawn-pose",
        type=float,
        nargs=3,
        metavar=("X", "Y", "YAW"),
        default=None,
        help="Robot spawn pose (x, y, yaw_rad) on kid_field.xml (default: 0 0 0).",
    )
    vision_group.add_argument(
        "--ros-domain-id",
        type=int,
        default=None,
        help="Isolated ROS_DOMAIN_ID for spawned perception nodes (default: derived from PID).",
    )
    vision_group.add_argument(
        "--rmw",
        type=str,
        default="rmw_cyclonedds_cpp",
        help="RMW implementation for the isolated local perception stack (default: rmw_cyclonedds_cpp).",
    )
    vision_group.add_argument(
        "--frame-timeout",
        type=float,
        default=10.0,
        help="Per-frame timeout in wall seconds waiting for bitbots_vision + soccer_ipm (default: 10.0).",
    )

    stance_group = parser.add_argument_group("starting stance")
    stance_group.add_argument(
        "--stance",
        type=str,
        default=None,
        help="Starting stance: 'walkready', 'policy_walkready', or path to a Bit-Bots animation JSON (default: walkready).",
    )
    stance_group.add_argument(
        "--settle-duration",
        type=float,
        default=None,
        help="Seconds to settle using a walk policy before starting kicks (0 disables walk settling; default: 1.5).",
    )
    stance_group.add_argument(
        "--settle-walk-config",
        type=Path,
        default=None,
        help="Walk policy YAML used during settling when --settle-duration > 0 (defaults to piplus_amp_walk_model.yaml).",
    )
    stance_group.add_argument(
        "--settle-cmd",
        type=float,
        nargs=3,
        metavar=("VX", "VY", "VTHETA"),
        default=None,
        help="cmd_vel applied during walk settling before kicks (default: 0 0 0).",
    )
    stance_group.add_argument(
        "--hold-duration",
        type=float,
        default=None,
        help="Optional static stance hold duration before settling/kicking (default: 0.0).",
    )

    sweep_group = parser.add_argument_group("kick sweep")
    sweep_group.add_argument(
        "--preset",
        choices=("overview", "ball_grid", "angles", "strengths", "grid", "envelope"),
        default=None,
        help=(
            "Sweep preset: 'overview' (2D ball grid + angle sweep + strength sweep), 'ball_grid', "
            "'angles', 'strengths', full Cartesian 'grid', or 'envelope' (4D ball x angle x strength sweep "
            "for building KickEnvelope / kick_envelope.json) (default: overview unless --resume is given)."
        ),
    )
    sweep_group.add_argument(
        "--ball-x",
        type=str,
        default=None,
        help="Relative ball X positions in meters as 'v1,v2,...' or 'start:stop:step'.",
    )
    sweep_group.add_argument(
        "--ball-y",
        type=str,
        default=None,
        help="Relative ball Y positions in meters as 'v1,v2,...' or 'start:stop:step'.",
    )
    sweep_group.add_argument(
        "--angles",
        type=str,
        default=None,
        help="Commanded kick angles in degrees as 'v1,v2,...' or 'start:stop:step'.",
    )
    sweep_group.add_argument(
        "--strengths",
        type=str,
        default=None,
        help="Commanded kick strengths in m/s as 'v1,v2,...' or 'start:stop:step'.",
    )
    sweep_group.add_argument(
        "--nominal-ball",
        type=float,
        nargs=2,
        metavar=("X", "Y"),
        default=(0.35, 0.0),
        help="Nominal relative ball (x, y) in meters for 1D angle and strength sweeps (default: 0.35 0.0).",
    )
    sweep_group.add_argument(
        "--nominal-angle",
        type=float,
        default=0.0,
        help="Nominal kick angle in degrees for ball-position and strength sweeps (default: 0.0).",
    )
    sweep_group.add_argument(
        "--nominal-strength",
        type=float,
        default=4.0,
        help="Nominal kick strength in m/s for ball-position and angle sweeps (default: 4.0).",
    )
    sweep_group.add_argument(
        "--max-duration",
        type=float,
        default=None,
        help="Maximum rollout duration per kick trial in seconds (default: 4.0).",
    )
    sweep_group.add_argument(
        "--post-kick-duration",
        type=float,
        default=None,
        help="Follow-through duration simulated after ball peak speed to verify balance (default: 1.0).",
    )
    sweep_group.add_argument(
        "--kick-speed-threshold",
        type=float,
        default=None,
        help="Minimum peak horizontal ball speed (m/s) to count a trial as a successful kick (default: 0.5).",
    )
    sweep_group.add_argument(
        "--trials",
        type=int,
        default=None,
        help="Number of rollouts per scenario (default: 1).",
    )
    sweep_group.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Base RNG seed for sensor noise (default: 0).",
    )

    fall_group = parser.add_argument_group("fall detection and sensor noise")
    fall_group.add_argument(
        "--max-tilt-deg",
        type=float,
        default=None,
        help="Maximum torso tilt angle from upright before declaring a fall (default: 55.0 deg).",
    )
    fall_group.add_argument(
        "--min-base-height",
        type=float,
        default=None,
        help="Minimum base_link height in meters before declaring a fall (default: 0.20 m).",
    )
    fall_group.add_argument(
        "--no-body-contact-check",
        action="store_true",
        default=None,
        help="Disable declaring a fall when non-foot links touch the ground.",
    )
    fall_group.add_argument(
        "--sim-noise",
        action="store_true",
        default=None,
        help="Enable default bitbots_mujoco_sim gyro Gaussian noise.",
    )
    fall_group.add_argument(
        "--gyro-noise",
        type=float,
        default=None,
        help="Override gyro Gaussian noise stddev in rad/s (default: 0.0 unless --sim-noise is set).",
    )
    fall_group.add_argument(
        "--orientation-noise",
        type=float,
        default=None,
        help="Orientation quaternion Gaussian noise stddev (default: 0.0).",
    )

    env_group = parser.add_argument_group("kick envelope validity")
    env_group.add_argument(
        "--valid-min-survival",
        type=float,
        default=1.0,
        help="Minimum survival rate across trials for a kick scenario to belong to KickEnvelope (default: 1.0).",
    )
    env_group.add_argument(
        "--valid-min-kick-success",
        type=float,
        default=1.0,
        help="Minimum kick success rate across trials to belong to KickEnvelope (default: 1.0).",
    )
    env_group.add_argument(
        "--valid-min-acquisition",
        type=float,
        default=1.0,
        help="Minimum ball acquisition rate across trials to belong to KickEnvelope (default: 1.0).",
    )
    env_group.add_argument(
        "--valid-max-landing-std-atol",
        type=float,
        default=0.35,
        help=(
            "Absolute tolerance (m) in distance-scaled 2D landing scatter bound "
            "`atol + rtol * rest_distance` for KickEnvelope (<= 0 disables; default: 0.35)."
        ),
    )
    env_group.add_argument(
        "--valid-max-landing-std-rtol",
        type=float,
        default=0.10,
        help="Relative tolerance (fraction of rest distance) in landing scatter bound (default: 0.10).",
    )
    env_group.add_argument(
        "--valid-max-angle-error",
        type=float,
        default=None,
        help="Optional maximum |launch angle error| (deg) for KickEnvelope (default: disabled; bias is compensated).",
    )

    out_group = parser.add_argument_group("output and resumability")
    out_group.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=None,
        help="Directory to write status.json, results.json, summary.csv, scenarios.csv, and plots.",
    )
    out_group.add_argument(
        "-r",
        "--resume",
        nargs="?",
        const=_USE_OUTPUT_DIR,
        default=None,
        metavar="DIR",
        help=(
            "Resume from an existing evaluation folder without repeating base parameters "
            "(omit DIR when also passing -o/--output-dir). Additional --preset or sweep flags may be added."
        ),
    )
    out_group.add_argument(
        "--no-plots",
        action="store_true",
        help="Skip generating matplotlib PNG plots when writing to an output directory.",
    )
    out_group.add_argument(
        "--notify",
        action="store_true",
        help="Send a desktop notification via 'notify-send' when the full evaluation finishes.",
    )
    out_group.add_argument(
        "-q",
        "--quiet",
        action="store_true",
        help="Suppress per-scenario progress messages.",
    )

    return parser


def _resolve_kick_vision_run_inputs(
    args: argparse.Namespace,
    target_dir: Path | None,
    resuming: bool,
) -> tuple[
    KickPolicyConfig,
    WalkPolicyConfig | None,
    Path | None,
    VisionStackConfig,
    StanceSpec,
    FallCriteria,
    NoiseConfig,
    KickSweepConfig,
    list[KickScenario],
]:
    existing_status: dict[str, Any] | None = None
    if resuming:
        assert target_dir is not None
        existing_status = load_status_file(target_dir)
        if existing_status["kind"] != "kick_vision":
            raise ConflictingStatusError(
                f"Cannot resume full-system kick evaluation from {target_dir}: "
                f"status.json has kind '{existing_status['kind']}'."
            )

    bp = existing_status["base_parameters"] if existing_status is not None else None

    config_path = args.config if args.config is not None else (Path(bp["config_path"]) if bp is not None else None)
    model_path = args.model if args.model is not None else (Path(bp["model_path"]) if bp is not None else None)
    policy_type = (
        cast(KickPolicyType, args.policy_type)
        if args.policy_type is not None
        else (cast(KickPolicyType, bp["policy_type"]) if bp is not None else None)
    )
    robot_xml = (
        args.robot_xml if args.robot_xml is not None else (Path(bp["robot_xml_path"]) if bp is not None else None)
    )
    kick_config = load_kick_policy_config(
        config_path=config_path,
        model_path=model_path,
        policy_type=policy_type,
    )

    if bp is not None:
        base_vision = vision_stack_config_from_dict(bp["vision_config"])
        base_stance = stance_from_dict(bp["stance"])
        base_fall = fall_criteria_from_dict(bp["fall_criteria"])
        base_noise = noise_config_from_dict(bp["noise_config"])
        max_duration = float(bp["max_duration"]) if args.max_duration is None else args.max_duration
        post_kick_duration = (
            float(bp["post_kick_duration"]) if args.post_kick_duration is None else args.post_kick_duration
        )
        kick_speed_threshold = (
            float(bp["kick_speed_threshold"]) if args.kick_speed_threshold is None else args.kick_speed_threshold
        )
        trials = int(bp["trials_per_scenario"]) if args.trials is None else args.trials
        seed = int(bp["base_seed"]) if args.seed is None else args.seed
        saved_walk_cfg_path = bp.get("settle_walk_config_path")
    else:
        base_vision = VisionStackConfig()
        base_stance = StanceSpec(name="walkready", settle_duration=1.5)
        base_fall = FallCriteria()
        base_noise = NoiseConfig()
        max_duration = 4.0 if args.max_duration is None else args.max_duration
        post_kick_duration = 1.0 if args.post_kick_duration is None else args.post_kick_duration
        kick_speed_threshold = 0.5 if args.kick_speed_threshold is None else args.kick_speed_threshold
        trials = 1 if args.trials is None else args.trials
        seed = 0 if args.seed is None else args.seed
        saved_walk_cfg_path = None

    vision_config = VisionStackConfig(
        world_xml_path=base_vision.world_xml_path if args.world_xml is None else args.world_xml,
        vision_config_path=base_vision.vision_config_path if args.vision_config is None else args.vision_config,
        ipm_config_path=base_vision.ipm_config_path if args.ipm_config is None else args.ipm_config,
        extrinsic_config_path=(
            base_vision.extrinsic_config_path if args.extrinsic_config is None else args.extrinsic_config
        ),
        odometry_config_path=(
            base_vision.odometry_config_path if args.odometry_config is None else args.odometry_config
        ),
        ball_diameter=base_vision.ball_diameter if args.ball_diameter is None else args.ball_diameter,
        ball_conf_threshold=(
            base_vision.ball_conf_threshold if args.ball_conf_threshold is None else args.ball_conf_threshold
        ),
        camera_period_steps=(
            base_vision.camera_period_steps if args.camera_period_steps is None else args.camera_period_steps
        ),
        pre_kick_frames=base_vision.pre_kick_frames if args.pre_kick_frames is None else args.pre_kick_frames,
        head_mode=(base_vision.head_mode if args.head_mode is None else cast(HeadModeName, str(args.head_mode))),
        head_yaw_rad=base_vision.head_yaw_rad if args.head_yaw is None else args.head_yaw,
        head_pitch_rad=base_vision.head_pitch_rad if args.head_pitch is None else args.head_pitch,
        head_max_speed_rad_s=(base_vision.head_max_speed_rad_s if args.head_max_speed is None else args.head_max_speed),
        abort_on_ball_loss=(
            base_vision.abort_on_ball_loss if args.no_abort_on_ball_loss is None else (not args.no_abort_on_ball_loss)
        ),
        robot_spawn_pose=(
            base_vision.robot_spawn_pose
            if args.robot_spawn_pose is None
            else (
                float(args.robot_spawn_pose[0]),
                float(args.robot_spawn_pose[1]),
                float(args.robot_spawn_pose[2]),
            )
        ),
        ros_domain_id=args.ros_domain_id,
        rmw_implementation=str(args.rmw),
        frame_timeout_sec=float(args.frame_timeout),
    )

    settle_duration = base_stance.settle_duration if args.settle_duration is None else args.settle_duration
    settle_walk_config: WalkPolicyConfig | None = None
    if settle_duration > 0.0:
        walk_cfg_path = (
            args.settle_walk_config
            if args.settle_walk_config is not None
            else (Path(saved_walk_cfg_path) if saved_walk_cfg_path is not None else None)
        )
        settle_walk_config = load_walk_policy_config(config_path=walk_cfg_path)

    stance = StanceSpec(
        name=base_stance.name if args.stance is None else args.stance,
        settle_duration=settle_duration,
        settle_cmd_vel=(
            base_stance.settle_cmd_vel
            if args.settle_cmd is None
            else (float(args.settle_cmd[0]), float(args.settle_cmd[1]), float(args.settle_cmd[2]))
        ),
        settle_stop_signal=base_stance.settle_stop_signal,
        hold_duration=base_stance.hold_duration if args.hold_duration is None else args.hold_duration,
        joint_positions_rad=base_stance.joint_positions_rad,
    )
    fall_criteria = FallCriteria(
        max_tilt_deg=base_fall.max_tilt_deg if args.max_tilt_deg is None else args.max_tilt_deg,
        min_base_height=base_fall.min_base_height if args.min_base_height is None else args.min_base_height,
        detect_non_foot_contact=(
            base_fall.detect_non_foot_contact
            if args.no_body_contact_check is None
            else (not args.no_body_contact_check)
        ),
    )

    if args.gyro_noise is not None:
        gyro_noise = args.gyro_noise
    elif args.sim_noise is not None:
        gyro_noise = SIM_DEFAULT_GYRO_NOISE if args.sim_noise else 0.0
    else:
        gyro_noise = base_noise.gyro_gaussian_stddev

    orientation_noise = (
        base_noise.orientation_gaussian_stddev if args.orientation_noise is None else args.orientation_noise
    )
    noise_seed = base_noise.seed if args.seed is None else args.seed
    noise_config = NoiseConfig(
        gyro_gaussian_stddev=gyro_noise,
        orientation_gaussian_stddev=orientation_noise,
        seed=noise_seed,
    )
    sweep_config = KickSweepConfig(
        max_duration=max_duration,
        post_kick_duration=post_kick_duration,
        kick_speed_threshold=kick_speed_threshold,
        trials_per_scenario=trials,
        base_seed=seed,
        workers=1,
    )

    scenarios: list[KickScenario] = []
    if existing_status is not None:
        scenarios.extend(kick_scenario_from_dict(sc) for sc in existing_status["requested_scenarios"])

    has_explicit_scenario_args = (
        args.preset is not None
        or args.ball_x is not None
        or args.ball_y is not None
        or args.angles is not None
        or args.strengths is not None
    )
    if existing_status is None or has_explicit_scenario_args:
        preset_name = cast(KickPresetName, args.preset or "overview")
        default_xs = DEFAULT_ENVELOPE_BALL_X if preset_name == "envelope" else DEFAULT_BALL_X
        default_ys = DEFAULT_ENVELOPE_BALL_Y if preset_name == "envelope" else DEFAULT_BALL_Y
        default_angs = DEFAULT_ENVELOPE_KICK_ANGLES if preset_name == "envelope" else DEFAULT_KICK_ANGLES
        default_strs = DEFAULT_ENVELOPE_KICK_STRENGTHS if preset_name == "envelope" else DEFAULT_KICK_STRENGTHS

        ball_xs = parse_float_spec(args.ball_x) if args.ball_x is not None else list(default_xs)
        ball_ys = parse_float_spec(args.ball_y) if args.ball_y is not None else list(default_ys)
        angles = parse_float_spec(args.angles) if args.angles is not None else list(default_angs)
        strengths = parse_float_spec(args.strengths) if args.strengths is not None else list(default_strs)
        scenarios.extend(
            build_kick_preset(
                preset_name,
                ball_xs=ball_xs,
                ball_ys=ball_ys,
                kick_angles_deg=angles,
                kick_strengths=strengths,
                nominal_ball_pos=(float(args.nominal_ball[0]), float(args.nominal_ball[1])),
                nominal_angle_deg=float(args.nominal_angle),
                nominal_strength=float(args.nominal_strength),
            )
        )

    return (
        kick_config,
        settle_walk_config,
        robot_xml,
        vision_config,
        stance,
        fall_criteria,
        noise_config,
        sweep_config,
        scenarios,
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_kick_vision_arg_parser()
    raw_argv = sys.argv[1:] if argv is None else argv
    args = parser.parse_args(_normalize_negative_spec_args(raw_argv))
    console = Console()
    err_console = Console(stderr=True)

    try:
        target_dir, resuming = _resolve_target_dir(args)
        (
            kick_config,
            settle_walk_config,
            robot_xml,
            vision_config,
            stance,
            fall_criteria,
            noise_config,
            sweep_config,
            scenarios,
        ) = _resolve_kick_vision_run_inputs(args, target_dir, resuming)
    except (ValueError, FileNotFoundError, ConflictingStatusError, CorruptStatusError) as exc:
        err_console.print(f"[bold red]Error:[/bold red] {exc}")
        return 2

    def _on_progress(done: int, total: int, summary: VisionKickScenarioSummary) -> None:
        if args.quiet:
            return
        sc = summary.scenario
        if not summary.survived:
            status = "FELL"
        elif summary.acquisition_rate == 0.0:
            status = "NO_BALL"
        elif summary.kick_succeeded:
            status = "OK"
        elif summary.abort_reasons:
            status = f"ABORT:{summary.abort_reasons[0]}"
        else:
            status = "NO_KICK"
        ipm_str = "—" if summary.mean_ipm_error_m is None else f"{100.0 * summary.mean_ipm_error_m:.1f}cm"
        console.print(
            f"  [{done}/{total}] {sc.group:13s} "
            f"ball=({sc.ball_pos_rel[0]:.2f},{sc.ball_pos_rel[1]:+.2f}) "
            f"ang={sc.kick_angle_deg:+5.0f}° str={sc.kick_strength:4.1f} -> "
            f"{status:10s} v={summary.mean_peak_ball_speed:.2f} m/s "
            f"det={100.0 * summary.mean_vision_detection_rate:.0f}% ipm_err={ipm_str}"
        )

    if not args.quiet:
        verb = "Resuming" if resuming else "Starting"
        console.print(
            f"{verb} full-system kick evaluation (vision + IPM + ball_filter): "
            f"stance '{stance.name}' (settle {stance.settle_duration:.1f}s), "
            f"head_mode={vision_config.head_mode}, "
            f"{len(scenarios)} requested scenario(s), model {kick_config.model_path.name}..."
        )

    try:
        result = run_vision_kick_benchmark(
            kick_config=kick_config,
            scenarios=scenarios,
            vision_config=vision_config,
            stance=stance,
            settle_walk_config=settle_walk_config,
            fall_criteria=fall_criteria,
            noise_config=noise_config,
            sweep_config=sweep_config,
            robot_xml_path=robot_xml,
            output_dir=target_dir,
            progress_callback=_on_progress,
        )
    except (
        ConflictingStatusError,
        CorruptStatusError,
        FileNotFoundError,
        ValueError,
        RuntimeError,
        TimeoutError,
    ) as exc:
        err_console.print(f"[bold red]Error:[/bold red] {exc}")
        return 2
    except KeyboardInterrupt:
        if target_dir is not None:
            err_console.print(
                f"\n[yellow]Interrupted.[/yellow] Partial progress saved to {target_dir / STATUS_FILENAME}. "
                f"Resume with: ros2 run bitbots_rl_motion measure_kick_system --resume {target_dir}"
            )
        return 130

    print_vision_kick_summary(result, console=console)

    # Build KickEnvelope whenever the benchmark covers a 2D (angle x strength) command grid.
    unique_angles = {round(s.scenario.kick_angle_deg, 6) for s in result.scenarios}
    unique_strengths = {round(s.scenario.kick_strength, 6) for s in result.scenarios}
    envelope: KickEnvelope | None = None
    if len(unique_angles) >= 2 and len(unique_strengths) >= 2:
        criteria = KickValidityCriteria(
            min_survival_rate=float(args.valid_min_survival),
            min_kick_success_rate=float(args.valid_min_kick_success),
            min_acquisition_rate=float(args.valid_min_acquisition),
            max_landing_std_atol=(
                None if args.valid_max_landing_std_atol <= 0.0 else float(args.valid_max_landing_std_atol)
            ),
            max_landing_std_rtol=float(args.valid_max_landing_std_rtol),
            max_angle_error_deg=(None if args.valid_max_angle_error is None else float(args.valid_max_angle_error)),
        )
        envelope = KickEnvelope.from_benchmark_result(result, criteria=criteria)
        if envelope.num_valid_scenarios > 0:
            print_kick_envelope_summary(envelope, console=console)

    if target_dir is not None:
        status_path = target_dir / STATUS_FILENAME
        json_path = target_dir / "results.json"
        summary_csv = target_dir / "summary.csv"
        scenarios_csv = target_dir / "scenarios.csv"
        saved_paths: list[Path] = [status_path, json_path, summary_csv, scenarios_csv]
        if envelope is not None:
            saved_paths.append(save_kick_envelope(envelope, target_dir))
        console.print("\nSaved data to:\n" + "\n".join(f"  - {p}" for p in saved_paths))
        if not args.no_plots:
            plot_paths = save_vision_kick_plots(result, target_dir)
            if envelope is not None:
                plot_paths.extend(save_kick_envelope_plots(envelope, target_dir))
            for p in plot_paths:
                console.print(f"  - {p}")

    if args.notify:
        location = f" Saved to {target_dir}." if target_dir is not None else ""
        sent = send_desktop_notification(
            title=f"Full-system kick evaluation finished ({kick_config.model_path.name})",
            body=f"{len(result.scenarios)} scenarios completed in {result.elapsed_wall_sec:.1f}s.{location}",
        )
        if not sent:
            err_console.print("[yellow]Warning:[/yellow] Could not send desktop notification via 'notify-send'.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
