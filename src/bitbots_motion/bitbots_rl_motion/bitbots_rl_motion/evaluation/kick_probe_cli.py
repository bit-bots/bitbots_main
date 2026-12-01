"""CLI entry point for off-grid random probe validation of `KickEnvelope` in headless and/or vision simulators."""

from __future__ import annotations

import argparse
import os
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any, Literal, cast

from rich.console import Console
from rich.progress import BarColumn, Progress, SpinnerColumn, TextColumn, TimeElapsedColumn

from bitbots_rl_motion.evaluation.cli import SIM_DEFAULT_GYRO_NOISE
from bitbots_rl_motion.evaluation.kick_envelope import KICK_ENVELOPE_FILENAME, KickEnvelope
from bitbots_rl_motion.evaluation.kick_policy import (
    SUPPORTED_KICK_POLICY_TYPES,
    KickPolicyConfig,
    KickPolicyType,
    load_kick_policy_config,
)
from bitbots_rl_motion.evaluation.kick_probe import (
    KickProbeEvaluationResult,
    KickProbeOutcome,
    KickTransferComparison,
    ProbeSamplingMode,
    compare_headless_vs_vision_probes,
    evaluate_probes_headless,
    evaluate_probes_vision,
    sample_random_kick_probes,
)
from bitbots_rl_motion.evaluation.kick_probe_reporting import (
    print_probe_summary,
    print_transfer_comparison,
    save_probe_csv,
    save_probe_json,
    save_probe_plots,
    save_transfer_json,
)
from bitbots_rl_motion.evaluation.kick_sweep import KickSweepConfig
from bitbots_rl_motion.evaluation.kick_vision_simulator import HeadModeName, VisionStackConfig
from bitbots_rl_motion.evaluation.policy import WalkPolicyConfig, load_walk_policy_config
from bitbots_rl_motion.evaluation.simulator import FallCriteria, NoiseConfig, StanceSpec
from bitbots_rl_motion.evaluation.state import (
    STATUS_FILENAME,
    fall_criteria_from_dict,
    load_status_file,
    noise_config_from_dict,
    send_desktop_notification,
    stance_from_dict,
    vision_stack_config_from_dict,
)
from bitbots_rl_motion.evaluation.worker_pool import DEFAULT_MAX_WORKER_RSS_MB

ProbeModeName = Literal["headless", "vision", "both"]


def build_kick_probe_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="validate_kick_envelope",
        description=(
            "Validate a saved KickEnvelope (kick_envelope.json) with reproducible off-grid random probes "
            "in the headless kick simulator, the full ROS 2 vision stack simulator, or both (paired transfer check)."
        ),
    )

    parser.add_argument(
        "envelope",
        type=Path,
        help="Path to kick_envelope.json or a benchmark output directory containing kick_envelope.json.",
    )

    probe_group = parser.add_argument_group("probe sampling and backend")
    probe_group.add_argument(
        "--backend",
        choices=("headless", "vision", "both"),
        default="headless",
        help=(
            "Simulator backend to evaluate random probes on: 'headless' (fast MuJoCo ground truth), "
            "'vision' (real bitbots_vision + soccer_ipm + bitbots_ball_filter), or 'both' (paired transfer comparison; "
            "default: headless)."
        ),
    )
    probe_group.add_argument(
        "-n",
        "--num-probes",
        type=int,
        default=50,
        help="Number of random off-grid (ball_xy, target_xy) probes to sample inside the envelope (default: 50).",
    )
    probe_group.add_argument(
        "--trials",
        type=int,
        default=1,
        help="Number of rollouts per probe (default: 1).",
    )
    probe_group.add_argument(
        "--seed",
        type=int,
        default=0,
        help="RNG seed for probe sampling and simulator noise (default: 0).",
    )
    probe_group.add_argument(
        "--sampling",
        choices=("uniform_polar", "uniform_area"),
        default="uniform_polar",
        help=(
            "How target positions are sampled inside the reachable region: 'uniform_polar' samples direction and "
            "distance uniformly (good coverage of short and long kicks), 'uniform_area' samples uniformly by 2D area "
            "(default: uniform_polar)."
        ),
    )
    probe_group.add_argument(
        "--min-distance",
        type=float,
        default=None,
        help="Optional minimum target distance from the ball in meters.",
    )
    probe_group.add_argument(
        "--max-distance",
        type=float,
        default=None,
        help="Optional maximum target distance from the ball in meters (e.g. 9.0 for KidSize field).",
    )
    probe_group.add_argument(
        "--max-target-angle-deg",
        type=float,
        default=180.0,
        help="Maximum |target direction angle| in degrees from +x forward (default: 180.0).",
    )
    probe_group.add_argument(
        "--ball-x-range",
        type=float,
        nargs=2,
        metavar=("MIN", "MAX"),
        default=None,
        help="Optional relative ball X sampling bounds (meters), intersected with the envelope.",
    )
    probe_group.add_argument(
        "--ball-y-range",
        type=float,
        nargs=2,
        metavar=("MIN", "MAX"),
        default=None,
        help="Optional relative ball Y sampling bounds (meters), intersected with the envelope.",
    )
    probe_group.add_argument(
        "--command-from-gt-ball",
        action="store_true",
        help=(
            "For vision backend: look up (kick_strength, kick_angle_deg) from the ground-truth ball pose instead of "
            "the vision-perceived filtered ball pose (ablation to isolate closed-loop vision policy error)."
        ),
    )

    policy_group = parser.add_argument_group("policy and robot (auto-detected from envelope when omitted)")
    policy_group.add_argument("--config", type=Path, default=None, help="Kick policy ROS parameter YAML override.")
    policy_group.add_argument("--model", type=Path, default=None, help="ONNX kick model override.")
    policy_group.add_argument(
        "--policy-type",
        choices=SUPPORTED_KICK_POLICY_TYPES,
        default=None,
        help="Kick policy node type override.",
    )
    policy_group.add_argument("--robot-xml", type=Path, default=None, help="Robot MuJoCo XML override.")
    policy_group.add_argument("--world-xml", type=Path, default=None, help="MuJoCo field world XML (vision backend).")

    stance_group = parser.add_argument_group("starting stance and rollout")
    stance_group.add_argument("--stance", type=str, default=None, help="Starting stance override.")
    stance_group.add_argument("--settle-duration", type=float, default=None, help="Walk settle duration in seconds.")
    stance_group.add_argument("--settle-walk-config", type=Path, default=None, help="Walk policy YAML for settling.")
    stance_group.add_argument(
        "--settle-cmd",
        type=float,
        nargs=3,
        metavar=("VX", "VY", "VTHETA"),
        default=None,
        help="cmd_vel applied during walk settling.",
    )
    stance_group.add_argument("--hold-duration", type=float, default=None, help="Static stance hold duration (s).")
    stance_group.add_argument("--max-duration", type=float, default=None, help="Max rollout duration per kick (s).")
    stance_group.add_argument(
        "--post-kick-duration",
        type=float,
        default=None,
        help="Follow-through duration after ball peak speed (s).",
    )
    stance_group.add_argument(
        "--kick-speed-threshold",
        type=float,
        default=None,
        help="Minimum peak horizontal ball speed (m/s) to count as a successful kick.",
    )

    fall_group = parser.add_argument_group("fall detection and sensor noise")
    fall_group.add_argument("--max-tilt-deg", type=float, default=None, help="Maximum torso tilt before fall (deg).")
    fall_group.add_argument("--min-base-height", type=float, default=None, help="Minimum base_link height (m).")
    fall_group.add_argument(
        "--no-body-contact-check",
        action="store_true",
        default=None,
        help="Disable declaring a fall on non-foot ground contact.",
    )
    fall_group.add_argument(
        "--sim-noise",
        action="store_true",
        default=None,
        help="Enable default bitbots_mujoco_sim gyro Gaussian noise.",
    )
    fall_group.add_argument("--gyro-noise", type=float, default=None, help="Gyro Gaussian noise stddev (rad/s).")
    fall_group.add_argument(
        "--orientation-noise",
        type=float,
        default=None,
        help="Orientation quaternion Gaussian noise stddev.",
    )

    vision_group = parser.add_argument_group("vision stack options (used when --backend is 'vision' or 'both')")
    vision_group.add_argument("--vision-config", type=Path, default=None, help="bitbots_vision parameter YAML.")
    vision_group.add_argument("--ipm-config", type=Path, default=None, help="soccer_ipm parameter YAML.")
    vision_group.add_argument("--extrinsic-config", type=Path, default=None, help="Extrinsic calibration YAML.")
    vision_group.add_argument("--odometry-config", type=Path, default=None, help="bitbots_odometry parameter YAML.")
    vision_group.add_argument(
        "--ball-diameter", type=float, default=None, help="Override soccer_ipm ball diameter (m)."
    )
    vision_group.add_argument(
        "--ball-conf-threshold",
        type=float,
        default=None,
        help="Override bitbots_vision rfdetr.ball_conf_threshold.",
    )
    vision_group.add_argument(
        "--camera-period-steps",
        type=int,
        default=None,
        help="Control steps between rendered camera frames.",
    )
    vision_group.add_argument(
        "--pre-kick-frames",
        type=int,
        default=None,
        help="Vision+IPM frames rendered before starting the kick.",
    )
    vision_group.add_argument(
        "--head-mode",
        choices=("track_ball", "gt_track", "fixed"),
        default=None,
        help="Head gaze strategy during vision rollouts.",
    )
    vision_group.add_argument("--head-yaw", type=float, default=None, help="Initial/fixed head yaw (rad).")
    vision_group.add_argument("--head-pitch", type=float, default=None, help="Initial/fixed head pitch (rad).")
    vision_group.add_argument(
        "--head-max-speed", type=float, default=None, help="Max head tracking slew speed (rad/s)."
    )
    vision_group.add_argument(
        "--no-abort-on-ball-loss",
        action="store_true",
        default=None,
        help="Continue kicking if ball_filter times out before contact.",
    )
    vision_group.add_argument(
        "--robot-spawn-pose",
        type=float,
        nargs=3,
        metavar=("X", "Y", "YAW"),
        default=None,
        help="Robot spawn pose (x, y, yaw_rad) on kid_field.xml.",
    )
    vision_group.add_argument(
        "--ros-domain-id", type=int, default=None, help="Isolated ROS_DOMAIN_ID for vision nodes."
    )
    vision_group.add_argument(
        "--rmw",
        type=str,
        default="rmw_cyclonedds_cpp",
        help="RMW implementation for isolated perception stack (default: rmw_cyclonedds_cpp).",
    )
    vision_group.add_argument(
        "--frame-timeout",
        type=float,
        default=10.0,
        help="Per-frame wall-clock timeout waiting for bitbots_vision + soccer_ipm (default: 10.0s).",
    )

    exec_group = parser.add_argument_group("execution and output")
    exec_group.add_argument(
        "--workers",
        type=int,
        default=1,
        help="Parallel worker processes for the headless backend (default: 1; use 0 for all CPU cores).",
    )
    exec_group.add_argument(
        "--max-worker-rss-mb",
        type=float,
        default=DEFAULT_MAX_WORKER_RSS_MB,
        help=(
            f"Restart headless workers when RSS exceeds this limit in MiB (default: {DEFAULT_MAX_WORKER_RSS_MB:.0f}; "
            "0 disables)."
        ),
    )
    exec_group.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=None,
        help="Directory to write JSON, CSV, and diagnostic PNG plots.",
    )
    exec_group.add_argument("--no-plots", action="store_true", help="Skip generating PNG plots.")
    exec_group.add_argument(
        "--notify", action="store_true", help="Send a desktop notification when validation finishes."
    )
    exec_group.add_argument("-q", "--quiet", action="store_true", help="Suppress progress bar and summary output.")
    return parser


def _resolve_envelope_path(path: Path) -> Path:
    resolved = path.expanduser().resolve()
    if resolved.is_dir():
        candidate = resolved / KICK_ENVELOPE_FILENAME
        if not candidate.is_file():
            raise FileNotFoundError(f"No {KICK_ENVELOPE_FILENAME} found inside directory {resolved}.")
        return candidate
    if not resolved.is_file():
        raise FileNotFoundError(f"Kick envelope file not found: {resolved}")
    return resolved


def _existing_path_or_none(raw: Any) -> Path | None:
    if not isinstance(raw, str) or not raw:
        return None
    p = Path(raw).expanduser()
    return p if p.exists() else None


def _resolve_runtime_configs(
    args: argparse.Namespace,
    envelope: KickEnvelope,
    envelope_path: Path,
) -> tuple[
    KickPolicyConfig,
    WalkPolicyConfig | None,
    Path | None,
    VisionStackConfig,
    StanceSpec,
    FallCriteria,
    NoiseConfig,
    KickSweepConfig,
]:
    # Optionally inherit benchmark settings from sibling status.json if present and valid.
    bp: dict[str, Any] | None = None
    sibling_status = envelope_path.parent / STATUS_FILENAME
    if sibling_status.is_file():
        try:
            loaded = load_status_file(sibling_status)
            if loaded is not None and loaded.get("kind") in ("kick", "kick_vision"):
                bp = loaded.get("benchmark_params")
        except Exception:
            bp = None

    meta = envelope.metadata

    if args.config is not None:
        config_path: Path | None = args.config
    elif bp is not None and _existing_path_or_none(bp.get("config_path")) is not None:
        config_path = _existing_path_or_none(bp.get("config_path"))
    else:
        config_path = _existing_path_or_none(meta.get("config_path"))

    if args.model is not None:
        model_path: Path | None = args.model
    elif bp is not None and _existing_path_or_none(bp.get("model_path")) is not None:
        model_path = _existing_path_or_none(bp.get("model_path"))
    else:
        model_path = _existing_path_or_none(meta.get("model_path"))

    if args.policy_type is not None:
        policy_type: KickPolicyType | None = cast(KickPolicyType, args.policy_type)
    elif bp is not None and bp.get("policy_type") in SUPPORTED_KICK_POLICY_TYPES:
        policy_type = cast(KickPolicyType, bp["policy_type"])
    elif meta.get("policy_type") in SUPPORTED_KICK_POLICY_TYPES:
        policy_type = cast(KickPolicyType, meta["policy_type"])
    else:
        policy_type = None

    if args.robot_xml is not None:
        robot_xml: Path | None = args.robot_xml
    elif bp is not None:
        robot_xml = _existing_path_or_none(bp.get("robot_xml_path"))
    else:
        robot_xml = None

    kick_config = load_kick_policy_config(
        config_path=config_path,
        model_path=model_path,
        policy_type=policy_type,
    )

    base_stance = (
        stance_from_dict(bp["stance"])
        if (bp is not None and "stance" in bp)
        else StanceSpec(name=str(meta.get("stance", "walkready")), settle_duration=1.5)
    )
    base_fall = (
        fall_criteria_from_dict(bp["fall_criteria"]) if (bp is not None and "fall_criteria" in bp) else FallCriteria()
    )
    base_noise = (
        noise_config_from_dict(bp["noise_config"]) if (bp is not None and "noise_config" in bp) else NoiseConfig()
    )
    base_vision = (
        vision_stack_config_from_dict(bp["vision_config"])
        if (bp is not None and "vision_config" in bp)
        else VisionStackConfig()
    )

    max_duration = (
        float(args.max_duration)
        if args.max_duration is not None
        else (float(bp["max_duration"]) if (bp is not None and "max_duration" in bp) else 4.0)
    )
    post_kick_duration = (
        float(args.post_kick_duration)
        if args.post_kick_duration is not None
        else (float(bp["post_kick_duration"]) if (bp is not None and "post_kick_duration" in bp) else 1.0)
    )
    kick_speed_threshold = (
        float(args.kick_speed_threshold)
        if args.kick_speed_threshold is not None
        else (float(bp["kick_speed_threshold"]) if (bp is not None and "kick_speed_threshold" in bp) else 0.5)
    )

    settle_duration = base_stance.settle_duration if args.settle_duration is None else float(args.settle_duration)
    settle_walk_config: WalkPolicyConfig | None = None
    if settle_duration > 0.0:
        saved_walk_cfg = _existing_path_or_none(bp.get("settle_walk_config_path")) if bp is not None else None
        walk_cfg_path = args.settle_walk_config if args.settle_walk_config is not None else saved_walk_cfg
        settle_walk_config = load_walk_policy_config(config_path=walk_cfg_path)

    stance = StanceSpec(
        name=base_stance.name if args.stance is None else str(args.stance),
        settle_duration=settle_duration,
        settle_cmd_vel=(
            base_stance.settle_cmd_vel
            if args.settle_cmd is None
            else (float(args.settle_cmd[0]), float(args.settle_cmd[1]), float(args.settle_cmd[2]))
        ),
        settle_stop_signal=base_stance.settle_stop_signal,
        hold_duration=base_stance.hold_duration if args.hold_duration is None else float(args.hold_duration),
        joint_positions_rad=base_stance.joint_positions_rad,
    )
    fall_criteria = FallCriteria(
        max_tilt_deg=base_fall.max_tilt_deg if args.max_tilt_deg is None else float(args.max_tilt_deg),
        min_base_height=base_fall.min_base_height if args.min_base_height is None else float(args.min_base_height),
        detect_non_foot_contact=(
            base_fall.detect_non_foot_contact
            if args.no_body_contact_check is None
            else (not bool(args.no_body_contact_check))
        ),
    )

    if args.gyro_noise is not None:
        gyro_noise = float(args.gyro_noise)
    elif args.sim_noise is not None:
        gyro_noise = SIM_DEFAULT_GYRO_NOISE if args.sim_noise else 0.0
    else:
        gyro_noise = base_noise.gyro_gaussian_stddev

    orientation_noise = (
        base_noise.orientation_gaussian_stddev if args.orientation_noise is None else float(args.orientation_noise)
    )
    noise_config = NoiseConfig(
        gyro_gaussian_stddev=gyro_noise,
        orientation_gaussian_stddev=orientation_noise,
        seed=int(args.seed),
    )

    workers = os.cpu_count() or 1 if int(args.workers) == 0 else max(1, int(args.workers))
    max_rss: float | None = None if float(args.max_worker_rss_mb) <= 0.0 else float(args.max_worker_rss_mb)
    sweep_config = KickSweepConfig(
        max_duration=max_duration,
        post_kick_duration=post_kick_duration,
        kick_speed_threshold=kick_speed_threshold,
        trials_per_scenario=max(1, int(args.trials)),
        base_seed=int(args.seed),
        workers=workers,
        max_worker_rss_mb=max_rss,
    )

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
        ball_diameter=base_vision.ball_diameter if args.ball_diameter is None else float(args.ball_diameter),
        ball_conf_threshold=(
            base_vision.ball_conf_threshold if args.ball_conf_threshold is None else float(args.ball_conf_threshold)
        ),
        camera_period_steps=(
            base_vision.camera_period_steps if args.camera_period_steps is None else int(args.camera_period_steps)
        ),
        pre_kick_frames=base_vision.pre_kick_frames if args.pre_kick_frames is None else int(args.pre_kick_frames),
        head_mode=(base_vision.head_mode if args.head_mode is None else cast(HeadModeName, str(args.head_mode))),
        head_yaw_rad=base_vision.head_yaw_rad if args.head_yaw is None else float(args.head_yaw),
        head_pitch_rad=base_vision.head_pitch_rad if args.head_pitch is None else float(args.head_pitch),
        head_max_speed_rad_s=(
            base_vision.head_max_speed_rad_s if args.head_max_speed is None else float(args.head_max_speed)
        ),
        abort_on_ball_loss=(
            base_vision.abort_on_ball_loss
            if args.no_abort_on_ball_loss is None
            else (not bool(args.no_abort_on_ball_loss))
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

    return (
        kick_config,
        settle_walk_config,
        robot_xml,
        vision_config,
        stance,
        fall_criteria,
        noise_config,
        sweep_config,
    )


class _ProgressUpdater:
    """Closure-free progress bar callback for probe evaluation."""

    def __init__(self, progress: Progress, task_id: Any, label: str) -> None:
        self._progress = progress
        self._task_id = task_id
        self._label = label

    def __call__(self, done: int, total: int, outcome: KickProbeOutcome) -> None:
        err_str = "FAIL" if outcome.mean_landing_error_m is None else f"err={outcome.mean_landing_error_m:.2f}m"
        self._progress.update(
            self._task_id,
            completed=done,
            total=total,
            description=f"{self._label} [{done}/{total}] d={outcome.probe.target_distance_m:.1f}m {err_str}",
        )


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_kick_probe_arg_parser()
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    console = Console(quiet=bool(args.quiet))

    try:
        envelope_path = _resolve_envelope_path(args.envelope)
        envelope = KickEnvelope.load(envelope_path)
        (
            kick_config,
            settle_walk_config,
            robot_xml,
            vision_config,
            stance,
            fall_criteria,
            noise_config,
            sweep_config,
        ) = _resolve_runtime_configs(args, envelope, envelope_path)
    except (FileNotFoundError, ValueError) as exc:
        console.print(f"[red]Error:[/red] {exc}")
        return 2

    sampling = cast(ProbeSamplingMode, str(args.sampling))
    backend = cast(ProbeModeName, str(args.backend))
    ball_x_range = None if args.ball_x_range is None else (float(args.ball_x_range[0]), float(args.ball_x_range[1]))
    ball_y_range = None if args.ball_y_range is None else (float(args.ball_y_range[0]), float(args.ball_y_range[1]))

    try:
        probes = sample_random_kick_probes(
            envelope,
            int(args.num_probes),
            seed=int(args.seed),
            sampling=sampling,
            min_distance_m=args.min_distance,
            max_distance_m=args.max_distance,
            max_target_angle_deg=float(args.max_target_angle_deg),
            ball_x_range=ball_x_range,
            ball_y_range=ball_y_range,
        )
    except ValueError as exc:
        console.print(f"[red]Error sampling probes:[/red] {exc}")
        return 2

    console.print(
        f"Loaded [bold]{envelope_path}[/bold] "
        f"({envelope.num_valid_scenarios}/{envelope.num_total_scenarios} valid scenarios) -> "
        f"sampled [bold]{len(probes)}[/bold] random off-grid probes "
        f"(backend={backend}, sampling={sampling}, seed={args.seed}, trials={sweep_config.trials_per_scenario})."
    )

    headless_result: KickProbeEvaluationResult | None = None
    vision_result: KickProbeEvaluationResult | None = None
    comparison: KickTransferComparison | None = None

    if backend in ("headless", "both"):
        if args.quiet:
            headless_result = evaluate_probes_headless(
                probes,
                kick_config,
                envelope_path=envelope_path,
                stance=stance,
                settle_walk_config=settle_walk_config,
                fall_criteria=fall_criteria,
                noise_config=noise_config,
                sweep_config=sweep_config,
                robot_xml_path=robot_xml,
                sampling=sampling,
            )
        else:
            with Progress(
                SpinnerColumn(),
                TextColumn("[progress.description]{task.description}"),
                BarColumn(),
                TextColumn("{task.percentage:>3.0f}%"),
                TimeElapsedColumn(),
                console=console,
            ) as progress:
                tid = progress.add_task(f"Headless probes [0/{len(probes)}]", total=len(probes))
                headless_result = evaluate_probes_headless(
                    probes,
                    kick_config,
                    envelope_path=envelope_path,
                    stance=stance,
                    settle_walk_config=settle_walk_config,
                    fall_criteria=fall_criteria,
                    noise_config=noise_config,
                    sweep_config=sweep_config,
                    robot_xml_path=robot_xml,
                    sampling=sampling,
                    progress_callback=_ProgressUpdater(progress, tid, "Headless"),
                )
        if not args.quiet:
            print_probe_summary(headless_result, console=console)

    if backend in ("vision", "both"):
        vision_sweep = KickSweepConfig(
            max_duration=sweep_config.max_duration,
            post_kick_duration=sweep_config.post_kick_duration,
            kick_speed_threshold=sweep_config.kick_speed_threshold,
            trials_per_scenario=sweep_config.trials_per_scenario,
            base_seed=sweep_config.base_seed,
            workers=1,
        )
        use_perceived = not bool(args.command_from_gt_ball)
        if args.quiet:
            vision_result = evaluate_probes_vision(
                probes,
                envelope,
                kick_config,
                envelope_path=envelope_path,
                vision_config=vision_config,
                stance=stance,
                settle_walk_config=settle_walk_config,
                fall_criteria=fall_criteria,
                noise_config=noise_config,
                sweep_config=vision_sweep,
                robot_xml_path=robot_xml,
                command_from_perceived_ball=use_perceived,
                sampling=sampling,
            )
        else:
            with Progress(
                SpinnerColumn(),
                TextColumn("[progress.description]{task.description}"),
                BarColumn(),
                TextColumn("{task.percentage:>3.0f}%"),
                TimeElapsedColumn(),
                console=console,
            ) as progress:
                tid = progress.add_task(f"Vision probes [0/{len(probes)}]", total=len(probes))
                vision_result = evaluate_probes_vision(
                    probes,
                    envelope,
                    kick_config,
                    envelope_path=envelope_path,
                    vision_config=vision_config,
                    stance=stance,
                    settle_walk_config=settle_walk_config,
                    fall_criteria=fall_criteria,
                    noise_config=noise_config,
                    sweep_config=vision_sweep,
                    robot_xml_path=robot_xml,
                    command_from_perceived_ball=use_perceived,
                    sampling=sampling,
                    progress_callback=_ProgressUpdater(progress, tid, "Vision"),
                )
        if not args.quiet:
            print_probe_summary(vision_result, console=console)

    if headless_result is not None and vision_result is not None:
        comparison = compare_headless_vs_vision_probes(headless_result, vision_result)
        if not args.quiet:
            print_transfer_comparison(comparison, console=console)

    if args.output_dir is not None:
        out_dir = Path(args.output_dir).expanduser().resolve()
        out_dir.mkdir(parents=True, exist_ok=True)
        written: list[Path] = []
        if comparison is not None and headless_result is not None and vision_result is not None:
            written.append(save_probe_json(headless_result, out_dir / "probe_results_headless.json"))
            written.append(save_probe_csv(headless_result, out_dir / "probes_headless.csv"))
            written.append(save_probe_json(vision_result, out_dir / "probe_results_vision.json"))
            written.append(save_probe_csv(vision_result, out_dir / "probes_vision.csv"))
            written.append(save_transfer_json(comparison, out_dir / "transfer_comparison.json"))
            if not args.no_plots:
                written.extend(save_probe_plots(headless_result, out_dir, comparison=comparison))
        else:
            single = headless_result if headless_result is not None else vision_result
            assert single is not None
            written.append(save_probe_json(single, out_dir / f"probe_results_{single.backend}.json"))
            written.append(save_probe_csv(single, out_dir / f"probes_{single.backend}.csv"))
            if not args.no_plots:
                written.extend(save_probe_plots(single, out_dir))
        if not args.quiet:
            console.print(f"Saved {len(written)} artifact(s) to [bold]{out_dir}[/bold].")

    if args.notify:
        title = "Kick envelope probe validation finished"
        if comparison is not None:
            body = (
                f"{len(probes)} paired probes: headless med={comparison.headless.overall.median_landing_error_m}, "
                f"vision med={comparison.vision.overall.median_landing_error_m}"
            )
        else:
            single_res = headless_result if headless_result is not None else vision_result
            assert single_res is not None
            body = f"{len(probes)} {single_res.backend} probes completed in {single_res.elapsed_wall_sec:.1f}s"
        send_desktop_notification(title, body)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
