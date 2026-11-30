"""CLI entry point for systematically evaluating RL kick policies across ball position, angle, and strength."""

from __future__ import annotations

import argparse
import os
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any, cast

from rich.console import Console

from bitbots_rl_motion.evaluation.cli import SIM_DEFAULT_GYRO_NOISE
from bitbots_rl_motion.evaluation.kick_envelope import KickEnvelope, KickValidityCriteria
from bitbots_rl_motion.evaluation.kick_policy import (
    SUPPORTED_KICK_POLICY_TYPES,
    KickPolicyConfig,
    KickPolicyType,
    load_kick_policy_config,
)
from bitbots_rl_motion.evaluation.kick_reporting import (
    print_kick_envelope_summary,
    print_kick_summary,
    save_kick_envelope,
    save_kick_envelope_plots,
    save_kick_plots,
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
    KickScenarioSummary,
    KickSweepConfig,
    build_kick_preset,
    parse_float_spec,
    run_kick_benchmark,
)
from bitbots_rl_motion.evaluation.policy import WalkPolicyConfig, load_walk_policy_config
from bitbots_rl_motion.evaluation.simulator import (
    FallCriteria,
    NoiseConfig,
    StanceSpec,
)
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
)

_USE_OUTPUT_DIR = "__USE_OUTPUT_DIR__"
_NEGATIVE_SPEC_OPTIONS = frozenset({"--ball-x", "--ball-y", "--angles", "--strengths"})


def _normalize_negative_spec_args(argv: Sequence[str]) -> list[str]:
    """Rewrite `--opt -val` to `--opt=-val` for range/list options whose values may start with '-'."""
    out: list[str] = []
    i = 0
    while i < len(argv):
        tok = argv[i]
        if tok in _NEGATIVE_SPEC_OPTIONS and i + 1 < len(argv):
            nxt = argv[i + 1]
            if len(nxt) >= 2 and nxt[0] == "-" and (nxt[1].isdigit() or nxt[1] == "."):
                out.append(f"{tok}={nxt}")
                i += 2
                continue
        out.append(tok)
        i += 1
    return out


def build_kick_arg_parser() -> argparse.ArgumentParser:
    default_workers = min(4, os.cpu_count() or 1)

    parser = argparse.ArgumentParser(
        prog="measure_kick_range",
        description=(
            "Systematically vary relative starting ball position, kick angle, and kick strength "
            "in headless MuJoCo to measure kick success, ball speed, angular accuracy, and balance."
        ),
    )

    policy_group = parser.add_argument_group("policy and robot")
    policy_group.add_argument(
        "--config",
        type=Path,
        default=None,
        help="Path to kick policy ROS parameter YAML (defaults to bitbots_rl_motion piplus_amp_kick_model.yaml).",
    )
    policy_group.add_argument(
        "--model",
        type=Path,
        default=None,
        help="Optional path to an ONNX kick model file overriding the YAML 'model' field.",
    )
    policy_group.add_argument(
        "--policy-type",
        choices=SUPPORTED_KICK_POLICY_TYPES,
        default=None,
        help="Kick policy node type (auto-detected from the YAML top-level key when omitted).",
    )
    policy_group.add_argument(
        "--robot-xml",
        type=Path,
        default=None,
        help="Optional path to robot MuJoCo XML (defaults to pi_plus.xml from bitbots_mujoco_sim).",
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
        help="Relative ball X positions in meters as 'v1,v2,...' or 'start:stop:step' (default: 0.20..0.80).",
    )
    sweep_group.add_argument(
        "--ball-y",
        type=str,
        default=None,
        help="Relative ball Y positions in meters as 'v1,v2,...' or 'start:stop:step' (default: -0.30..0.30).",
    )
    sweep_group.add_argument(
        "--angles",
        type=str,
        default=None,
        help="Commanded kick angles in degrees as 'v1,v2,...' or 'start:stop:step' (default: -150:180:30).",
    )
    sweep_group.add_argument(
        "--strengths",
        type=str,
        default=None,
        help="Commanded kick strengths in m/s as 'v1,v2,...' or 'start:stop:step' (default: 1.5..10.0).",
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
        help="Number of rollouts per scenario (useful with sensor noise; default: 1).",
    )
    sweep_group.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Base RNG seed for sensor noise (default: 0).",
    )
    sweep_group.add_argument(
        "--workers",
        type=int,
        default=default_workers,
        help=f"Parallel worker processes across scenarios (default: {default_workers}).",
    )
    sweep_group.add_argument(
        "--max-worker-rss-mb",
        type=float,
        default=2048.0,
        help=(
            "Per-worker RSS memory limit in MiB; a worker reaching this limit is restarted cleanly "
            "between scenarios (<= 0 disables the watchdog; default: 2048)."
        ),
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
        help="Enable default bitbots_mujoco_sim gyro Gaussian noise (0.005 rad/s).",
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


def _resolve_target_dir(args: argparse.Namespace) -> tuple[Path | None, bool]:
    if args.resume is None:
        return (None if args.output_dir is None else args.output_dir.expanduser().resolve()), False

    if args.resume == _USE_OUTPUT_DIR:
        if args.output_dir is None:
            raise ValueError("--resume requires a folder path (e.g. --resume DIR or --resume -o DIR).")
        return args.output_dir.expanduser().resolve(), True

    resume_dir = Path(args.resume).expanduser().resolve()
    if args.output_dir is not None and args.output_dir.expanduser().resolve() != resume_dir:
        raise ValueError(
            f"--resume ({resume_dir}) and --output-dir ({args.output_dir.expanduser().resolve()}) "
            "must refer to the same directory."
        )
    return resume_dir, True


def _resolve_kick_run_inputs(
    args: argparse.Namespace,
    target_dir: Path | None,
    resuming: bool,
) -> tuple[
    KickPolicyConfig,
    WalkPolicyConfig | None,
    Path | None,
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
        if existing_status["kind"] != "kick":
            raise ConflictingStatusError(
                f"Cannot resume kick evaluation from {target_dir}: status.json has kind '{existing_status['kind']}'."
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
        base_stance = StanceSpec(name="walkready", settle_duration=1.5)
        base_fall = FallCriteria()
        base_noise = NoiseConfig()
        max_duration = 4.0 if args.max_duration is None else args.max_duration
        post_kick_duration = 1.0 if args.post_kick_duration is None else args.post_kick_duration
        kick_speed_threshold = 0.5 if args.kick_speed_threshold is None else args.kick_speed_threshold
        trials = 1 if args.trials is None else args.trials
        seed = 0 if args.seed is None else args.seed
        saved_walk_cfg_path = None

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
        workers=args.workers,
        max_worker_rss_mb=(None if args.max_worker_rss_mb <= 0.0 else float(args.max_worker_rss_mb)),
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

    return kick_config, settle_walk_config, robot_xml, stance, fall_criteria, noise_config, sweep_config, scenarios


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_kick_arg_parser()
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
            stance,
            fall_criteria,
            noise_config,
            sweep_config,
            scenarios,
        ) = _resolve_kick_run_inputs(args, target_dir, resuming)
    except (ValueError, FileNotFoundError, ConflictingStatusError, CorruptStatusError) as exc:
        err_console.print(f"[bold red]Error:[/bold red] {exc}")
        return 2

    def _on_progress(done: int, total: int, summary: KickScenarioSummary) -> None:
        if args.quiet:
            return
        if done == total or done % min(max(1, total // 10), 50) == 0:
            sc = summary.scenario
            status = "OK" if summary.kick_succeeded else ("FELL" if not summary.survived else "NO_KICK")
            console.print(
                f"  [{done}/{total}] {sc.group:13s} "
                f"ball=({sc.ball_pos_rel[0]:.2f},{sc.ball_pos_rel[1]:+.2f}) "
                f"ang={sc.kick_angle_deg:+5.0f}° str={sc.kick_strength:4.1f} -> "
                f"{status:7s} v={summary.mean_peak_ball_speed:.2f} m/s"
            )

    if not args.quiet:
        verb = "Resuming" if resuming else "Starting"
        console.print(
            f"{verb} kick evaluation: stance '{stance.name}' (settle {stance.settle_duration:.1f}s), "
            f"{len(scenarios)} requested scenario(s), model {kick_config.model_path.name}..."
        )

    try:
        result = run_kick_benchmark(
            kick_config=kick_config,
            scenarios=scenarios,
            stance=stance,
            settle_walk_config=settle_walk_config,
            fall_criteria=fall_criteria,
            noise_config=noise_config,
            sweep_config=sweep_config,
            robot_xml_path=robot_xml,
            output_dir=target_dir,
            progress_callback=_on_progress,
        )
    except (ConflictingStatusError, CorruptStatusError, FileNotFoundError, ValueError) as exc:
        err_console.print(f"[bold red]Error:[/bold red] {exc}")
        return 2
    except KeyboardInterrupt:
        if target_dir is not None:
            err_console.print(
                f"\n[yellow]Interrupted.[/yellow] Partial progress saved to {target_dir / STATUS_FILENAME}. "
                f"Resume with: ros2 run bitbots_rl_motion measure_kick_range --resume {target_dir}"
            )
        return 130

    print_kick_summary(result, console=console)

    # Build KickEnvelope whenever the benchmark covers a 2D (angle x strength) command grid.
    unique_angles = {round(s.scenario.kick_angle_deg, 6) for s in result.scenarios}
    unique_strengths = {round(s.scenario.kick_strength, 6) for s in result.scenarios}
    envelope: KickEnvelope | None = None
    if len(unique_angles) >= 2 and len(unique_strengths) >= 2:
        criteria = KickValidityCriteria(
            min_survival_rate=float(args.valid_min_survival),
            min_kick_success_rate=float(args.valid_min_kick_success),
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
            plot_paths = save_kick_plots(result, target_dir)
            if envelope is not None:
                plot_paths.extend(save_kick_envelope_plots(envelope, target_dir))
            for p in plot_paths:
                console.print(f"  - {p}")

    if args.notify:
        location = f" Saved to {target_dir}." if target_dir is not None else ""
        sent = send_desktop_notification(
            title=f"Kick evaluation finished ({kick_config.model_path.name})",
            body=f"{len(result.scenarios)} scenarios completed in {result.elapsed_wall_sec:.1f}s.{location}",
        )
        if not sent:
            err_console.print("[yellow]Warning:[/yellow] Could not send desktop notification via 'notify-send'.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
