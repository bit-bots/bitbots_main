"""CLI entry point for measuring the stable cmd_vel range and achieved velocity of an RL walk model."""

from __future__ import annotations

import argparse
import os
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any, cast

from rich.console import Console

from bitbots_rl_motion.evaluation.envelope import ENVELOPE_FILENAME, ValidityCriteria
from bitbots_rl_motion.evaluation.kick_sweep import parse_float_spec
from bitbots_rl_motion.evaluation.policy import (
    SUPPORTED_POLICY_TYPES,
    PolicyType,
    load_walk_policy_config,
)
from bitbots_rl_motion.evaluation.reporting import (
    print_summary,
    save_plots,
)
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
    load_status_file,
    noise_config_from_dict,
    ray_spec_from_dict,
    send_desktop_notification,
    stance_from_dict,
)
from bitbots_rl_motion.evaluation.sweep import (
    PresetName,
    RayResult,
    RaySpec,
    SweepConfig,
    build_ray_preset,
    parse_custom_ray,
    run_walk_range_benchmark,
)

# Default gyro noise matching bitbots_mujoco_sim Simulation parameters.
SIM_DEFAULT_GYRO_NOISE = 0.005
_USE_OUTPUT_DIR = "__USE_OUTPUT_DIR__"
_NEGATIVE_SPEC_OPTIONS = frozenset({"--ray", "--theta-values"})


def _normalize_negative_ray_args(argv: Sequence[str]) -> list[str]:
    """Rewrite `--opt -val` to `--opt=-val` so argparse does not mistake negative rays/ranges for flags."""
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


def build_arg_parser() -> argparse.ArgumentParser:
    default_workers = min(4, os.cpu_count() or 1)

    parser = argparse.ArgumentParser(
        prog="measure_walk_range",
        description=(
            "Systematically vary cmd_vel in headless MuJoCo starting from a settled stance "
            "to measure the stable command range and actual achieved velocity of an RL walk policy."
        ),
    )

    policy_group = parser.add_argument_group("policy and robot")
    policy_group.add_argument(
        "--config",
        type=Path,
        default=None,
        help="Path to walk policy ROS parameter YAML (defaults to bitbots_rl_motion piplus_amp_walk_model.yaml).",
    )
    policy_group.add_argument(
        "--model",
        type=Path,
        default=None,
        help="Optional path to an ONNX model file overriding the YAML 'model' field.",
    )
    policy_group.add_argument(
        "--policy-type",
        choices=SUPPORTED_POLICY_TYPES,
        default=None,
        help="Policy node type (auto-detected from the YAML top-level key when omitted).",
    )
    policy_group.add_argument(
        "--robot-xml",
        type=Path,
        default=None,
        help="Optional path to robot MuJoCo XML (defaults to pi_plus.xml from bitbots_mujoco_sim).",
    )
    policy_group.add_argument(
        "--clip-command",
        action="store_true",
        default=None,
        help=(
            "Clip swept cmd_vel to the policy YAML command.min/max limits (for policies that define them, "
            "such as piplus_amp_walk_node). Disabled by default so the full policy range can be measured."
        ),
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
        help="Seconds to run the walk policy at --settle-cmd so the gait settles (default: 2.0).",
    )
    stance_group.add_argument(
        "--settle-cmd",
        type=float,
        nargs=3,
        metavar=("VX", "VY", "VTHETA"),
        default=None,
        help="cmd_vel applied while settling the walk before sweeps (default: 0 0 0).",
    )
    stance_group.add_argument(
        "--hold-duration",
        type=float,
        default=None,
        help="Optional static hold duration before enabling the walk policy during settling (default: 0.0).",
    )

    sweep_group = parser.add_argument_group("cmd_vel sweep")
    sweep_group.add_argument(
        "--preset",
        choices=("axes", "planar", "planar_only", "turning_walk", "envelope", "all"),
        default=None,
        help=(
            "Ray preset to sweep (default: 'planar', or 'envelope' when --theta-values is passed, "
            "unless --ray or --resume is given without --preset)."
        ),
    )
    sweep_group.add_argument(
        "--theta-values",
        type=str,
        default=None,
        help=(
            "Yaw rate slices in rad/s for '--preset envelope' as 'v1,v2,...' or 'start:stop:step' "
            "(default: -3.0:3.0:0.5)."
        ),
    )
    sweep_group.add_argument(
        "--ray",
        action="append",
        default=[],
        metavar="[NAME:]DX,DY,DZ",
        help="Custom cmd_vel ray direction (repeatable). Combined with --preset if both are provided.",
    )
    sweep_group.add_argument(
        "--planar-angles",
        type=int,
        default=16,
        help="Number of evenly spaced polar angles for planar presets (default: 16).",
    )
    sweep_group.add_argument(
        "--linear-max",
        type=float,
        default=3.0,
        help="Upper search bound for linear rays in m/s (default: 3.0).",
    )
    sweep_group.add_argument(
        "--linear-step",
        type=float,
        default=0.1,
        help="Coarse outward step for linear rays in m/s (default: 0.1).",
    )
    sweep_group.add_argument(
        "--linear-tol",
        type=float,
        default=0.02,
        help="Binary search resolution for linear rays in m/s (default: 0.02).",
    )
    sweep_group.add_argument(
        "--angular-max",
        type=float,
        default=5.0,
        help="Upper search bound for angular rays in rad/s (default: 5.0).",
    )
    sweep_group.add_argument(
        "--angular-step",
        type=float,
        default=0.25,
        help="Coarse outward step for angular rays in rad/s (default: 0.25).",
    )
    sweep_group.add_argument(
        "--angular-tol",
        type=float,
        default=0.05,
        help="Binary search resolution for angular rays in rad/s (default: 0.05).",
    )
    sweep_group.add_argument(
        "--eval-duration",
        type=float,
        default=None,
        help="Total simulation duration per cmd_vel trial in seconds (default: 4.0).",
    )
    sweep_group.add_argument(
        "--warmup-duration",
        type=float,
        default=None,
        help="Initial acceleration window discarded before averaging velocity in seconds (default: 1.5).",
    )
    sweep_group.add_argument(
        "--trials",
        type=int,
        default=None,
        help="Number of rollouts per cmd_vel point (useful with sensor noise; default: 1).",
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
        help=f"Parallel worker processes across rays (default: {default_workers}).",
    )
    sweep_group.add_argument(
        "--max-worker-rss-mb",
        type=float,
        default=2048.0,
        help=(
            "Per-worker RSS memory limit in MiB; a worker reaching this limit is restarted cleanly "
            "between rays (<= 0 disables the watchdog; default: 2048)."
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

    validity_group = parser.add_argument_group("valid envelope tracking criteria")
    validity_group.add_argument(
        "--valid-linear-atol",
        type=float,
        default=None,
        help="Absolute linear velocity tracking tolerance in m/s (default: 0.20).",
    )
    validity_group.add_argument(
        "--valid-linear-rtol",
        type=float,
        default=None,
        help="Relative linear velocity tracking tolerance as a fraction of commanded speed (default: 0.20).",
    )
    validity_group.add_argument(
        "--valid-angular-atol",
        type=float,
        default=None,
        help="Absolute yaw rate tracking tolerance in rad/s (default: 0.25).",
    )
    validity_group.add_argument(
        "--valid-angular-rtol",
        type=float,
        default=None,
        help="Relative yaw rate tracking tolerance as a fraction of commanded yaw rate (default: 0.20).",
    )
    validity_group.add_argument(
        "--valid-min-survival",
        type=float,
        default=None,
        help="Minimum trial survival rate in (0, 1] required for a point to be valid (default: 1.0).",
    )

    out_group = parser.add_argument_group("output and resumability")
    out_group.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=None,
        help="Directory to write status.json, results.json, walk_envelope.json, CSVs, and plots.",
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
            "(omit DIR when also passing -o/--output-dir). Additional --preset or --ray arguments may be added."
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
        help="Suppress per-ray progress messages.",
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


def _resolve_walk_run_inputs(
    args: argparse.Namespace,
    target_dir: Path | None,
    resuming: bool,
) -> tuple[Any, Path | None, StanceSpec, FallCriteria, NoiseConfig, SweepConfig, list[RaySpec]]:
    existing_status: dict[str, Any] | None = None
    if resuming:
        assert target_dir is not None
        existing_status = load_status_file(target_dir)
        if existing_status["kind"] != "walk":
            raise ConflictingStatusError(
                f"Cannot resume walk evaluation from {target_dir}: status.json has kind '{existing_status['kind']}'."
            )

    bp = existing_status["base_parameters"] if existing_status is not None else None

    config_path = args.config if args.config is not None else (Path(bp["config_path"]) if bp is not None else None)
    model_path = args.model if args.model is not None else (Path(bp["model_path"]) if bp is not None else None)
    policy_type = (
        cast(PolicyType, args.policy_type)
        if args.policy_type is not None
        else (cast(PolicyType, bp["policy_type"]) if bp is not None else None)
    )
    robot_xml = (
        args.robot_xml if args.robot_xml is not None else (Path(bp["robot_xml_path"]) if bp is not None else None)
    )
    policy_config = load_walk_policy_config(
        config_path=config_path,
        model_path=model_path,
        policy_type=policy_type,
    )

    if bp is not None:
        base_stance = stance_from_dict(bp["stance"])
        base_fall = fall_criteria_from_dict(bp["fall_criteria"])
        base_noise = noise_config_from_dict(bp["noise_config"])
        base_validity = (
            ValidityCriteria.from_dict(bp["validity_criteria"]) if "validity_criteria" in bp else ValidityCriteria()
        )
        eval_duration = float(bp["eval_duration"]) if args.eval_duration is None else args.eval_duration
        warmup_duration = float(bp["warmup_duration"]) if args.warmup_duration is None else args.warmup_duration
        trials = int(bp["trials_per_point"]) if args.trials is None else args.trials
        seed = int(bp["base_seed"]) if args.seed is None else args.seed
        clip_command = bool(bp["clip_command"]) if args.clip_command is None else bool(args.clip_command)
    else:
        base_stance = StanceSpec()
        base_fall = FallCriteria()
        base_noise = NoiseConfig()
        base_validity = ValidityCriteria()
        eval_duration = 4.0 if args.eval_duration is None else args.eval_duration
        warmup_duration = 1.5 if args.warmup_duration is None else args.warmup_duration
        trials = 1 if args.trials is None else args.trials
        seed = 0 if args.seed is None else args.seed
        clip_command = False if args.clip_command is None else bool(args.clip_command)

    stance = StanceSpec(
        name=base_stance.name if args.stance is None else args.stance,
        settle_duration=base_stance.settle_duration if args.settle_duration is None else args.settle_duration,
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
    validity_criteria = ValidityCriteria(
        linear_atol=base_validity.linear_atol if args.valid_linear_atol is None else args.valid_linear_atol,
        linear_rtol=base_validity.linear_rtol if args.valid_linear_rtol is None else args.valid_linear_rtol,
        angular_atol=base_validity.angular_atol if args.valid_angular_atol is None else args.valid_angular_atol,
        angular_rtol=base_validity.angular_rtol if args.valid_angular_rtol is None else args.valid_angular_rtol,
        min_survival_rate=(
            base_validity.min_survival_rate if args.valid_min_survival is None else args.valid_min_survival
        ),
    )
    sweep_config = SweepConfig(
        eval_duration=eval_duration,
        warmup_duration=warmup_duration,
        trials_per_point=trials,
        base_seed=seed,
        workers=args.workers,
        clip_command=clip_command,
        validity_criteria=validity_criteria,
        max_worker_rss_mb=(None if args.max_worker_rss_mb <= 0.0 else float(args.max_worker_rss_mb)),
    )

    theta_values = parse_float_spec(args.theta_values) if args.theta_values is not None else None

    rays: list[RaySpec] = []
    if existing_status is not None:
        rays.extend(ray_spec_from_dict(r) for r in existing_status["requested_scenarios"])
        extra_preset: PresetName | None = None
        if args.preset is not None:
            extra_preset = cast(PresetName, args.preset)
        elif theta_values is not None:
            extra_preset = "envelope"
        if extra_preset is not None:
            added_rays = build_ray_preset(
                extra_preset,
                linear_max=args.linear_max,
                linear_step=args.linear_step,
                linear_tol=args.linear_tol,
                angular_max=args.angular_max,
                angular_step=args.angular_step,
                angular_tol=args.angular_tol,
                planar_angles=args.planar_angles,
                theta_values=theta_values,
            )
            # When extending an existing run with --theta-values alone, only append the requested
            # planar theta slices so users do not have to repeat --angular-* flags for +-vtheta.
            if args.preset is None and theta_values is not None:
                added_rays = [r for r in added_rays if r.is_planar_slice]
            rays.extend(added_rays)
    elif args.preset is not None or theta_values is not None or not args.ray:
        default_preset: PresetName = "envelope" if theta_values is not None else "planar"
        preset_name = cast(PresetName, args.preset or default_preset)
        rays.extend(
            build_ray_preset(
                preset_name,
                linear_max=args.linear_max,
                linear_step=args.linear_step,
                linear_tol=args.linear_tol,
                angular_max=args.angular_max,
                angular_step=args.angular_step,
                angular_tol=args.angular_tol,
                planar_angles=args.planar_angles,
                theta_values=theta_values,
            )
        )

    for raw_ray in args.ray:
        rays.append(
            parse_custom_ray(
                raw_ray,
                linear_max=args.linear_max,
                linear_step=args.linear_step,
                linear_tol=args.linear_tol,
                angular_max=args.angular_max,
                angular_step=args.angular_step,
                angular_tol=args.angular_tol,
            )
        )

    return policy_config, robot_xml, stance, fall_criteria, noise_config, sweep_config, rays


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    raw_argv = sys.argv[1:] if argv is None else argv
    args = parser.parse_args(_normalize_negative_ray_args(raw_argv))
    console = Console()
    err_console = Console(stderr=True)

    try:
        target_dir, resuming = _resolve_target_dir(args)
        policy_config, robot_xml, stance, fall_criteria, noise_config, sweep_config, rays = _resolve_walk_run_inputs(
            args, target_dir, resuming
        )
    except (ValueError, FileNotFoundError, ConflictingStatusError, CorruptStatusError) as exc:
        err_console.print(f"[bold red]Error:[/bold red] {exc}")
        return 2

    def _on_progress(done: int, total: int, ray_res: RayResult) -> None:
        if args.quiet:
            return
        prefix = ">=" if ray_res.hit_max_bound else ""
        peak = f"{ray_res.peak_achieved_speed:+.2f}" if ray_res.peak_achieved_speed is not None else "n/a"
        console.print(
            f"  [{done}/{total}] {ray_res.ray.name:18s} "
            f"max_valid={ray_res.max_valid_magnitude:.2f} {ray_res.ray.units:5s} "
            f"max_stable={prefix}{ray_res.max_stable_magnitude:.2f} {ray_res.ray.units:5s} "
            f"peak_actual={peak}"
        )

    if not args.quiet:
        verb = "Resuming" if resuming else "Starting"
        console.print(
            f"{verb} walk evaluation: stance '{stance.name}' (settle {stance.settle_duration:.1f}s), "
            f"{len(rays)} requested ray(s), model {policy_config.model_path.name}..."
        )

    try:
        result = run_walk_range_benchmark(
            policy_config=policy_config,
            rays=rays,
            stance=stance,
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
                f"Resume with: ros2 run bitbots_rl_motion measure_walk_range --resume {target_dir}"
            )
        return 130

    print_summary(result, console=console)

    if target_dir is not None:
        status_path = target_dir / STATUS_FILENAME
        json_path = target_dir / "results.json"
        envelope_path = target_dir / ENVELOPE_FILENAME
        summary_csv = target_dir / "summary.csv"
        samples_csv = target_dir / "samples.csv"
        saved_lines = [
            f"  - {status_path}",
            f"  - {json_path}",
            *([] if not envelope_path.is_file() else [f"  - {envelope_path}"]),
            f"  - {summary_csv}",
            f"  - {samples_csv}",
        ]
        console.print("\nSaved data to:\n" + "\n".join(saved_lines))
        if not args.no_plots:
            plot_paths = save_plots(result, target_dir)
            for p in plot_paths:
                console.print(f"  - {p}")

    if args.notify:
        location = f" Saved to {target_dir}." if target_dir is not None else ""
        sent = send_desktop_notification(
            title=f"Walk evaluation finished ({policy_config.model_path.name})",
            body=f"{len(result.rays)} rays completed in {result.elapsed_wall_sec:.1f}s.{location}",
        )
        if not sent:
            err_console.print("[yellow]Warning:[/yellow] Could not send desktop notification via 'notify-send'.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
