"""CLI entry point for measuring the stable cmd_vel range and achieved velocity of an RL walk model."""

from __future__ import annotations

import argparse
import os
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import cast

from rich.console import Console

from bitbots_rl_motion.evaluation.policy import (
    SUPPORTED_POLICY_TYPES,
    PolicyType,
    load_walk_policy_config,
)
from bitbots_rl_motion.evaluation.reporting import (
    print_summary,
    save_csvs,
    save_json,
    save_plots,
)
from bitbots_rl_motion.evaluation.simulator import (
    FallCriteria,
    NoiseConfig,
    StanceSpec,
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
        help=(
            "Clip swept cmd_vel to the policy YAML command.min/max limits (for policies that define them, "
            "such as piplus_amp_walk_node). Disabled by default so the full policy range can be measured."
        ),
    )

    stance_group = parser.add_argument_group("starting stance")
    stance_group.add_argument(
        "--stance",
        type=str,
        default="walkready",
        help="Starting stance: 'walkready', 'policy_walkready', or path to a Bit-Bots animation JSON (default: walkready).",
    )
    stance_group.add_argument(
        "--settle-duration",
        type=float,
        default=2.0,
        help="Seconds to run the walk policy at --settle-cmd so the gait settles (default: 2.0).",
    )
    stance_group.add_argument(
        "--settle-cmd",
        type=float,
        nargs=3,
        metavar=("VX", "VY", "VTHETA"),
        default=(0.0, 0.0, 0.0),
        help="cmd_vel applied while settling the walk before sweeps (default: 0 0 0).",
    )
    stance_group.add_argument(
        "--hold-duration",
        type=float,
        default=0.0,
        help="Optional static hold duration before enabling the walk policy during settling (default: 0.0).",
    )

    sweep_group = parser.add_argument_group("cmd_vel sweep")
    sweep_group.add_argument(
        "--preset",
        choices=("axes", "planar", "planar_only", "turning_walk", "all"),
        default=None,
        help="Ray preset to sweep (default: 'planar' unless --ray is given without --preset).",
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
        default=4.0,
        help="Total simulation duration per cmd_vel trial in seconds (default: 4.0).",
    )
    sweep_group.add_argument(
        "--warmup-duration",
        type=float,
        default=1.5,
        help="Initial acceleration window discarded before averaging velocity in seconds (default: 1.5).",
    )
    sweep_group.add_argument(
        "--trials",
        type=int,
        default=1,
        help="Number of rollouts per cmd_vel point (useful with sensor noise; default: 1).",
    )
    sweep_group.add_argument(
        "--seed",
        type=int,
        default=0,
        help="Base RNG seed for sensor noise (default: 0).",
    )
    sweep_group.add_argument(
        "--workers",
        type=int,
        default=default_workers,
        help=f"Parallel worker processes across rays (default: {default_workers}).",
    )

    fall_group = parser.add_argument_group("fall detection and sensor noise")
    fall_group.add_argument(
        "--max-tilt-deg",
        type=float,
        default=55.0,
        help="Maximum torso tilt angle from upright before declaring a fall (default: 55.0 deg).",
    )
    fall_group.add_argument(
        "--min-base-height",
        type=float,
        default=0.20,
        help="Minimum base_link height in meters before declaring a fall (default: 0.20 m).",
    )
    fall_group.add_argument(
        "--no-body-contact-check",
        action="store_true",
        help="Disable declaring a fall when non-foot links touch the ground.",
    )
    fall_group.add_argument(
        "--sim-noise",
        action="store_true",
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
        default=0.0,
        help="Orientation quaternion Gaussian noise stddev (default: 0.0).",
    )

    out_group = parser.add_argument_group("output")
    out_group.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=None,
        help="Directory to write results.json, summary.csv, samples.csv, and plots.",
    )
    out_group.add_argument(
        "--no-plots",
        action="store_true",
        help="Skip generating matplotlib PNG plots when --output-dir is specified.",
    )
    out_group.add_argument(
        "-q",
        "--quiet",
        action="store_true",
        help="Suppress per-ray progress messages.",
    )

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    console = Console()

    policy_config = load_walk_policy_config(
        config_path=args.config,
        model_path=args.model,
        policy_type=cast(PolicyType | None, args.policy_type),
    )

    rays: list[RaySpec] = []
    if args.preset is not None or not args.ray:
        preset_name = cast(PresetName, args.preset or "planar")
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

    gyro_noise = args.gyro_noise
    if gyro_noise is None:
        gyro_noise = SIM_DEFAULT_GYRO_NOISE if args.sim_noise else 0.0

    stance = StanceSpec(
        name=args.stance,
        settle_duration=args.settle_duration,
        settle_cmd_vel=(float(args.settle_cmd[0]), float(args.settle_cmd[1]), float(args.settle_cmd[2])),
        hold_duration=args.hold_duration,
    )
    fall_criteria = FallCriteria(
        max_tilt_deg=args.max_tilt_deg,
        min_base_height=args.min_base_height,
        detect_non_foot_contact=not args.no_body_contact_check,
    )
    noise_config = NoiseConfig(
        gyro_gaussian_stddev=gyro_noise,
        orientation_gaussian_stddev=args.orientation_noise,
        seed=args.seed,
    )
    sweep_config = SweepConfig(
        eval_duration=args.eval_duration,
        warmup_duration=args.warmup_duration,
        trials_per_point=args.trials,
        base_seed=args.seed,
        workers=args.workers,
        clip_command=args.clip_command,
    )

    def _on_progress(done: int, total: int, ray_res: RayResult) -> None:
        if args.quiet:
            return
        prefix = ">=" if ray_res.hit_max_bound else ""
        peak = f"{ray_res.peak_achieved_speed:+.2f}" if ray_res.peak_achieved_speed is not None else "n/a"
        console.print(
            f"  [{done}/{total}] {ray_res.ray.name:12s} "
            f"max_stable={prefix}{ray_res.max_stable_magnitude:.2f} {ray_res.ray.units:5s} "
            f"peak_actual={peak}"
        )

    if not args.quiet:
        console.print(
            f"Preparing stance '{stance.name}' (settle {stance.settle_duration:.1f}s) "
            f"and sweeping {len(rays)} ray(s) using {policy_config.model_path.name}..."
        )

    result = run_walk_range_benchmark(
        policy_config=policy_config,
        rays=rays,
        stance=stance,
        fall_criteria=fall_criteria,
        noise_config=noise_config,
        sweep_config=sweep_config,
        robot_xml_path=args.robot_xml,
        progress_callback=_on_progress,
    )

    print_summary(result, console=console)

    if args.output_dir is not None:
        out_dir = args.output_dir.expanduser().resolve()
        json_path = save_json(result, out_dir / "results.json")
        summary_csv, samples_csv = save_csvs(result, out_dir)
        console.print(f"\nSaved data to:\n  - {json_path}\n  - {summary_csv}\n  - {samples_csv}")
        if not args.no_plots:
            plot_paths = save_plots(result, out_dir)
            for p in plot_paths:
                console.print(f"  - {p}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
