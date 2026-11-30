"""Terminal summary tables, JSON/CSV export, and headless matplotlib plotting for walk range results."""

from __future__ import annotations

import csv
import json
import math
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np
from matplotlib import cm, colormaps
from matplotlib import colors as mpl_colors
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

from bitbots_rl_motion.evaluation.envelope import (
    ENVELOPE_FILENAME,
    TeleopEnvelopeFit,
    ValidityCriteria,
    WalkEnvelope,
    fit_teleop_envelope,
)
from bitbots_rl_motion.evaluation.state import atomic_write_json, atomic_write_via_temp
from bitbots_rl_motion.evaluation.sweep import BenchmarkResult, RayResult


def _fmt_vec(vec: tuple[float, float, float] | None) -> str:
    if vec is None:
        return "—"
    return f"({vec[0]:+.2f}, {vec[1]:+.2f}, {vec[2]:+.2f})"


def _fmt_bound(mag: float, units: str, hit_bound: bool) -> str:
    prefix = ">=" if hit_bound else ""
    unit_suffix = "" if units == "mixed" else f" {units}"
    return f"{prefix}{mag:.2f}{unit_suffix}"


def _print_theta_slice_summary(result: BenchmarkResult, out: Console) -> None:
    """Render compact rotation + per-theta-slice valid envelope tables for multi-slice sweeps."""
    rot_rays = [
        r
        for r in result.rays
        if not r.ray.is_planar_slice
        and abs(r.ray.origin[0]) < 1e-9
        and abs(r.ray.origin[1]) < 1e-9
        and abs(r.ray.origin[2]) < 1e-9
        and abs(r.ray.direction[0]) < 1e-9
        and abs(r.ray.direction[1]) < 1e-9
    ]
    if rot_rays:
        rot_table = Table(title="Pure Yaw Rotation Range", show_header=True, header_style="bold cyan")
        rot_table.add_column("Ray", style="bold", no_wrap=True)
        rot_table.add_column("Max Valid", justify="right")
        rot_table.add_column("Max Stable", justify="right")
        rot_table.add_column("Peak Achieved", justify="right")
        rot_table.add_column("First Fall", justify="left")
        for ray_res in rot_rays:
            ray = ray_res.ray
            max_valid_str = f"{ray_res.max_valid_magnitude:.2f} {ray.units}"
            max_cmd_str = _fmt_bound(ray_res.max_stable_magnitude, ray.units, ray_res.hit_max_bound)
            peak_str = (
                f"{ray_res.peak_achieved_speed:+.2f} {ray.units} @ cmd={ray_res.cmd_magnitude_at_peak_achieved:.2f}"
                if ray_res.peak_achieved_speed is not None and ray_res.cmd_magnitude_at_peak_achieved is not None
                else "—"
            )
            if ray_res.first_fall_magnitude is not None:
                ttf = f"t={ray_res.first_fall_time:.2f}s" if ray_res.first_fall_time is not None else "t=?"
                fall_str = f"[red]{ray_res.first_fall_magnitude:.2f}[/red] ({ray_res.first_fall_reason}, {ttf})"
            else:
                fall_str = f"[green]none[/green] (up to {ray.max_bound:.2f})"
            rot_table.add_row(ray.name, max_valid_str, max_cmd_str, peak_str, fall_str)
        out.print(rot_table)

    slices_by_theta: dict[float, list[RayResult]] = {}
    for r in result.rays:
        if r.ray.is_planar_slice:
            slices_by_theta.setdefault(round(r.ray.slice_theta, 6), []).append(r)

    slice_table = Table(
        title="Valid Translational Envelope per Yaw Slice (m/s)",
        show_header=True,
        header_style="bold cyan",
    )
    slice_table.add_column("theta (rad/s)", justify="right", style="bold")
    slice_table.add_column("Origin Valid", justify="center")
    slice_table.add_column("+vx", justify="right")
    slice_table.add_column("-vx", justify="right")
    slice_table.add_column("+vy", justify="right")
    slice_table.add_column("-vy", justify="right")
    slice_table.add_column("Min R", justify="right")
    slice_table.add_column("Max R", justify="right")
    slice_table.add_column("Rays", justify="right")

    vc = result.sweep_config.validity_criteria
    for theta_val in sorted(slices_by_theta):
        rays_in_slice = slices_by_theta[theta_val]
        origin_ok = True
        for ray_res in rays_in_slice:
            zero_samples = [s for s in ray_res.samples if abs(s.magnitude) < 1e-9]
            if not zero_samples or not vc.is_valid(
                zero_samples[0].cmd_vel, zero_samples[0].actual_vel, zero_samples[0].survival_rate
            ):
                origin_ok = False
                break

        def _dir_val(target_deg: float, _rays: list[RayResult] = rays_in_slice) -> str:
            for rr in _rays:
                ang = rr.ray.planar_angle_deg
                if ang is not None and min(abs(ang - target_deg), 360.0 - abs(ang - target_deg)) < 1e-3:
                    return f"{rr.max_valid_magnitude:.2f}"
            return "—"

        radii = [rr.max_valid_magnitude for rr in rays_in_slice]
        slice_table.add_row(
            f"{theta_val:+.2f}",
            "[green]yes[/green]" if origin_ok else "[red]no[/red]",
            _dir_val(0.0),
            _dir_val(180.0),
            _dir_val(90.0),
            _dir_val(270.0),
            f"{min(radii):.2f}",
            f"{max(radii):.2f}",
            str(len(rays_in_slice)),
        )

    out.print(slice_table)


def _fit_teleop_from_result(result: BenchmarkResult) -> tuple[WalkEnvelope, TeleopEnvelopeFit] | None:
    try:
        envelope = WalkEnvelope.from_results_dict(result_to_dict(result))
        fit = fit_teleop_envelope(envelope)
    except ValueError:
        return None
    return envelope, fit


def _print_teleop_fit_summary(result: BenchmarkResult, out: Console) -> None:
    fitted = _fit_teleop_from_result(result)
    if fitted is None:
        return
    _, fit = fitted

    fit_table = Table(
        title="Fitted Teleop Envelope Parameters (Ellipse + Linear Turn Coupling)",
        show_header=True,
        header_style="bold cyan",
    )
    fit_table.add_column("Fit", style="bold", no_wrap=True)
    fit_table.add_column("vx_max (m/s)", justify="right")
    fit_table.add_column("vy_max (m/s)", justify="right")
    fit_table.add_column("w_max (rad/s)", justify="right")
    fit_table.add_column("turn_coupling", justify="right")
    fit_table.add_column("Mean Radius", justify="right")
    fit_table.add_column("RMSE (m/s)", justify="right")
    fit_table.add_column("Max Overshoot", justify="right")

    for label, params in (("Inscribed (100% valid)", fit.inscribed), ("Best Fit", fit.best_fit)):
        fit_table.add_row(
            label,
            f"{params.vx_max:.2f}",
            f"{params.vy_max:.2f}",
            f"{params.w_max:.2f}",
            f"{params.turn_coupling:.2f}",
            f"{params.mean_radius_coverage:.1%}",
            f"{params.rmse:.2f}",
            f"{params.max_overshoot:+.2f} m/s",
        )
    out.print(fit_table)


def print_summary(result: BenchmarkResult, console: Console | None = None) -> None:
    """Render a readable summary of the walk range benchmark to the terminal."""
    out = console or Console()
    vc = result.sweep_config.validity_criteria

    meta_lines = [
        f"[bold]Policy:[/bold] {result.policy_config.policy_type} ({result.policy_config.model_path.name})",
        f"[bold]Config:[/bold] {result.policy_config.config_path}",
        f"[bold]Stance:[/bold] {result.stance.name} "
        f"(settle={result.stance.settle_duration:.2f}s @ {result.stance.settle_cmd_vel}, "
        f"z={result.settled_base_z:.3f} m, tilt={result.settled_tilt_deg:.1f} deg)",
        f"[bold]Rollout:[/bold] eval={result.sweep_config.eval_duration:.2f}s, "
        f"warmup={result.sweep_config.warmup_duration:.2f}s, "
        f"trials/point={result.sweep_config.trials_per_point}, "
        f"elapsed={result.elapsed_wall_sec:.1f}s",
        f"[bold]Fall criteria:[/bold] tilt>{result.fall_criteria.max_tilt_deg:.1f} deg, "
        f"z<{result.fall_criteria.min_base_height:.2f} m, "
        f"body_contact={result.fall_criteria.detect_non_foot_contact}",
        f"[bold]Validity criteria:[/bold] "
        f"lin<={vc.linear_atol:.2f}+{vc.linear_rtol:.0%}|v| m/s, "
        f"ang<={vc.angular_atol:.2f}+{vc.angular_rtol:.0%}|w| rad/s, "
        f"surv>={vc.min_survival_rate:.0%}",
    ]
    if result.policy_config.amp_params is not None:
        amp = result.policy_config.amp_params
        clip_status = "enabled" if result.sweep_config.clip_command else "disabled (measuring raw policy)"
        meta_lines.append(
            f"[bold]Command clip:[/bold] {clip_status} "
            f"(YAML bounds: min={amp.command_min.tolist()}, max={amp.command_max.tolist()})"
        )
    out.print(Panel("\n".join(meta_lines), title="RL Walk Range Measurement", expand=False))

    distinct_thetas = {round(r.ray.slice_theta, 6) for r in result.rays if r.ray.is_planar_slice}
    if len(result.rays) > 30 and len(distinct_thetas) >= 2:
        _print_theta_slice_summary(result, out)
        _print_teleop_fit_summary(result, out)
        return

    table = Table(show_header=True, header_style="bold cyan")
    table.add_column("Ray", style="bold", no_wrap=True)
    table.add_column("Dir (vx,vy,vz)", justify="right")
    table.add_column("Max Valid", justify="right")
    table.add_column("Max Stable", justify="right")
    table.add_column("Actual @ Max", justify="right")
    table.add_column("Peak Achieved", justify="right")
    table.add_column("First Fall", justify="left")

    for ray_res in result.rays:
        ray = ray_res.ray
        unit_suffix = "" if ray.units == "mixed" else f" {ray.units}"
        max_valid_str = f"{ray_res.max_valid_magnitude:.2f}{unit_suffix}"
        max_cmd_str = _fmt_bound(ray_res.max_stable_magnitude, ray.units, ray_res.hit_max_bound)
        actual_max_str = _fmt_vec(ray_res.actual_vel_at_max_stable)

        if ray_res.peak_achieved_speed is not None and ray_res.cmd_magnitude_at_peak_achieved is not None:
            peak_str = (
                f"{ray_res.peak_achieved_speed:+.2f}{unit_suffix} @ cmd={ray_res.cmd_magnitude_at_peak_achieved:.2f}"
            )
        else:
            peak_str = "—"

        if ray_res.first_fall_magnitude is not None:
            ttf = f"t={ray_res.first_fall_time:.2f}s" if ray_res.first_fall_time is not None else "t=?"
            fall_str = f"[red]{ray_res.first_fall_magnitude:.2f}[/red] ({ray_res.first_fall_reason}, {ttf})"
        else:
            fall_str = f"[green]none[/green] (up to {ray.max_bound:.2f})"

        table.add_row(
            ray.name,
            _fmt_vec(ray.direction),
            max_valid_str,
            max_cmd_str,
            actual_max_str,
            peak_str,
            fall_str,
        )

    out.print(table)
    _print_teleop_fit_summary(result, out)


def result_to_dict(result: BenchmarkResult) -> dict[str, Any]:
    """Convert BenchmarkResult to a JSON-serializable dictionary."""
    return {
        "metadata": {
            "policy_type": result.policy_config.policy_type,
            "config_path": str(result.policy_config.config_path),
            "model_path": str(result.policy_config.model_path),
            "robot_xml_path": str(result.robot_xml_path),
            "control_dt": result.policy_config.control_dt,
            "use_phase": result.policy_config.use_phase,
            "gait_frequency": result.policy_config.gait_frequency,
            "amp_command_min": None
            if result.policy_config.amp_params is None
            else result.policy_config.amp_params.command_min.tolist(),
            "amp_command_max": None
            if result.policy_config.amp_params is None
            else result.policy_config.amp_params.command_max.tolist(),
            "elapsed_wall_sec": result.elapsed_wall_sec,
        },
        "stance": {
            "name": result.stance.name,
            "settle_duration": result.stance.settle_duration,
            "settle_cmd_vel": list(result.stance.settle_cmd_vel),
            "settle_stop_signal": result.stance.settle_stop_signal,
            "hold_duration": result.stance.hold_duration,
            "settled_base_z": result.settled_base_z,
            "settled_tilt_deg": result.settled_tilt_deg,
        },
        "fall_criteria": asdict(result.fall_criteria),
        "noise_config": asdict(result.noise_config),
        "sweep_config": asdict(result.sweep_config),
        "rays": [
            {
                "name": r.ray.name,
                "origin": list(r.ray.origin),
                "direction": list(r.ray.direction),
                "units": r.ray.units,
                "max_bound": r.ray.max_bound,
                "coarse_step": r.ray.coarse_step,
                "tolerance": r.ray.tolerance,
                "max_stable_magnitude": r.max_stable_magnitude,
                "max_stable_cmd_vel": list(r.max_stable_cmd_vel),
                "max_valid_magnitude": r.max_valid_magnitude,
                "max_valid_cmd_vel": list(r.max_valid_cmd_vel),
                "hit_max_bound": r.hit_max_bound,
                "actual_vel_at_max_stable": None
                if r.actual_vel_at_max_stable is None
                else list(r.actual_vel_at_max_stable),
                "projected_speed_at_max_stable": r.projected_speed_at_max_stable,
                "peak_achieved_speed": r.peak_achieved_speed,
                "cmd_magnitude_at_peak_achieved": r.cmd_magnitude_at_peak_achieved,
                "cmd_vel_at_peak_achieved": None
                if r.cmd_vel_at_peak_achieved is None
                else list(r.cmd_vel_at_peak_achieved),
                "actual_vel_at_peak_achieved": None
                if r.actual_vel_at_peak_achieved is None
                else list(r.actual_vel_at_peak_achieved),
                "first_fall_magnitude": r.first_fall_magnitude,
                "first_fall_reason": r.first_fall_reason,
                "first_fall_time": r.first_fall_time,
                "samples": [
                    {
                        "magnitude": s.magnitude,
                        "cmd_vel": list(s.cmd_vel),
                        "survived": s.survived,
                        "survival_rate": s.survival_rate,
                        "num_trials": s.num_trials,
                        "actual_vel": None if s.actual_vel is None else list(s.actual_vel),
                        "actual_vel_std": None if s.actual_vel_std is None else list(s.actual_vel_std),
                        "projected_actual_speed": s.projected_actual_speed,
                        "tracking_error": None if s.tracking_error is None else list(s.tracking_error),
                        "max_tilt_deg": s.max_tilt_deg,
                        "min_base_z": s.min_base_z,
                        "mean_base_z": s.mean_base_z,
                        "fall_reasons": list(s.fall_reasons),
                        "min_time_to_fall": s.min_time_to_fall,
                    }
                    for s in r.samples
                ],
            }
            for r in result.rays
        ],
    }


def save_json(result: BenchmarkResult, output_path: Path) -> Path:
    """Atomically write full structured benchmark results to JSON."""
    return atomic_write_json(output_path, result_to_dict(result))


def save_walk_envelope(result: BenchmarkResult, output_path: Path) -> Path | None:
    """Build and atomically write a `WalkEnvelope` JSON (including fitted teleop parameters) if planar rays exist."""
    try:
        envelope = WalkEnvelope.from_results_dict(result_to_dict(result))
    except ValueError:
        return None
    try:
        envelope.metadata["teleop_envelope_fit"] = fit_teleop_envelope(envelope).to_dict()
    except ValueError:
        pass
    return envelope.save(output_path)


def save_csvs(result: BenchmarkResult, output_dir: Path) -> tuple[Path, Path]:
    """Atomically write ray-level summary.csv and per-sample samples.csv."""
    output_dir.mkdir(parents=True, exist_ok=True)
    summary_path = output_dir / "summary.csv"
    samples_path = output_dir / "samples.csv"

    def _write_summary(tmp_path: Path) -> None:
        with open(tmp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "ray",
                    "origin_x",
                    "origin_y",
                    "origin_z",
                    "dir_x",
                    "dir_y",
                    "dir_z",
                    "units",
                    "max_valid_magnitude",
                    "max_valid_cmd_vx",
                    "max_valid_cmd_vy",
                    "max_valid_cmd_vtheta",
                    "max_stable_magnitude",
                    "hit_max_bound",
                    "max_stable_cmd_vx",
                    "max_stable_cmd_vy",
                    "max_stable_cmd_vtheta",
                    "actual_vx_at_max_stable",
                    "actual_vy_at_max_stable",
                    "actual_vtheta_at_max_stable",
                    "peak_achieved_speed",
                    "cmd_mag_at_peak_achieved",
                    "actual_vx_at_peak",
                    "actual_vy_at_peak",
                    "actual_vtheta_at_peak",
                    "first_fall_magnitude",
                    "first_fall_reason",
                    "first_fall_time",
                ]
            )
            for r in result.rays:
                am = r.actual_vel_at_max_stable or (None, None, None)
                ap = r.actual_vel_at_peak_achieved or (None, None, None)
                writer.writerow(
                    [
                        r.ray.name,
                        r.ray.origin[0],
                        r.ray.origin[1],
                        r.ray.origin[2],
                        r.ray.direction[0],
                        r.ray.direction[1],
                        r.ray.direction[2],
                        r.ray.units,
                        r.max_valid_magnitude,
                        r.max_valid_cmd_vel[0],
                        r.max_valid_cmd_vel[1],
                        r.max_valid_cmd_vel[2],
                        r.max_stable_magnitude,
                        r.hit_max_bound,
                        r.max_stable_cmd_vel[0],
                        r.max_stable_cmd_vel[1],
                        r.max_stable_cmd_vel[2],
                        am[0],
                        am[1],
                        am[2],
                        r.peak_achieved_speed,
                        r.cmd_magnitude_at_peak_achieved,
                        ap[0],
                        ap[1],
                        ap[2],
                        r.first_fall_magnitude,
                        r.first_fall_reason,
                        r.first_fall_time,
                    ]
                )

    def _write_samples(tmp_path: Path) -> None:
        with open(tmp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "ray",
                    "magnitude",
                    "cmd_vx",
                    "cmd_vy",
                    "cmd_vtheta",
                    "survived",
                    "survival_rate",
                    "actual_vx",
                    "actual_vy",
                    "actual_vtheta",
                    "actual_vx_std",
                    "actual_vy_std",
                    "actual_vtheta_std",
                    "projected_actual_speed",
                    "max_tilt_deg",
                    "min_base_z",
                    "mean_base_z",
                    "fall_reasons",
                    "min_time_to_fall",
                ]
            )
            for r in result.rays:
                for s in r.samples:
                    av = s.actual_vel or (None, None, None)
                    astd = s.actual_vel_std or (None, None, None)
                    writer.writerow(
                        [
                            r.ray.name,
                            s.magnitude,
                            s.cmd_vel[0],
                            s.cmd_vel[1],
                            s.cmd_vel[2],
                            s.survived,
                            s.survival_rate,
                            av[0],
                            av[1],
                            av[2],
                            astd[0],
                            astd[1],
                            astd[2],
                            s.projected_actual_speed,
                            s.max_tilt_deg,
                            s.min_base_z,
                            s.mean_base_z,
                            ";".join(s.fall_reasons),
                            s.min_time_to_fall,
                        ]
                    )

    atomic_write_via_temp(summary_path, _write_summary)
    atomic_write_via_temp(samples_path, _write_samples)
    return summary_path, samples_path


def _plot_cardinal_axes(result: BenchmarkResult, output_path: Path) -> Path | None:
    rays_by_name = {r.ray.name: r for r in result.rays}
    axis_groups: list[tuple[str, str, str, int, str]] = [
        ("Forward / Backward (vx)", "+vx", "-vx", 0, "m/s"),
        ("Lateral Strafe (vy)", "+vy", "-vy", 1, "m/s"),
        ("Yaw Rotation (vtheta)", "+vtheta", "-vtheta", 2, "rad/s"),
    ]
    present_groups = [g for g in axis_groups if g[1] in rays_by_name or g[2] in rays_by_name]
    if not present_groups:
        return None

    fig = Figure(figsize=(5.5 * len(present_groups), 4.8), dpi=150)
    FigureCanvasAgg(fig)
    axes = fig.subplots(1, len(present_groups))
    if len(present_groups) == 1:
        axes = [axes]

    for ax, (title, pos_name, neg_name, comp_idx, units) in zip(axes, present_groups):
        surv_cmd: list[float] = []
        surv_act: list[float] = []
        surv_std: list[float] = []
        fail_cmd: list[float] = []

        for name in (neg_name, pos_name):
            if name not in rays_by_name:
                continue
            for sample in rays_by_name[name].samples:
                c = sample.cmd_vel[comp_idx]
                if sample.survived and sample.actual_vel is not None:
                    surv_cmd.append(c)
                    surv_act.append(sample.actual_vel[comp_idx])
                    surv_std.append(sample.actual_vel_std[comp_idx] if sample.actual_vel_std is not None else 0.0)
                elif not sample.survived:
                    fail_cmd.append(c)

        # Deduplicate near-identical cmd points (such as shared 0.0) and sort by signed command.
        if surv_cmd:
            order = np.argsort(surv_cmd)
            xs = np.array(surv_cmd)[order]
            ys = np.array(surv_act)[order]
            stds = np.array(surv_std)[order]
            keep = np.concatenate(([True], np.diff(xs) > 1e-9))
            xs, ys, stds = xs[keep], ys[keep], stds[keep]

            ax.plot(xs, ys, "-o", color="#1f77b4", markersize=4, linewidth=1.8, label="Actual velocity")
            ax.fill_between(xs, ys - stds, ys + stds, color="#1f77b4", alpha=0.18, label="±1 std (gait)")

            lo = min(float(xs.min()), *(fail_cmd or [0.0]))
            hi = max(float(xs.max()), *(fail_cmd or [0.0]))
            ax.plot([lo, hi], [lo, hi], "--", color="#666666", linewidth=1.0, label="Ideal 1:1")

        # Mark peak achieved and max stable limits for each present direction.
        peak_labeled = False
        for name in (neg_name, pos_name):
            if name not in rays_by_name:
                continue
            ray_res = rays_by_name[name]
            if ray_res.cmd_vel_at_peak_achieved is not None and ray_res.actual_vel_at_peak_achieved is not None:
                ax.scatter(
                    [ray_res.cmd_vel_at_peak_achieved[comp_idx]],
                    [ray_res.actual_vel_at_peak_achieved[comp_idx]],
                    marker="*",
                    s=130,
                    color="#2ca02c",
                    zorder=5,
                    label=None if peak_labeled else "Peak achieved",
                )
                peak_labeled = True
            bound_val = ray_res.max_stable_cmd_vel[comp_idx]
            ax.axvline(
                bound_val,
                color="#ff7f0e" if not ray_res.hit_max_bound else "#2ca02c",
                linestyle=":",
                linewidth=1.3,
                alpha=0.85,
            )

        if fail_cmd:
            ax.scatter(
                fail_cmd,
                [0.0] * len(fail_cmd),
                marker="x",
                s=65,
                linewidths=2.0,
                color="#d62728",
                zorder=6,
                label="Fell",
            )

        ax.axhline(0.0, color="#cccccc", linewidth=0.8)
        ax.axvline(0.0, color="#cccccc", linewidth=0.8)
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.set_title(title)
        ax.set_xlabel(f"Commanded ({units})")
        ax.set_ylabel(f"Actual ({units})")
        ax.legend(fontsize=8, loc="best")

    fig.suptitle(
        f"RL Walk Velocity Range — {result.policy_config.model_path.name} (stance: {result.stance.name})",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_planar_envelope(result: BenchmarkResult, output_path: Path) -> Path | None:
    planar_rays = [r for r in result.rays if r.ray.is_planar]
    if len(planar_rays) < 4:
        return None

    planar_rays.sort(key=lambda r: float(r.ray.planar_angle_deg or 0.0))

    fig = Figure(figsize=(11.5, 5.2), dpi=150)
    FigureCanvasAgg(fig)
    ax_cmd, ax_act = fig.subplots(1, 2)

    # Left subplot: Commanded (vx, vy) stability boundary, valid envelope, & peak-achieved command envelope.
    stable_x = [r.max_stable_cmd_vel[0] for r in planar_rays]
    stable_y = [r.max_stable_cmd_vel[1] for r in planar_rays]
    ax_cmd.fill(stable_x, stable_y, color="#1f77b4", alpha=0.14)
    ax_cmd.plot(
        stable_x + [stable_x[0]],
        stable_y + [stable_y[0]],
        "-",
        color="#1f77b4",
        linewidth=1.8,
        label="Max stable cmd_vel",
    )

    valid_x = [r.max_valid_cmd_vel[0] for r in planar_rays]
    valid_y = [r.max_valid_cmd_vel[1] for r in planar_rays]
    if any(r.max_valid_magnitude > 0.0 for r in planar_rays):
        ax_cmd.fill(valid_x, valid_y, color="#ff7f0e", alpha=0.18)
        ax_cmd.plot(
            valid_x + [valid_x[0]],
            valid_y + [valid_y[0]],
            "-o",
            color="#ff7f0e",
            markersize=3.5,
            linewidth=2.0,
            label="Max valid cmd_vel (tracks)",
        )

    bounded_x = [r.max_stable_cmd_vel[0] for r in planar_rays if not r.hit_max_bound]
    bounded_y = [r.max_stable_cmd_vel[1] for r in planar_rays if not r.hit_max_bound]
    if bounded_x:
        ax_cmd.scatter(bounded_x, bounded_y, color="#1f77b4", s=35, zorder=4, label="Fall-bounded limit")

    unbounded_x = [r.max_stable_cmd_vel[0] for r in planar_rays if r.hit_max_bound]
    unbounded_y = [r.max_stable_cmd_vel[1] for r in planar_rays if r.hit_max_bound]
    if unbounded_x:
        ax_cmd.scatter(
            unbounded_x,
            unbounded_y,
            facecolors="white",
            edgecolors="#1f77b4",
            linewidths=1.6,
            s=42,
            zorder=4,
            label="Hit search bound (no fall)",
        )

    peak_cmd_pts = [r.cmd_vel_at_peak_achieved for r in planar_rays if r.cmd_vel_at_peak_achieved is not None]
    if len(peak_cmd_pts) >= 3:
        px = [p[0] for p in peak_cmd_pts]
        py = [p[1] for p in peak_cmd_pts]
        ax_cmd.plot(
            px + [px[0]],
            py + [py[0]],
            "--o",
            color="#2ca02c",
            markersize=3.5,
            linewidth=1.4,
            label="Cmd @ peak achieved vel",
        )

    fall_pts = [r.ray.cmd_vel_at(r.first_fall_magnitude) for r in planar_rays if r.first_fall_magnitude is not None]
    if fall_pts:
        ax_cmd.scatter(
            [p[0] for p in fall_pts],
            [p[1] for p in fall_pts],
            marker="x",
            color="#d62728",
            s=50,
            linewidths=1.8,
            zorder=5,
            label="First fall",
        )

    ax_cmd.axhline(0.0, color="#cccccc", linewidth=0.8)
    ax_cmd.axvline(0.0, color="#cccccc", linewidth=0.8)
    ax_cmd.set_aspect("equal", adjustable="box")
    ax_cmd.grid(True, linestyle="--", alpha=0.35)
    ax_cmd.set_title("Commanded (vx, vy) Stability Range")
    ax_cmd.set_xlabel("Commanded vx (m/s)")
    ax_cmd.set_ylabel("Commanded vy (m/s)")
    ax_cmd.legend(fontsize=8, loc="best")

    # Right subplot: Achieved (actual_vx, actual_vy) velocity envelope.
    peak_act_pts = [r.actual_vel_at_peak_achieved for r in planar_rays if r.actual_vel_at_peak_achieved is not None]
    if len(peak_act_pts) >= 3:
        ax_x = [p[0] for p in peak_act_pts]
        ax_y = [p[1] for p in peak_act_pts]
        ax_act.fill(ax_x, ax_y, color="#2ca02c", alpha=0.18)
        ax_act.plot(
            ax_x + [ax_x[0]],
            ax_y + [ax_y[0]],
            "-o",
            color="#2ca02c",
            markersize=4,
            linewidth=1.8,
            label="Peak achieved velocity",
        )

    max_act_pts = [r.actual_vel_at_max_stable for r in planar_rays if r.actual_vel_at_max_stable is not None]
    if len(max_act_pts) >= 3:
        mx = [p[0] for p in max_act_pts]
        my = [p[1] for p in max_act_pts]
        ax_act.plot(
            mx + [mx[0]],
            my + [my[0]],
            "--s",
            color="#1f77b4",
            markersize=3.5,
            linewidth=1.3,
            label="Achieved @ max stable cmd",
        )

    ax_act.axhline(0.0, color="#cccccc", linewidth=0.8)
    ax_act.axvline(0.0, color="#cccccc", linewidth=0.8)
    ax_act.set_aspect("equal", adjustable="box")
    ax_act.grid(True, linestyle="--", alpha=0.35)
    ax_act.set_title("Achieved (vx, vy) Velocity Envelope")
    ax_act.set_xlabel("Actual vx (m/s)")
    ax_act.set_ylabel("Actual vy (m/s)")
    ax_act.legend(fontsize=8, loc="best")

    fig.suptitle(
        f"Planar Walk Envelope — {result.policy_config.model_path.name} (stance: {result.stance.name})",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_theta_envelope_slices(result: BenchmarkResult, output_path: Path) -> Path | None:
    slices_by_theta: dict[float, list[RayResult]] = {}
    for r in result.rays:
        if r.ray.is_planar_slice:
            slices_by_theta.setdefault(round(r.ray.slice_theta, 6), []).append(r)

    if len(slices_by_theta) < 2:
        return None

    sorted_thetas = sorted(slices_by_theta)
    fig = Figure(figsize=(12.2, 5.4), dpi=150)
    FigureCanvasAgg(fig)
    ax_xy, ax_vs = fig.subplots(1, 2)

    theta_abs_max = max(abs(t) for t in sorted_thetas) or 1.0
    norm = mpl_colors.Normalize(vmin=-theta_abs_max, vmax=theta_abs_max)
    cmap = colormaps["coolwarm"]

    cardinal_angles = [
        ("+vx (forward)", 0.0, "#1f77b4", "-o"),
        ("-vx (backward)", 180.0, "#d62728", "-s"),
        ("+vy (left)", 90.0, "#2ca02c", "--^"),
        ("-vy (right)", 270.0, "#9467bd", "--v"),
    ]
    series_by_dir: dict[str, tuple[list[float], list[float]]] = {label: ([], []) for label, _, _, _ in cardinal_angles}
    mean_thetas: list[float] = []
    mean_radii: list[float] = []

    for theta_val in sorted_thetas:
        rays_in_slice = sorted(slices_by_theta[theta_val], key=lambda rr: float(rr.ray.planar_angle_deg or 0.0))
        color = cmap(norm(theta_val))
        if len(rays_in_slice) >= 3 and any(rr.max_valid_magnitude > 0.0 for rr in rays_in_slice):
            xs = [rr.max_valid_cmd_vel[0] for rr in rays_in_slice]
            ys = [rr.max_valid_cmd_vel[1] for rr in rays_in_slice]
            lw = 2.4 if abs(theta_val) < 1e-6 else 1.5
            ax_xy.plot(xs + [xs[0]], ys + [ys[0]], color=color, linewidth=lw, alpha=0.9)

        mean_thetas.append(theta_val)
        mean_radii.append(float(np.mean([rr.max_valid_magnitude for rr in rays_in_slice])))

        for label, target_deg, _, _ in cardinal_angles:
            for rr in rays_in_slice:
                ang = rr.ray.planar_angle_deg
                if ang is not None and min(abs(ang - target_deg), 360.0 - abs(ang - target_deg)) < 1e-3:
                    series_by_dir[label][0].append(theta_val)
                    series_by_dir[label][1].append(rr.max_valid_magnitude)
                    break

    sm = cm.ScalarMappable(cmap=cmap, norm=norm)
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=ax_xy, pad=0.02)
    cbar.set_label("Commanded yaw rate theta (rad/s)")

    ax_xy.axhline(0.0, color="#cccccc", linewidth=0.8)
    ax_xy.axvline(0.0, color="#cccccc", linewidth=0.8)
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.grid(True, linestyle="--", alpha=0.35)
    ax_xy.set_title("Valid (vx, vy) Contours by Yaw Rate theta")
    ax_xy.set_xlabel("Commanded vx (m/s)")
    ax_xy.set_ylabel("Commanded vy (m/s)")

    for label, _, line_color, style in cardinal_angles:
        ts, vs = series_by_dir[label]
        if ts:
            ax_vs.plot(ts, vs, style, color=line_color, markersize=4, linewidth=1.6, label=label)
    ax_vs.plot(mean_thetas, mean_radii, ":", color="#333333", linewidth=1.5, label="Mean radius across angles")

    ax_vs.axvline(0.0, color="#cccccc", linewidth=0.8)
    ax_vs.grid(True, linestyle="--", alpha=0.35)
    ax_vs.set_title("Valid Translational Speed vs Yaw Rate")
    ax_vs.set_xlabel("Commanded yaw rate theta (rad/s)")
    ax_vs.set_ylabel("Max valid linear speed (m/s)")
    ax_vs.legend(fontsize=8, loc="best")

    fig.suptitle(
        f"Valid 3D Walk Envelope Slices — {result.policy_config.model_path.name} (stance: {result.stance.name})",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_teleop_envelope_fit(result: BenchmarkResult, output_path: Path) -> Path | None:
    slices_by_theta: dict[float, list[RayResult]] = {}
    for r in result.rays:
        if r.ray.is_planar_slice:
            slices_by_theta.setdefault(round(r.ray.slice_theta, 6), []).append(r)

    if len(slices_by_theta) < 2:
        return None

    fitted = _fit_teleop_from_result(result)
    if fitted is None:
        return None
    _, fit = fitted
    inscribed = fit.inscribed
    best_fit = fit.best_fit

    sorted_thetas = sorted(slices_by_theta)
    fig = Figure(figsize=(13.0, 5.6), dpi=150)
    FigureCanvasAgg(fig)
    ax_xy, ax_vs = fig.subplots(1, 2)

    theta_abs_max = max(abs(t) for t in sorted_thetas) or 1.0
    norm = mpl_colors.Normalize(vmin=-theta_abs_max, vmax=theta_abs_max)
    cmap = colormaps["coolwarm"]
    phi_dense = np.linspace(0.0, 2.0 * math.pi, 180)
    cos_dense = np.cos(phi_dense)
    sin_dense = np.sin(phi_dense)

    cardinal_angles = [
        ("+vx (measured)", 0.0, "#1f77b4", ":o"),
        ("-vx (measured)", 180.0, "#d62728", ":s"),
        ("+vy (measured)", 90.0, "#2ca02c", ":^"),
        ("-vy (measured)", 270.0, "#9467bd", ":v"),
    ]
    series_by_dir: dict[str, tuple[list[float], list[float]]] = {label: ([], []) for label, _, _, _ in cardinal_angles}

    for theta_val in sorted_thetas:
        rays_in_slice = sorted(slices_by_theta[theta_val], key=lambda rr: float(rr.ray.planar_angle_deg or 0.0))
        color = cmap(norm(theta_val))
        if len(rays_in_slice) >= 3 and any(rr.max_valid_magnitude > 0.0 for rr in rays_in_slice):
            xs = [rr.max_valid_cmd_vel[0] for rr in rays_in_slice]
            ys = [rr.max_valid_cmd_vel[1] for rr in rays_in_slice]
            ax_xy.plot(xs + [xs[0]], ys + [ys[0]], linestyle="--", color=color, linewidth=1.1, alpha=0.45)

        if inscribed.vx_max > 0.0 and inscribed.vy_max > 0.0 and abs(theta_val) <= inscribed.w_max + 1e-9:
            scale_in = (
                1.0
                if inscribed.w_max <= 0.0
                else max(0.0, 1.0 - inscribed.turn_coupling * abs(theta_val) / inscribed.w_max)
            )
            if scale_in > 0.0:
                lw = 2.4 if abs(theta_val) < 1e-6 else 1.5
                ax_xy.plot(
                    inscribed.vx_max * scale_in * cos_dense,
                    inscribed.vy_max * scale_in * sin_dense,
                    linestyle="-",
                    color=color,
                    linewidth=lw,
                    alpha=0.95,
                )

        for label, target_deg, _, _ in cardinal_angles:
            for rr in rays_in_slice:
                ang = rr.ray.planar_angle_deg
                if ang is not None and min(abs(ang - target_deg), 360.0 - abs(ang - target_deg)) < 1e-3:
                    series_by_dir[label][0].append(theta_val)
                    series_by_dir[label][1].append(rr.max_valid_magnitude)
                    break

    sm = cm.ScalarMappable(cmap=cmap, norm=norm)
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=ax_xy, pad=0.02)
    cbar.set_label("Commanded yaw rate theta (rad/s)")

    ax_xy.legend(
        handles=[
            Line2D(
                [0], [0], color="#444444", linestyle="--", linewidth=1.2, alpha=0.65, label="Measured valid contour"
            ),
            Line2D([0], [0], color="#222222", linestyle="-", linewidth=2.0, label="Fitted inscribed ellipse"),
        ],
        fontsize=8,
        loc="upper right",
    )
    ax_xy.axhline(0.0, color="#cccccc", linewidth=0.8)
    ax_xy.axvline(0.0, color="#cccccc", linewidth=0.8)
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.grid(True, linestyle="--", alpha=0.35)
    ax_xy.set_title("Measured vs Fitted Teleop Ellipses by Yaw Rate")
    ax_xy.set_xlabel("Commanded vx (m/s)")
    ax_xy.set_ylabel("Commanded vy (m/s)")

    for label, _, line_color, style in cardinal_angles:
        ts, vs = series_by_dir[label]
        if ts:
            ax_vs.plot(ts, vs, style, color=line_color, markersize=3.5, linewidth=1.1, alpha=0.45, label=label)

    if inscribed.vx_max > 0.0 and inscribed.vy_max > 0.0 and inscribed.w_max > 0.0:
        theta_in = np.linspace(-inscribed.w_max, inscribed.w_max, 200)
        scale_in_curve = np.maximum(0.0, 1.0 - inscribed.turn_coupling * np.abs(theta_in) / inscribed.w_max)
        ax_vs.plot(
            theta_in,
            inscribed.vx_max * scale_in_curve,
            "-",
            color="#1f77b4",
            linewidth=2.3,
            label=f"Inscribed vx (vx={inscribed.vx_max:.2f}, w={inscribed.w_max:.2f}, c={inscribed.turn_coupling:.2f})",
        )
        ax_vs.plot(
            theta_in,
            inscribed.vy_max * scale_in_curve,
            "-",
            color="#2ca02c",
            linewidth=2.3,
            label=f"Inscribed vy (vy={inscribed.vy_max:.2f}, w={inscribed.w_max:.2f}, c={inscribed.turn_coupling:.2f})",
        )

    if best_fit.vx_max > 0.0 and best_fit.vy_max > 0.0 and best_fit.w_max > 0.0:
        theta_bf = np.linspace(-best_fit.w_max, best_fit.w_max, 200)
        scale_bf_curve = np.maximum(0.0, 1.0 - best_fit.turn_coupling * np.abs(theta_bf) / best_fit.w_max)
        ax_vs.plot(
            theta_bf,
            best_fit.vx_max * scale_bf_curve,
            "-.",
            color="#1f77b4",
            linewidth=1.8,
            alpha=0.85,
            label=f"Best-fit vx (vx={best_fit.vx_max:.2f}, w={best_fit.w_max:.2f}, c={best_fit.turn_coupling:.2f})",
        )
        ax_vs.plot(
            theta_bf,
            best_fit.vy_max * scale_bf_curve,
            "-.",
            color="#2ca02c",
            linewidth=1.8,
            alpha=0.85,
            label=f"Best-fit vy (vy={best_fit.vy_max:.2f}, w={best_fit.w_max:.2f}, c={best_fit.turn_coupling:.2f})",
        )

    param_box = (
        f"Inscribed (100% valid):\n"
        f"  gain_x={inscribed.vx_max:.2f}, gain_y={inscribed.vy_max:.2f}\n"
        f"  gain_turn={inscribed.w_max:.2f}, turn_coupling={inscribed.turn_coupling:.2f}\n"
        f"Best-fit (RMSE={best_fit.rmse:.2f} m/s):\n"
        f"  gain_x={best_fit.vx_max:.2f}, gain_y={best_fit.vy_max:.2f}\n"
        f"  gain_turn={best_fit.w_max:.2f}, turn_coupling={best_fit.turn_coupling:.2f}"
    )
    ax_vs.text(
        0.02,
        0.03,
        param_box,
        transform=ax_vs.transAxes,
        fontsize=7.5,
        family="monospace",
        verticalalignment="bottom",
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "white", "alpha": 0.88, "edgecolor": "#bbbbbb"},
    )

    ax_vs.axvline(0.0, color="#cccccc", linewidth=0.8)
    ax_vs.grid(True, linestyle="--", alpha=0.35)
    ax_vs.set_title("Turn-Coupled Ellipse Fit vs Measured Speeds")
    ax_vs.set_xlabel("Commanded yaw rate theta (rad/s)")
    ax_vs.set_ylabel("Max valid linear speed (m/s)")
    ax_vs.legend(fontsize=7.5, loc="upper right")

    fig.suptitle(
        f"Teleop Turn-Coupled Ellipse Fit — {result.policy_config.model_path.name} (stance: {result.stance.name})",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_non_cardinal_rays(result: BenchmarkResult, output_path: Path) -> Path | None:
    cardinal = {"+vx", "-vx", "+vy", "-vy", "+vtheta", "-vtheta"}
    extra_rays = [
        r
        for r in result.rays
        if r.ray.name not in cardinal and not (r.ray.is_planar_slice and abs(r.ray.slice_theta) > 1e-9)
    ]
    if not extra_rays:
        return None

    n_rays = len(extra_rays)
    ncols = min(4, n_rays)
    nrows = math.ceil(n_rays / ncols)
    fig = Figure(figsize=(4.2 * ncols, 3.4 * nrows), dpi=140)
    FigureCanvasAgg(fig)
    axes_grid = np.atleast_1d(fig.subplots(nrows, ncols)).ravel()

    for ax, ray_res in zip(axes_grid, extra_rays):
        surv_pairs = [
            (s.magnitude, s.projected_actual_speed)
            for s in ray_res.samples
            if s.survived and s.projected_actual_speed is not None
        ]
        fails = [s for s in ray_res.samples if not s.survived]
        if surv_pairs:
            xs = [m for m, _ in surv_pairs]
            ys = [v for _, v in surv_pairs]
            ax.plot(xs, ys, "-o", color="#1f77b4", markersize=3.5, linewidth=1.5)
            hi = max(xs + [s.magnitude for s in fails])
            ax.plot([0.0, hi], [0.0, hi], "--", color="#888888", linewidth=0.9)
        if fails:
            ax.scatter([s.magnitude for s in fails], [0.0] * len(fails), marker="x", color="#d62728", s=45)
        ax.axvline(ray_res.max_stable_magnitude, color="#ff7f0e", linestyle=":", linewidth=1.2)
        ax.set_title(ray_res.ray.name, fontsize=9)
        ax.set_xlabel(f"Cmd ({ray_res.ray.units})", fontsize=8)
        ax.set_ylabel("Proj. actual", fontsize=8)
        ax.grid(True, linestyle="--", alpha=0.35)

    for unused_ax in axes_grid[n_rays:]:
        unused_ax.set_visible(False)

    fig.suptitle(f"Per-Ray Commanded vs Projected Velocity — {result.policy_config.model_path.name}", fontsize=11)
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=140, format="png"))
    return output_path


def save_plots(result: BenchmarkResult, output_dir: Path) -> list[Path]:
    """Generate and save matplotlib summary figures into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    generated: list[Path] = []

    axis_plot = _plot_cardinal_axes(result, output_dir / "axis_velocity_curves.png")
    if axis_plot is not None:
        generated.append(axis_plot)

    planar_plot = _plot_planar_envelope(result, output_dir / "planar_envelope.png")
    if planar_plot is not None:
        generated.append(planar_plot)

    slices_plot = _plot_theta_envelope_slices(result, output_dir / "theta_envelope_slices.png")
    if slices_plot is not None:
        generated.append(slices_plot)

    teleop_plot = _plot_teleop_envelope_fit(result, output_dir / "teleop_envelope_fit.png")
    if teleop_plot is not None:
        generated.append(teleop_plot)

    ray_plot = _plot_non_cardinal_rays(result, output_dir / "ray_curves.png")
    if ray_plot is not None:
        generated.append(ray_plot)

    return generated


def reanalyze_walk_results(
    results_json_path: Path,
    output_dir: Path,
    *,
    validity: ValidityCriteria | None = None,
    generate_plots: bool = True,
) -> tuple[BenchmarkResult, list[Path]]:
    """Recompute valid bounds, teleop fit, CSVs, and plots from a saved `results.json` without re-simulating."""
    from bitbots_rl_motion.evaluation.policy import load_walk_policy_config
    from bitbots_rl_motion.evaluation.state import (
        fall_criteria_from_dict,
        noise_config_from_dict,
        ray_spec_from_dict,
        stance_from_dict,
    )
    from bitbots_rl_motion.evaluation.sweep import (
        SweepConfig,
        TrialSummary,
        _compute_continuous_valid_magnitude,
    )

    resolved_src = results_json_path.expanduser().resolve()
    if not resolved_src.is_file():
        raise FileNotFoundError(f"Walk results file not found: {resolved_src}")
    data = json.loads(resolved_src.read_text(encoding="utf-8"))

    sc_raw = data["sweep_config"]
    if validity is None:
        vc_raw = sc_raw.get("validity_criteria")
        vc = ValidityCriteria.from_dict(vc_raw) if isinstance(vc_raw, dict) else ValidityCriteria()
    else:
        vc = validity

    policy_cfg = load_walk_policy_config(
        config_path=Path(data["metadata"]["config_path"]),
        model_path=Path(data["metadata"]["model_path"]),
        policy_type=data["metadata"]["policy_type"],
    )
    sweep_cfg = SweepConfig(
        eval_duration=float(sc_raw["eval_duration"]),
        warmup_duration=float(sc_raw["warmup_duration"]),
        trials_per_point=int(sc_raw["trials_per_point"]),
        base_seed=int(sc_raw["base_seed"]),
        workers=int(sc_raw["workers"]),
        clip_command=bool(sc_raw.get("clip_command", False)),
        validity_criteria=vc,
    )

    recomputed_rays: list[RayResult] = []
    for r in data["rays"]:
        ray = ray_spec_from_dict(r)
        samples = tuple(
            TrialSummary(
                magnitude=float(s["magnitude"]),
                cmd_vel=(float(s["cmd_vel"][0]), float(s["cmd_vel"][1]), float(s["cmd_vel"][2])),
                survived=bool(s["survived"]),
                survival_rate=float(s["survival_rate"]),
                num_trials=int(s["num_trials"]),
                actual_vel=None
                if s["actual_vel"] is None
                else (float(s["actual_vel"][0]), float(s["actual_vel"][1]), float(s["actual_vel"][2])),
                actual_vel_std=None
                if s["actual_vel_std"] is None
                else (float(s["actual_vel_std"][0]), float(s["actual_vel_std"][1]), float(s["actual_vel_std"][2])),
                projected_actual_speed=None
                if s["projected_actual_speed"] is None
                else float(s["projected_actual_speed"]),
                tracking_error=None
                if s["tracking_error"] is None
                else (float(s["tracking_error"][0]), float(s["tracking_error"][1]), float(s["tracking_error"][2])),
                max_tilt_deg=float(s["max_tilt_deg"]),
                min_base_z=float(s["min_base_z"]),
                mean_base_z=float(s["mean_base_z"]),
                fall_reasons=tuple(str(x) for x in s["fall_reasons"]),
                min_time_to_fall=None if s["min_time_to_fall"] is None else float(s["min_time_to_fall"]),
            )
            for s in r["samples"]
        )
        max_valid_mag = _compute_continuous_valid_magnitude(samples, vc)
        recomputed_rays.append(
            RayResult(
                ray=ray,
                samples=samples,
                max_stable_magnitude=float(r["max_stable_magnitude"]),
                max_stable_cmd_vel=(
                    float(r["max_stable_cmd_vel"][0]),
                    float(r["max_stable_cmd_vel"][1]),
                    float(r["max_stable_cmd_vel"][2]),
                ),
                hit_max_bound=bool(r["hit_max_bound"]),
                actual_vel_at_max_stable=None
                if r["actual_vel_at_max_stable"] is None
                else (
                    float(r["actual_vel_at_max_stable"][0]),
                    float(r["actual_vel_at_max_stable"][1]),
                    float(r["actual_vel_at_max_stable"][2]),
                ),
                projected_speed_at_max_stable=None
                if r["projected_speed_at_max_stable"] is None
                else float(r["projected_speed_at_max_stable"]),
                peak_achieved_speed=None if r["peak_achieved_speed"] is None else float(r["peak_achieved_speed"]),
                cmd_magnitude_at_peak_achieved=None
                if r["cmd_magnitude_at_peak_achieved"] is None
                else float(r["cmd_magnitude_at_peak_achieved"]),
                cmd_vel_at_peak_achieved=None
                if r["cmd_vel_at_peak_achieved"] is None
                else (
                    float(r["cmd_vel_at_peak_achieved"][0]),
                    float(r["cmd_vel_at_peak_achieved"][1]),
                    float(r["cmd_vel_at_peak_achieved"][2]),
                ),
                actual_vel_at_peak_achieved=None
                if r["actual_vel_at_peak_achieved"] is None
                else (
                    float(r["actual_vel_at_peak_achieved"][0]),
                    float(r["actual_vel_at_peak_achieved"][1]),
                    float(r["actual_vel_at_peak_achieved"][2]),
                ),
                first_fall_magnitude=None if r["first_fall_magnitude"] is None else float(r["first_fall_magnitude"]),
                first_fall_reason=r["first_fall_reason"],
                first_fall_time=None if r["first_fall_time"] is None else float(r["first_fall_time"]),
                max_valid_magnitude=max_valid_mag,
                max_valid_cmd_vel=ray.cmd_vel_at(max_valid_mag),
            )
        )

    result = BenchmarkResult(
        policy_config=policy_cfg,
        robot_xml_path=Path(data["metadata"]["robot_xml_path"]),
        stance=stance_from_dict(data["stance"]),
        settled_base_z=float(data["stance"]["settled_base_z"]),
        settled_tilt_deg=float(data["stance"]["settled_tilt_deg"]),
        fall_criteria=fall_criteria_from_dict(data["fall_criteria"]),
        noise_config=noise_config_from_dict(data["noise_config"]),
        sweep_config=sweep_cfg,
        rays=tuple(recomputed_rays),
        elapsed_wall_sec=float(data["metadata"]["elapsed_wall_sec"]),
    )

    out = output_dir.expanduser().resolve()
    out.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    env_path = save_walk_envelope(result, out / ENVELOPE_FILENAME)
    if env_path is not None:
        written.append(env_path)
    written.extend(save_csvs(result, out))
    if generate_plots:
        written.extend(save_plots(result, out))
    return result, written
