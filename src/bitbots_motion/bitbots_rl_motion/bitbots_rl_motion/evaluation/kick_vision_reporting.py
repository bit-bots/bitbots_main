"""Terminal summary tables, JSON/CSV export, and matplotlib plotting for full-system vision+IPM kick results."""

from __future__ import annotations

import csv
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

from bitbots_rl_motion.evaluation.kick_vision_sweep import (
    VisionKickBenchmarkResult,
    VisionKickGroupSummary,
    VisionKickScenarioSummary,
)
from bitbots_rl_motion.evaluation.state import (
    atomic_temp_path,
    atomic_write_json,
    atomic_write_via_temp,
    vision_stack_config_to_dict,
)


def _fmt_pct(rate: float) -> str:
    return f"{100.0 * rate:.0f}%"


def _fmt_opt(val: float | None, fmt: str = ".2f", suffix: str = "") -> str:
    if val is None:
        return "—"
    return f"{val:{fmt}}{suffix}"


def _fmt_cm(val_m: float | None) -> str:
    if val_m is None:
        return "—"
    return f"{100.0 * val_m:.1f} cm"


def print_vision_kick_summary(result: VisionKickBenchmarkResult, console: Console | None = None) -> None:
    """Render a readable summary of the full-system vision+IPM kick benchmark to the terminal."""
    out = console or Console()

    settle_desc = (
        f"settle={result.stance.settle_duration:.2f}s via {result.settle_walk_model}"
        if result.settle_walk_model is not None
        else "static (no walk settle)"
    )
    vc = result.vision_config
    cam_hz = 1.0 / (result.kick_config.control_dt * vc.camera_period_steps)
    meta_lines = [
        f"[bold]Kick policy:[/bold] {result.kick_config.policy_type} ({result.kick_config.model_path.name})",
        f"[bold]Config:[/bold] {result.kick_config.config_path}",
        f"[bold]Vision stack:[/bold] head_mode={vc.head_mode}, cam~{cam_hz:.1f} Hz "
        f"(every {vc.camera_period_steps} steps), pre_kick_frames={vc.pre_kick_frames}, "
        f"abort_on_loss={vc.abort_on_ball_loss}",
        f"[bold]Stance:[/bold] {result.stance.name} "
        f"({settle_desc}, z={result.settled_base_z:.3f} m, tilt={result.settled_tilt_deg:.1f} deg)",
        f"[bold]Rollout:[/bold] max={result.sweep_config.max_duration:.2f}s, "
        f"post_kick={result.sweep_config.post_kick_duration:.2f}s, "
        f"speed_thresh={result.sweep_config.kick_speed_threshold:.2f} m/s, "
        f"trials/scenario={result.sweep_config.trials_per_scenario}, "
        f"elapsed={result.elapsed_wall_sec:.1f}s",
        f"[bold]Fall criteria:[/bold] tilt>{result.fall_criteria.max_tilt_deg:.1f} deg, "
        f"z<{result.fall_criteria.min_base_height:.2f} m, "
        f"body_contact={result.fall_criteria.detect_non_foot_contact}",
    ]
    out.print(
        Panel("\n".join(meta_lines), title="Full-System RL Kick Evaluation (Vision + IPM + Filter)", expand=False)
    )

    grp_table = Table(show_header=True, header_style="bold cyan")
    grp_table.add_column("Group", style="bold", no_wrap=True)
    grp_table.add_column("N", justify="right")
    grp_table.add_column("Acq", justify="right")
    grp_table.add_column("Det%", justify="right")
    grp_table.add_column("IPM Err", justify="right")
    grp_table.add_column("Filt Err", justify="right")
    grp_table.add_column("Survived", justify="right")
    grp_table.add_column("Contact", justify="right")
    grp_table.add_column("Kick OK", justify="right")
    grp_table.add_column("Mean Speed", justify="right")
    grp_table.add_column("|Ang Err|", justify="right")

    def _add_group_row(g: VisionKickGroupSummary, style: str | None = None) -> None:
        grp_table.add_row(
            g.group,
            str(g.num_scenarios),
            _fmt_pct(g.acquisition_rate),
            _fmt_pct(g.mean_vision_detection_rate),
            _fmt_cm(g.mean_ipm_error_m),
            _fmt_cm(g.mean_filter_error_m),
            _fmt_pct(g.survival_rate),
            _fmt_pct(g.contact_rate),
            _fmt_pct(g.kick_success_rate),
            _fmt_opt(g.mean_peak_ball_speed, ".2f", " m/s"),
            _fmt_opt(g.mean_abs_angle_error_deg, ".1f", "°"),
            style=style,
        )

    for grp in result.group_summaries:
        _add_group_row(grp)
    if len(result.group_summaries) > 1:
        grp_table.add_section()
        _add_group_row(result.overall_summary, style="bold")

    out.print(grp_table)

    detail_rows = [
        s
        for s in result.scenarios
        if len(result.scenarios) <= 30 or s.scenario.group in ("kick_angle", "kick_strength") or not s.kick_succeeded
    ]
    if detail_rows and len(detail_rows) <= 60:
        det_table = Table(show_header=True, header_style="bold magenta", title="Scenario Details")
        det_table.add_column("Group", no_wrap=True)
        det_table.add_column("Ball (x, y)", justify="right")
        det_table.add_column("Angle", justify="right")
        det_table.add_column("Strength", justify="right")
        det_table.add_column("Status", justify="left")
        det_table.add_column("Det%", justify="right")
        det_table.add_column("IPM Err", justify="right")
        det_table.add_column("Filt Err", justify="right")
        det_table.add_column("Peak Speed", justify="right")
        det_table.add_column("Launch / Err", justify="right")

        for s in detail_rows:
            sc = s.scenario
            if not s.survived:
                reason = s.fall_reasons[0] if s.fall_reasons else "fall"
                status = f"[red]FELL ({reason})[/red]"
            elif s.acquisition_rate == 0.0:
                status = "[bright_red]NO BALL[/bright_red]"
            elif s.abort_reasons and not s.kick_succeeded:
                status = f"[yellow]ABORT ({s.abort_reasons[0]})[/yellow]"
            elif not s.kick_succeeded:
                status = "[yellow]NO KICK[/yellow]"
            else:
                status = "[green]OK[/green]"

            if s.mean_launch_angle_deg is not None and s.mean_angle_error_deg is not None:
                ang_str = f"{s.mean_launch_angle_deg:+.1f}° ({s.mean_angle_error_deg:+.1f}°)"
            else:
                ang_str = "—"

            det_table.add_row(
                sc.group,
                f"({sc.ball_pos_rel[0]:.2f}, {sc.ball_pos_rel[1]:+.2f})",
                f"{sc.kick_angle_deg:+.0f}°",
                f"{sc.kick_strength:.1f}",
                status,
                _fmt_pct(s.mean_vision_detection_rate),
                _fmt_cm(s.mean_ipm_error_m),
                _fmt_cm(s.mean_filter_error_m),
                f"{s.mean_peak_ball_speed:.2f} m/s",
                ang_str,
            )
        out.print(det_table)


def vision_kick_result_to_dict(result: VisionKickBenchmarkResult) -> dict[str, Any]:
    """Convert VisionKickBenchmarkResult to a JSON-serializable dictionary."""
    return {
        "metadata": {
            "kind": "kick_vision",
            "policy_type": result.kick_config.policy_type,
            "config_path": str(result.kick_config.config_path),
            "model_path": str(result.kick_config.model_path),
            "robot_xml_path": str(result.robot_xml_path),
            "world_xml_path": str(result.world_xml_path),
            "control_dt": result.kick_config.control_dt,
            "elapsed_wall_sec": result.elapsed_wall_sec,
        },
        "vision_config": vision_stack_config_to_dict(result.vision_config, world_xml_path=result.world_xml_path),
        "stance": {
            "name": result.stance.name,
            "settle_duration": result.stance.settle_duration,
            "settle_cmd_vel": list(result.stance.settle_cmd_vel),
            "settle_walk_model": result.settle_walk_model,
            "hold_duration": result.stance.hold_duration,
            "settled_base_z": result.settled_base_z,
            "settled_tilt_deg": result.settled_tilt_deg,
        },
        "fall_criteria": asdict(result.fall_criteria),
        "noise_config": asdict(result.noise_config),
        "sweep_config": asdict(result.sweep_config),
        "overall_summary": asdict(result.overall_summary),
        "group_summaries": [asdict(g) for g in result.group_summaries],
        "scenarios": [
            {
                "group": s.scenario.group,
                "ball_pos_rel": list(s.scenario.ball_pos_rel),
                "kick_angle_deg": s.scenario.kick_angle_deg,
                "kick_strength": s.scenario.kick_strength,
                "num_trials": s.num_trials,
                "survived": s.survived,
                "survival_rate": s.survival_rate,
                "contact_rate": s.contact_rate,
                "kick_succeeded": s.kick_succeeded,
                "kick_success_rate": s.kick_success_rate,
                "mean_time_to_contact": s.mean_time_to_contact,
                "mean_peak_ball_speed": s.mean_peak_ball_speed,
                "std_peak_ball_speed": s.std_peak_ball_speed,
                "mean_peak_ball_speed_3d": s.mean_peak_ball_speed_3d,
                "mean_speed_error": s.mean_speed_error,
                "mean_launch_angle_deg": s.mean_launch_angle_deg,
                "mean_angle_error_deg": s.mean_angle_error_deg,
                "mean_abs_angle_error_deg": s.mean_abs_angle_error_deg,
                "mean_ball_displacement": s.mean_ball_displacement,
                "mean_max_ball_height": s.mean_max_ball_height,
                "max_tilt_deg": s.max_tilt_deg,
                "min_base_z": s.min_base_z,
                "fall_reasons": list(s.fall_reasons),
                "min_time_to_fall": s.min_time_to_fall,
                "acquisition_rate": s.acquisition_rate,
                "ball_loss_rate": s.ball_loss_rate,
                "abort_reasons": list(s.abort_reasons),
                "mean_vision_detection_rate": s.mean_vision_detection_rate,
                "mean_ipm_projection_rate": s.mean_ipm_projection_rate,
                "total_vision_frames": s.total_vision_frames,
                "mean_pre_kick_error_m": s.mean_pre_kick_error_m,
                "mean_ipm_error_m": s.mean_ipm_error_m,
                "max_ipm_error_m": s.max_ipm_error_m,
                "mean_ipm_bias_x_m": s.mean_ipm_bias_x_m,
                "mean_ipm_bias_y_m": s.mean_ipm_bias_y_m,
                "mean_filter_error_m": s.mean_filter_error_m,
                "max_filter_error_m": s.max_filter_error_m,
                "mean_ball_rest_pos_rel": (
                    None if s.mean_ball_rest_pos_rel is None else list(s.mean_ball_rest_pos_rel)
                ),
                "std_ball_rest_pos_m": s.std_ball_rest_pos_m,
                "mean_ball_rest_displacement": s.mean_ball_rest_displacement,
                "std_ball_rest_displacement": s.std_ball_rest_displacement,
            }
            for s in result.scenarios
        ],
    }


def save_vision_kick_json(result: VisionKickBenchmarkResult, output_path: Path) -> Path:
    """Atomically write full structured vision+IPM kick benchmark results to JSON."""
    return atomic_write_json(output_path, vision_kick_result_to_dict(result))


def save_vision_kick_csvs(result: VisionKickBenchmarkResult, output_dir: Path) -> tuple[Path, Path]:
    """Atomically write group-level summary.csv and per-scenario scenarios.csv with perception/IPM columns."""
    output_dir.mkdir(parents=True, exist_ok=True)
    summary_path = output_dir / "summary.csv"
    scenarios_path = output_dir / "scenarios.csv"

    with atomic_temp_path(summary_path) as tmp_path:
        with open(tmp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "group",
                    "num_scenarios",
                    "acquisition_rate",
                    "ball_loss_rate",
                    "mean_vision_detection_rate",
                    "mean_ipm_projection_rate",
                    "mean_pre_kick_error_m",
                    "mean_ipm_error_m",
                    "mean_ipm_bias_x_m",
                    "mean_ipm_bias_y_m",
                    "mean_filter_error_m",
                    "survival_rate",
                    "contact_rate",
                    "kick_success_rate",
                    "mean_peak_ball_speed",
                    "mean_abs_speed_error",
                    "mean_abs_angle_error_deg",
                    "mean_time_to_contact",
                ]
            )
            for g in (*result.group_summaries, result.overall_summary):
                writer.writerow(
                    [
                        g.group,
                        g.num_scenarios,
                        g.acquisition_rate,
                        g.ball_loss_rate,
                        g.mean_vision_detection_rate,
                        g.mean_ipm_projection_rate,
                        g.mean_pre_kick_error_m,
                        g.mean_ipm_error_m,
                        g.mean_ipm_bias_x_m,
                        g.mean_ipm_bias_y_m,
                        g.mean_filter_error_m,
                        g.survival_rate,
                        g.contact_rate,
                        g.kick_success_rate,
                        g.mean_peak_ball_speed,
                        g.mean_abs_speed_error,
                        g.mean_abs_angle_error_deg,
                        g.mean_time_to_contact,
                    ]
                )

    with atomic_temp_path(scenarios_path) as tmp_path:
        with open(tmp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "group",
                    "ball_x",
                    "ball_y",
                    "kick_angle_deg",
                    "kick_strength",
                    "num_trials",
                    "survived",
                    "survival_rate",
                    "contact_rate",
                    "kick_succeeded",
                    "kick_success_rate",
                    "mean_time_to_contact",
                    "mean_peak_ball_speed",
                    "std_peak_ball_speed",
                    "mean_peak_ball_speed_3d",
                    "mean_speed_error",
                    "mean_launch_angle_deg",
                    "mean_angle_error_deg",
                    "mean_abs_angle_error_deg",
                    "mean_ball_displacement",
                    "mean_max_ball_height",
                    "max_tilt_deg",
                    "min_base_z",
                    "fall_reasons",
                    "min_time_to_fall",
                    "acquisition_rate",
                    "ball_loss_rate",
                    "abort_reasons",
                    "mean_vision_detection_rate",
                    "mean_ipm_projection_rate",
                    "total_vision_frames",
                    "mean_pre_kick_error_m",
                    "mean_ipm_error_m",
                    "max_ipm_error_m",
                    "mean_ipm_bias_x_m",
                    "mean_ipm_bias_y_m",
                    "mean_filter_error_m",
                    "max_filter_error_m",
                    "mean_ball_rest_x",
                    "mean_ball_rest_y",
                    "std_ball_rest_pos_m",
                    "mean_ball_rest_displacement",
                    "std_ball_rest_displacement",
                ]
            )
            for s in result.scenarios:
                sc = s.scenario
                rx = None if s.mean_ball_rest_pos_rel is None else s.mean_ball_rest_pos_rel[0]
                ry = None if s.mean_ball_rest_pos_rel is None else s.mean_ball_rest_pos_rel[1]
                writer.writerow(
                    [
                        sc.group,
                        sc.ball_pos_rel[0],
                        sc.ball_pos_rel[1],
                        sc.kick_angle_deg,
                        sc.kick_strength,
                        s.num_trials,
                        s.survived,
                        s.survival_rate,
                        s.contact_rate,
                        s.kick_succeeded,
                        s.kick_success_rate,
                        s.mean_time_to_contact,
                        s.mean_peak_ball_speed,
                        s.std_peak_ball_speed,
                        s.mean_peak_ball_speed_3d,
                        s.mean_speed_error,
                        s.mean_launch_angle_deg,
                        s.mean_angle_error_deg,
                        s.mean_abs_angle_error_deg,
                        s.mean_ball_displacement,
                        s.mean_max_ball_height,
                        s.max_tilt_deg,
                        s.min_base_z,
                        ";".join(s.fall_reasons),
                        s.min_time_to_fall,
                        s.acquisition_rate,
                        s.ball_loss_rate,
                        ";".join(s.abort_reasons),
                        s.mean_vision_detection_rate,
                        s.mean_ipm_projection_rate,
                        s.total_vision_frames,
                        s.mean_pre_kick_error_m,
                        s.mean_ipm_error_m,
                        s.max_ipm_error_m,
                        s.mean_ipm_bias_x_m,
                        s.mean_ipm_bias_y_m,
                        s.mean_filter_error_m,
                        s.max_filter_error_m,
                        rx,
                        ry,
                        s.std_ball_rest_pos_m,
                        s.mean_ball_rest_displacement,
                        s.std_ball_rest_displacement,
                    ]
                )

    return summary_path, scenarios_path


def _extract_ball_grid_rows(result: VisionKickBenchmarkResult) -> list[VisionKickScenarioSummary]:
    ball_rows = [s for s in result.scenarios if s.scenario.group == "ball_position"]
    if not ball_rows:
        angles = {s.scenario.kick_angle_deg for s in result.scenarios}
        strengths = {s.scenario.kick_strength for s in result.scenarios}
        if len(angles) == 1 and len(strengths) == 1:
            ball_rows = list(result.scenarios)
    return ball_rows


def _annotate_grid(ax: Any, im: Any, xs: list[float], ys: list[float], grid: np.ndarray, fmt: str = ".1f") -> None:
    if len(xs) * len(ys) > 49:
        return
    for ri, yv in enumerate(ys):
        for ci, xv in enumerate(xs):
            val = grid[ri, ci]
            if np.isfinite(val):
                r_c, g_c, b_c, _ = im.cmap(im.norm(val))
                luminance = 0.299 * r_c + 0.587 * g_c + 0.114 * b_c
                text_color = "#111111" if luminance > 0.58 else "white"
                ax.text(
                    xv,
                    yv,
                    f"{val:{fmt}}",
                    ha="center",
                    va="center",
                    fontsize=7,
                    color=text_color,
                    fontweight="bold",
                )


def _plot_ball_position_heatmap(result: VisionKickBenchmarkResult, output_path: Path) -> Path | None:
    ball_rows = _extract_ball_grid_rows(result)
    xs = sorted({round(s.scenario.ball_pos_rel[0], 6) for s in ball_rows})
    ys = sorted({round(s.scenario.ball_pos_rel[1], 6) for s in ball_rows})
    if len(xs) < 2 or len(ys) < 2:
        return None

    x_idx = {v: i for i, v in enumerate(xs)}
    y_idx = {v: i for i, v in enumerate(ys)}
    speed_grid = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)
    ang_err_grid = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)
    contact_grid = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)

    fell_pts: list[tuple[float, float]] = []
    no_ball_pts: list[tuple[float, float]] = []
    miss_pts: list[tuple[float, float]] = []

    for s in ball_rows:
        bx = round(s.scenario.ball_pos_rel[0], 6)
        by = round(s.scenario.ball_pos_rel[1], 6)
        ri, ci = y_idx[by], x_idx[bx]
        if not s.survived:
            fell_pts.append((bx, by))
        elif s.acquisition_rate == 0.0:
            no_ball_pts.append((bx, by))
        elif not s.kick_succeeded:
            miss_pts.append((bx, by))
        else:
            speed_grid[ri, ci] = s.mean_peak_ball_speed
            if s.mean_abs_angle_error_deg is not None:
                ang_err_grid[ri, ci] = s.mean_abs_angle_error_deg
            if s.mean_time_to_contact is not None:
                contact_grid[ri, ci] = s.mean_time_to_contact

    dx = float(np.median(np.diff(xs)))
    dy = float(np.median(np.diff(ys)))
    extent = (xs[0] - 0.5 * dx, xs[-1] + 0.5 * dx, ys[0] - 0.5 * dy, ys[-1] + 0.5 * dy)

    fig = Figure(figsize=(15.0, 4.8), dpi=150)
    FigureCanvasAgg(fig)
    axes = fig.subplots(1, 3)

    panels = [
        (axes[0], speed_grid, "Peak Ball Speed (m/s)", "viridis"),
        (axes[1], ang_err_grid, "|Launch Angle Error| (deg)", "magma_r"),
        (axes[2], contact_grid, "Time to Contact (s)", "cividis_r"),
    ]

    for ax, grid, title, cmap_name in panels:
        im = ax.imshow(
            grid,
            origin="lower",
            extent=extent,
            aspect="auto",
            cmap=cmap_name,
            interpolation="nearest",
        )
        fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
        _annotate_grid(ax, im, xs, ys, grid, fmt=".1f")

        if fell_pts:
            ax.scatter(
                [p[0] for p in fell_pts],
                [p[1] for p in fell_pts],
                marker="x",
                color="#d62728",
                s=75,
                linewidths=2.0,
                label="Fell",
            )
        if no_ball_pts:
            ax.scatter(
                [p[0] for p in no_ball_pts],
                [p[1] for p in no_ball_pts],
                marker="^",
                color="#9467bd",
                s=70,
                linewidths=1.5,
                label="No ball",
            )
        if miss_pts:
            ax.scatter(
                [p[0] for p in miss_pts],
                [p[1] for p in miss_pts],
                marker="o",
                facecolors="none",
                edgecolors="#555555",
                s=65,
                linewidths=1.6,
                label="No kick",
            )

        ax.set_title(title)
        ax.set_xlabel("Relative Ball X — Forward (m)")
        ax.set_ylabel("Relative Ball Y — Left (m)")
        ax.set_xticks(xs)
        ax.set_yticks(ys)
        if fell_pts or no_ball_pts or miss_pts:
            ax.legend(fontsize=8, loc="upper right")

    sample_sc = ball_rows[0].scenario
    fig.suptitle(
        f"Full-System Kick Workspace (Vision + IPM) — {result.kick_config.model_path.name} "
        f"(angle={sample_sc.kick_angle_deg:+.0f}°, strength={sample_sc.kick_strength:.1f} m/s, "
        f"head={result.vision_config.head_mode})",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_vision_ipm_error_map(result: VisionKickBenchmarkResult, output_path: Path) -> Path | None:
    ball_rows = _extract_ball_grid_rows(result)
    xs = sorted({round(s.scenario.ball_pos_rel[0], 6) for s in ball_rows})
    ys = sorted({round(s.scenario.ball_pos_rel[1], 6) for s in ball_rows})
    if len(xs) < 2 or len(ys) < 2:
        return None

    x_idx = {v: i for i, v in enumerate(xs)}
    y_idx = {v: i for i, v in enumerate(ys)}
    det_grid = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)
    ipm_err_grid = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)
    filt_err_grid = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)
    bias_u = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)
    bias_v = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)

    for s in ball_rows:
        bx = round(s.scenario.ball_pos_rel[0], 6)
        by = round(s.scenario.ball_pos_rel[1], 6)
        ri, ci = y_idx[by], x_idx[bx]
        det_grid[ri, ci] = 100.0 * s.mean_vision_detection_rate
        if s.mean_ipm_error_m is not None:
            ipm_err_grid[ri, ci] = 100.0 * s.mean_ipm_error_m
        if s.mean_filter_error_m is not None:
            filt_err_grid[ri, ci] = 100.0 * s.mean_filter_error_m
        if s.mean_ipm_bias_x_m is not None and s.mean_ipm_bias_y_m is not None:
            bias_u[ri, ci] = s.mean_ipm_bias_x_m
            bias_v[ri, ci] = s.mean_ipm_bias_y_m

    dx = float(np.median(np.diff(xs)))
    dy = float(np.median(np.diff(ys)))
    extent = (xs[0] - 0.5 * dx, xs[-1] + 0.5 * dx, ys[0] - 0.5 * dy, ys[-1] + 0.5 * dy)

    fig = Figure(figsize=(15.5, 4.9), dpi=150)
    FigureCanvasAgg(fig)
    axes = fig.subplots(1, 3)

    im0 = axes[0].imshow(
        det_grid,
        origin="lower",
        extent=extent,
        aspect="auto",
        cmap="RdYlGn",
        vmin=0.0,
        vmax=100.0,
        interpolation="nearest",
    )
    fig.colorbar(im0, ax=axes[0], fraction=0.046, pad=0.04)
    _annotate_grid(axes[0], im0, xs, ys, det_grid, fmt=".0f")
    axes[0].set_title("Vision Detection Rate (%)")

    im1 = axes[1].imshow(
        ipm_err_grid,
        origin="lower",
        extent=extent,
        aspect="auto",
        cmap="magma_r",
        interpolation="nearest",
    )
    fig.colorbar(im1, ax=axes[1], fraction=0.046, pad=0.04)
    _annotate_grid(axes[1], im1, xs, ys, ipm_err_grid, fmt=".1f")
    if np.any(np.isfinite(bias_u)):
        gx, gy = np.meshgrid(xs, ys)
        mask = np.isfinite(bias_u) & np.isfinite(bias_v)
        axes[1].quiver(
            gx[mask],
            gy[mask],
            bias_u[mask],
            bias_v[mask],
            color="#00d4ff",
            angles="xy",
            scale_units="xy",
            scale=1.0,
            width=0.008,
            alpha=0.85,
            label="IPM bias (est - true)",
        )
        axes[1].legend(fontsize=7, loc="upper right")
    axes[1].set_title("Mean IPM Error (cm) + Bias Vectors")

    im2 = axes[2].imshow(
        filt_err_grid,
        origin="lower",
        extent=extent,
        aspect="auto",
        cmap="magma_r",
        interpolation="nearest",
    )
    fig.colorbar(im2, ax=axes[2], fraction=0.046, pad=0.04)
    _annotate_grid(axes[2], im2, xs, ys, filt_err_grid, fmt=".1f")
    axes[2].set_title("Mean Filtered Ball Error (cm)")

    for ax in axes:
        ax.set_xlabel("Relative Ball X — Forward (m)")
        ax.set_ylabel("Relative Ball Y — Left (m)")
        ax.set_xticks(xs)
        ax.set_yticks(ys)

    fig.suptitle(
        f"Vision & IPM Perception Error Map — head_mode={result.vision_config.head_mode}",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_kick_angle_accuracy(result: VisionKickBenchmarkResult, output_path: Path) -> Path | None:
    rows: list[VisionKickScenarioSummary] = [s for s in result.scenarios if s.scenario.group == "kick_angle"]
    if len(rows) < 3:
        return None
    rows.sort(key=lambda s: s.scenario.kick_angle_deg)

    fig = Figure(figsize=(11.5, 4.8), dpi=150)
    FigureCanvasAgg(fig)
    ax_ang, ax_spd = fig.subplots(1, 2)

    ok_rows = [s for s in rows if s.kick_succeeded and s.mean_angle_error_deg is not None]
    fail_rows = [s for s in rows if not s.kick_succeeded]

    all_cmd = [s.scenario.kick_angle_deg for s in rows]
    ax_ang.plot([min(all_cmd), max(all_cmd)], [min(all_cmd), max(all_cmd)], "--", color="#666666", label="Ideal 1:1")

    if ok_rows:
        cmd_ang = [s.scenario.kick_angle_deg for s in ok_rows]
        ach_ang = [s.scenario.kick_angle_deg + float(s.mean_angle_error_deg or 0.0) for s in ok_rows]
        ax_ang.plot(cmd_ang, ach_ang, "-o", color="#1f77b4", label="Achieved (vision+IPM)")
    if fail_rows:
        ax_ang.scatter(
            [s.scenario.kick_angle_deg for s in fail_rows],
            [s.scenario.kick_angle_deg for s in fail_rows],
            marker="x",
            color="#d62728",
            s=65,
            linewidths=1.8,
            label="Failed / No kick",
            zorder=5,
        )

    ax_ang.set_title("Commanded vs Achieved Launch Angle")
    ax_ang.set_xlabel("Commanded Kick Angle (deg)")
    ax_ang.set_ylabel("Achieved Launch Angle (deg)")
    ax_ang.grid(True, linestyle=":", alpha=0.5)
    ax_ang.legend(fontsize=8)

    if ok_rows:
        ax_spd.plot(
            [s.scenario.kick_angle_deg for s in ok_rows],
            [s.mean_peak_ball_speed for s in ok_rows],
            "-o",
            color="#2ca02c",
            label="Peak ball speed",
        )
        cmd_str = rows[0].scenario.kick_strength
        ax_spd.axhline(cmd_str, linestyle="--", color="#666666", label=f"Commanded ({cmd_str:.1f} m/s)")
    if fail_rows:
        ax_spd.scatter(
            [s.scenario.kick_angle_deg for s in fail_rows],
            [s.mean_peak_ball_speed for s in fail_rows],
            marker="x",
            color="#d62728",
            s=65,
            linewidths=1.8,
            label="Failed / No kick",
            zorder=5,
        )

    ax_spd.set_title("Peak Ball Speed vs Commanded Kick Angle")
    ax_spd.set_xlabel("Commanded Kick Angle (deg)")
    ax_spd.set_ylabel("Peak Horizontal Ball Speed (m/s)")
    ax_spd.grid(True, linestyle=":", alpha=0.5)
    ax_spd.legend(fontsize=8)

    sample_sc = rows[0].scenario
    fig.suptitle(
        f"Full-System Kick Angle Sweep — {result.kick_config.model_path.name} "
        f"(ball=({sample_sc.ball_pos_rel[0]:.2f}, {sample_sc.ball_pos_rel[1]:+.2f}) m, "
        f"strength={sample_sc.kick_strength:.1f} m/s)",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_kick_strength_curve(result: VisionKickBenchmarkResult, output_path: Path) -> Path | None:
    rows: list[VisionKickScenarioSummary] = [s for s in result.scenarios if s.scenario.group == "kick_strength"]
    if len(rows) < 3:
        return None
    rows.sort(key=lambda s: s.scenario.kick_strength)

    fig = Figure(figsize=(11.5, 4.8), dpi=150)
    FigureCanvasAgg(fig)
    ax_spd, ax_disp = fig.subplots(1, 2)

    ok_rows = [s for s in rows if s.kick_succeeded]
    fail_rows = [s for s in rows if not s.kick_succeeded]

    all_str = [s.scenario.kick_strength for s in rows]
    ax_spd.plot([min(all_str), max(all_str)], [min(all_str), max(all_str)], "--", color="#666666", label="Ideal 1:1")
    if ok_rows:
        ax_spd.errorbar(
            [s.scenario.kick_strength for s in ok_rows],
            [s.mean_peak_ball_speed for s in ok_rows],
            yerr=[s.std_peak_ball_speed for s in ok_rows] if result.sweep_config.trials_per_scenario > 1 else None,
            fmt="-o",
            color="#1f77b4",
            capsize=3,
            label="Achieved peak speed",
        )
    if fail_rows:
        ax_spd.scatter(
            [s.scenario.kick_strength for s in fail_rows],
            [s.mean_peak_ball_speed for s in fail_rows],
            marker="x",
            color="#d62728",
            s=65,
            linewidths=1.8,
            label="Failed / No kick",
            zorder=5,
        )

    ax_spd.set_title("Commanded Strength vs Peak Ball Speed")
    ax_spd.set_xlabel("Commanded Kick Strength (m/s)")
    ax_spd.set_ylabel("Peak Horizontal Ball Speed (m/s)")
    ax_spd.grid(True, linestyle=":", alpha=0.5)
    ax_spd.legend(fontsize=8)

    if ok_rows:
        ax_disp.plot(
            [s.scenario.kick_strength for s in ok_rows],
            [s.mean_ball_displacement for s in ok_rows],
            "-o",
            color="#ff7f0e",
            label="Ball displacement",
        )
    if fail_rows:
        ax_disp.scatter(
            [s.scenario.kick_strength for s in fail_rows],
            [s.mean_ball_displacement for s in fail_rows],
            marker="x",
            color="#d62728",
            s=65,
            linewidths=1.8,
            label="Failed / No kick",
            zorder=5,
        )

    ax_disp.set_title("Ball Displacement vs Commanded Strength")
    ax_disp.set_xlabel("Commanded Kick Strength (m/s)")
    ax_disp.set_ylabel("Ball Displacement (m)")
    ax_disp.grid(True, linestyle=":", alpha=0.5)
    ax_disp.legend(fontsize=8)

    sample_sc = rows[0].scenario
    fig.suptitle(
        f"Full-System Kick Strength Sweep — {result.kick_config.model_path.name} "
        f"(ball=({sample_sc.ball_pos_rel[0]:.2f}, {sample_sc.ball_pos_rel[1]:+.2f}) m, "
        f"angle={sample_sc.kick_angle_deg:+.0f}°)",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_vision_error_vs_kick_accuracy(result: VisionKickBenchmarkResult, output_path: Path) -> Path | None:
    pts_ang = [s for s in result.scenarios if s.mean_ipm_error_m is not None and s.mean_abs_angle_error_deg is not None]
    pts_spd = [s for s in result.scenarios if s.mean_filter_error_m is not None and s.mean_speed_error is not None]
    if len(pts_ang) < 2 and len(pts_spd) < 2:
        return None

    fig = Figure(figsize=(11.5, 4.6), dpi=150)
    FigureCanvasAgg(fig)
    ax_l, ax_r = fig.subplots(1, 2)

    if pts_ang:
        ok = [s for s in pts_ang if s.kick_succeeded]
        bad = [s for s in pts_ang if not s.kick_succeeded]
        if ok:
            ax_l.scatter(
                [100.0 * float(s.mean_ipm_error_m or 0.0) for s in ok],
                [float(s.mean_abs_angle_error_deg or 0.0) for s in ok],
                color="#1f77b4",
                alpha=0.8,
                label="Kick OK",
            )
        if bad:
            ax_l.scatter(
                [100.0 * float(s.mean_ipm_error_m or 0.0) for s in bad],
                [float(s.mean_abs_angle_error_deg or 0.0) for s in bad],
                marker="x",
                color="#d62728",
                s=60,
                label="Failed",
            )
        ax_l.legend(fontsize=8)
    ax_l.set_title("IPM Error vs Kick Launch Angle Error")
    ax_l.set_xlabel("Mean IPM Error (cm)")
    ax_l.set_ylabel("|Launch Angle Error| (deg)")
    ax_l.grid(True, linestyle=":", alpha=0.5)

    if pts_spd:
        ok = [s for s in pts_spd if s.kick_succeeded]
        bad = [s for s in pts_spd if not s.kick_succeeded]
        if ok:
            ax_r.scatter(
                [100.0 * float(s.mean_filter_error_m or 0.0) for s in ok],
                [abs(float(s.mean_speed_error or 0.0)) for s in ok],
                color="#2ca02c",
                alpha=0.8,
                label="Kick OK",
            )
        if bad:
            ax_r.scatter(
                [100.0 * float(s.mean_filter_error_m or 0.0) for s in bad],
                [abs(float(s.mean_speed_error or 0.0)) for s in bad],
                marker="x",
                color="#d62728",
                s=60,
                label="Failed",
            )
        ax_r.legend(fontsize=8)
    ax_r.set_title("Filtered Ball Error vs Kick Speed Error")
    ax_r.set_xlabel("Mean Filtered Ball Error (cm)")
    ax_r.set_ylabel("|Speed Error| (m/s)")
    ax_r.grid(True, linestyle=":", alpha=0.5)

    fig.suptitle(f"Perception Error Impact on Kick Performance — {result.kick_config.model_path.name}", fontsize=12)
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def save_vision_kick_plots(result: VisionKickBenchmarkResult, output_dir: Path) -> list[Path]:
    """Generate and save all applicable matplotlib plots for full-system vision+IPM kick results."""
    output_dir.mkdir(parents=True, exist_ok=True)
    saved: list[Path] = []
    for plot_fn, filename in (
        (_plot_ball_position_heatmap, "ball_position_heatmap.png"),
        (_plot_vision_ipm_error_map, "vision_ipm_error_map.png"),
        (_plot_kick_angle_accuracy, "kick_angle_accuracy.png"),
        (_plot_kick_strength_curve, "kick_strength_curve.png"),
        (_plot_vision_error_vs_kick_accuracy, "vision_error_vs_kick_accuracy.png"),
    ):
        path = plot_fn(result, output_dir / filename)
        if path is not None:
            saved.append(path)
    return saved
