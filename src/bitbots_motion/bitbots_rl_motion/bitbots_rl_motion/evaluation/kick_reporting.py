"""Terminal summary tables, JSON/CSV export, and headless matplotlib plotting for kick evaluation results."""

from __future__ import annotations

import csv
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import PolyCollection
from matplotlib.figure import Figure
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

from bitbots_rl_motion.evaluation.kick_envelope import (
    KICK_ENVELOPE_FILENAME,
    KickEnvelope,
    KickValidityCriteria,
)
from bitbots_rl_motion.evaluation.kick_sweep import (
    KickBenchmarkResult,
    KickGroupSummary,
    KickScenarioSummary,
)
from bitbots_rl_motion.evaluation.state import atomic_temp_path, atomic_write_json, atomic_write_via_temp


def _fmt_pct(rate: float) -> str:
    return f"{100.0 * rate:.0f}%"


def _fmt_opt(val: float | None, fmt: str = ".2f", suffix: str = "") -> str:
    if val is None:
        return "—"
    return f"{val:{fmt}}{suffix}"


def print_kick_summary(result: KickBenchmarkResult, console: Console | None = None) -> None:
    """Render a readable summary of the kick evaluation benchmark to the terminal."""
    out = console or Console()

    settle_desc = (
        f"settle={result.stance.settle_duration:.2f}s via {result.settle_walk_model}"
        if result.settle_walk_model is not None
        else "static (no walk settle)"
    )
    meta_lines = [
        f"[bold]Kick policy:[/bold] {result.kick_config.policy_type} ({result.kick_config.model_path.name})",
        f"[bold]Config:[/bold] {result.kick_config.config_path}",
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
    out.print(Panel("\n".join(meta_lines), title="RL Kick Policy Evaluation", expand=False))

    # Group-level summary table.
    grp_table = Table(show_header=True, header_style="bold cyan")
    grp_table.add_column("Group", style="bold", no_wrap=True)
    grp_table.add_column("N", justify="right")
    grp_table.add_column("Survived", justify="right")
    grp_table.add_column("Contact", justify="right")
    grp_table.add_column("Kick OK", justify="right")
    grp_table.add_column("Mean Speed", justify="right")
    grp_table.add_column("Mean |Spd Err|", justify="right")
    grp_table.add_column("Mean |Ang Err|", justify="right")
    grp_table.add_column("Contact Time", justify="right")

    def _add_group_row(g: KickGroupSummary, style: str | None = None) -> None:
        grp_table.add_row(
            g.group,
            str(g.num_scenarios),
            _fmt_pct(g.survival_rate),
            _fmt_pct(g.contact_rate),
            _fmt_pct(g.kick_success_rate),
            _fmt_opt(g.mean_peak_ball_speed, ".2f", " m/s"),
            _fmt_opt(g.mean_abs_speed_error, ".2f", " m/s"),
            _fmt_opt(g.mean_abs_angle_error_deg, ".1f", " deg"),
            _fmt_opt(g.mean_time_to_contact, ".2f", " s"),
            style=style,
        )

    for grp in result.group_summaries:
        _add_group_row(grp)
    if len(result.group_summaries) > 1:
        grp_table.add_section()
        _add_group_row(result.overall_summary, style="bold")

    out.print(grp_table)

    # Show per-scenario detail for 1D sweeps (angles, strengths) or small benchmarks, plus any failures.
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
        det_table.add_column("Peak Speed", justify="right")
        det_table.add_column("Launch / Err", justify="right")
        det_table.add_column("Contact", justify="right")

        for s in detail_rows:
            sc = s.scenario
            if not s.survived:
                reason = s.fall_reasons[0] if s.fall_reasons else "fall"
                status = f"[red]FELL ({reason})[/red]"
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
                f"{s.mean_peak_ball_speed:.2f} m/s",
                ang_str,
                _fmt_opt(s.mean_time_to_contact, ".2f", "s"),
            )
        out.print(det_table)


def kick_result_to_dict(result: KickBenchmarkResult) -> dict[str, Any]:
    """Convert KickBenchmarkResult to a JSON-serializable dictionary."""
    return {
        "metadata": {
            "policy_type": result.kick_config.policy_type,
            "config_path": str(result.kick_config.config_path),
            "model_path": str(result.kick_config.model_path),
            "robot_xml_path": str(result.robot_xml_path),
            "control_dt": result.kick_config.control_dt,
            "elapsed_wall_sec": result.elapsed_wall_sec,
        },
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


def save_kick_json(result: KickBenchmarkResult, output_path: Path) -> Path:
    """Atomically write full structured kick benchmark results to JSON."""
    return atomic_write_json(output_path, kick_result_to_dict(result))


def save_kick_csvs(result: KickBenchmarkResult, output_dir: Path) -> tuple[Path, Path]:
    """Atomically write group-level summary.csv and per-scenario scenarios.csv."""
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
                        rx,
                        ry,
                        s.std_ball_rest_pos_m,
                        s.mean_ball_rest_displacement,
                        s.std_ball_rest_displacement,
                    ]
                )

    return summary_path, scenarios_path


def _plot_ball_position_heatmap(result: KickBenchmarkResult, output_path: Path) -> Path | None:
    ball_rows = [s for s in result.scenarios if s.scenario.group == "ball_position"]
    if not ball_rows:
        # Also support a single-(angle, strength) grid preset slice.
        angles = {s.scenario.kick_angle_deg for s in result.scenarios}
        strengths = {s.scenario.kick_strength for s in result.scenarios}
        if len(angles) == 1 and len(strengths) == 1:
            ball_rows = list(result.scenarios)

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
    miss_pts: list[tuple[float, float]] = []

    for s in ball_rows:
        bx = round(s.scenario.ball_pos_rel[0], 6)
        by = round(s.scenario.ball_pos_rel[1], 6)
        ri, ci = y_idx[by], x_idx[bx]
        if not s.survived:
            fell_pts.append((bx, by))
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

        # Annotate cell values with luminance-adaptive text color when the grid is compact.
        if len(xs) * len(ys) <= 49:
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
                            f"{val:.1f}",
                            ha="center",
                            va="center",
                            fontsize=7,
                            color=text_color,
                            fontweight="bold",
                        )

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
        if fell_pts or miss_pts:
            ax.legend(fontsize=8, loc="upper right")

    sample_sc = ball_rows[0].scenario
    fig.suptitle(
        f"Kick Workspace vs Ball Position — {result.kick_config.model_path.name} "
        f"(angle={sample_sc.kick_angle_deg:+.0f}°, strength={sample_sc.kick_strength:.1f} m/s)",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_kick_angle_accuracy(result: KickBenchmarkResult, output_path: Path) -> Path | None:
    rows: list[KickScenarioSummary] = [s for s in result.scenarios if s.scenario.group == "kick_angle"]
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
        # Plot cmd + signed error so angles near +/-180 stay continuous on the curve.
        ach_ang = [s.scenario.kick_angle_deg + float(s.mean_angle_error_deg or 0.0) for s in ok_rows]
        ax_ang.plot(cmd_ang, ach_ang, "-o", color="#1f77b4", linewidth=1.8, markersize=5, label="Achieved launch angle")

        ax_spd.plot(
            cmd_ang,
            [s.mean_peak_ball_speed for s in ok_rows],
            "-o",
            color="#2ca02c",
            linewidth=1.8,
            markersize=5,
            label="Peak ball speed (m/s)",
        )
        ax_err = ax_spd.twinx()
        ax_err.plot(
            cmd_ang,
            [float(s.mean_abs_angle_error_deg or 0.0) for s in ok_rows],
            "--s",
            color="#ff7f0e",
            linewidth=1.4,
            markersize=4,
            label="|Angle error| (deg)",
        )
        ax_err.set_ylabel("|Angle Error| (deg)", color="#ff7f0e")
        ax_err.tick_params(axis="y", labelcolor="#ff7f0e")
        ax_err.legend(fontsize=8, loc="upper right")

    if fail_rows:
        fail_x = [s.scenario.kick_angle_deg for s in fail_rows]
        ax_ang.scatter(
            fail_x, fail_x, marker="x", color="#d62728", s=70, linewidths=2.0, zorder=5, label="Fell / No kick"
        )
        ax_spd.scatter(
            fail_x,
            [0.0] * len(fail_x),
            marker="x",
            color="#d62728",
            s=70,
            linewidths=2.0,
            zorder=5,
            label="Fell / No kick",
        )

    target_strength = rows[0].scenario.kick_strength
    ax_spd.axhline(
        target_strength, color="#666666", linestyle=":", linewidth=1.1, label=f"Target ({target_strength:.1f} m/s)"
    )

    ax_ang.grid(True, linestyle="--", alpha=0.35)
    ax_ang.set_title("Commanded vs Achieved Launch Angle")
    ax_ang.set_xlabel("Commanded Kick Angle (deg)")
    ax_ang.set_ylabel("Achieved Launch Angle (deg)")
    ax_ang.legend(fontsize=8, loc="best")

    ax_spd.grid(True, linestyle="--", alpha=0.35)
    ax_spd.set_title("Ball Speed & Angle Error vs Commanded Angle")
    ax_spd.set_xlabel("Commanded Kick Angle (deg)")
    ax_spd.set_ylabel("Peak Ball Speed (m/s)", color="#2ca02c")
    ax_spd.tick_params(axis="y", labelcolor="#2ca02c")
    ax_spd.legend(fontsize=8, loc="upper left")

    bp = rows[0].scenario.ball_pos_rel
    fig.suptitle(
        f"Kick Angle Sweep — {result.kick_config.model_path.name} "
        f"(ball=({bp[0]:.2f}, {bp[1]:+.2f}) m, strength={target_strength:.1f} m/s)",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def _plot_kick_strength_curve(result: KickBenchmarkResult, output_path: Path) -> Path | None:
    rows: list[KickScenarioSummary] = [s for s in result.scenarios if s.scenario.group == "kick_strength"]
    if len(rows) < 3:
        return None
    rows.sort(key=lambda s: s.scenario.kick_strength)

    fig = Figure(figsize=(11.5, 4.8), dpi=150)
    FigureCanvasAgg(fig)
    ax_spd, ax_dist = fig.subplots(1, 2)

    ok_rows = [s for s in rows if s.kick_succeeded]
    fail_rows = [s for s in rows if not s.kick_succeeded]

    all_str = [s.scenario.kick_strength for s in rows]
    ax_spd.plot([0.0, max(all_str)], [0.0, max(all_str)], "--", color="#666666", label="Ideal 1:1")

    if ok_rows:
        xs = np.array([s.scenario.kick_strength for s in ok_rows], dtype=np.float64)
        ys = np.array([s.mean_peak_ball_speed for s in ok_rows], dtype=np.float64)
        stds = np.array([s.std_peak_ball_speed for s in ok_rows], dtype=np.float64)
        ax_spd.plot(xs, ys, "-o", color="#1f77b4", linewidth=1.8, markersize=5, label="Peak ball speed")
        if np.any(stds > 0.0):
            ax_spd.fill_between(xs, ys - stds, ys + stds, color="#1f77b4", alpha=0.18, label="±1 std")

        ax_dist.plot(
            xs,
            [s.mean_ball_displacement for s in ok_rows],
            "-o",
            color="#2ca02c",
            linewidth=1.8,
            markersize=5,
            label="Ball travel distance (m)",
        )
        ax_err = ax_dist.twinx()
        ax_err.plot(
            xs,
            [float(s.mean_abs_angle_error_deg or 0.0) for s in ok_rows],
            "--s",
            color="#ff7f0e",
            linewidth=1.4,
            markersize=4,
            label="|Angle error| (deg)",
        )
        ax_err.set_ylabel("|Angle Error| (deg)", color="#ff7f0e")
        ax_err.tick_params(axis="y", labelcolor="#ff7f0e")
        ax_err.legend(fontsize=8, loc="upper right")

    if fail_rows:
        fail_x = [s.scenario.kick_strength for s in fail_rows]
        ax_spd.scatter(
            fail_x,
            [0.0] * len(fail_x),
            marker="x",
            color="#d62728",
            s=70,
            linewidths=2.0,
            zorder=5,
            label="Fell / No kick",
        )
        ax_dist.scatter(
            fail_x,
            [0.0] * len(fail_x),
            marker="x",
            color="#d62728",
            s=70,
            linewidths=2.0,
            zorder=5,
            label="Fell / No kick",
        )

    ax_spd.grid(True, linestyle="--", alpha=0.35)
    ax_spd.set_title("Commanded Strength vs Peak Ball Speed")
    ax_spd.set_xlabel("Commanded Kick Strength (m/s)")
    ax_spd.set_ylabel("Peak Ball Speed (m/s)")
    ax_spd.legend(fontsize=8, loc="best")

    ax_dist.grid(True, linestyle="--", alpha=0.35)
    ax_dist.set_title("Ball Travel Distance & Angle Error vs Strength")
    ax_dist.set_xlabel("Commanded Kick Strength (m/s)")
    ax_dist.set_ylabel("Ball Displacement (m)", color="#2ca02c")
    ax_dist.tick_params(axis="y", labelcolor="#2ca02c")
    ax_dist.legend(fontsize=8, loc="upper left")

    bp = rows[0].scenario.ball_pos_rel
    ang = rows[0].scenario.kick_angle_deg
    fig.suptitle(
        f"Kick Strength Sweep — {result.kick_config.model_path.name} "
        f"(ball=({bp[0]:.2f}, {bp[1]:+.2f}) m, angle={ang:+.0f}°)",
        fontsize=12,
    )
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def save_kick_plots(result: KickBenchmarkResult, output_dir: Path) -> list[Path]:
    """Generate and save matplotlib summary figures for kick evaluation into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    generated: list[Path] = []

    heatmap = _plot_ball_position_heatmap(result, output_dir / "ball_position_heatmap.png")
    if heatmap is not None:
        generated.append(heatmap)

    angle_plot = _plot_kick_angle_accuracy(result, output_dir / "kick_angle_accuracy.png")
    if angle_plot is not None:
        generated.append(angle_plot)

    strength_plot = _plot_kick_strength_curve(result, output_dir / "kick_strength_curve.png")
    if strength_plot is not None:
        generated.append(strength_plot)

    return generated


def save_kick_envelope(envelope: KickEnvelope, output_dir: Path) -> Path:
    """Atomically save `kick_envelope.json` into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    return envelope.save(output_dir / KICK_ENVELOPE_FILENAME)


def print_kick_envelope_summary(envelope: KickEnvelope, console: Console | None = None) -> None:
    """Print a concise terminal summary of a `KickEnvelope` and its inverse-mapping coverage."""
    out = console or Console()
    areas = [envelope.reachable_area_m2(bp) for bp in envelope.valid_ball_positions]
    kickable_count = sum(1 for a in areas if a > 0.0)
    rt = envelope.evaluate_roundtrip_accuracy()
    c = envelope.criteria
    valid_pct = (
        100.0 * envelope.num_valid_scenarios / envelope.num_total_scenarios if envelope.num_total_scenarios else 0.0
    )
    std_desc = (
        "off"
        if c.max_landing_std_atol is None
        else f"{c.max_landing_std_atol:.2f} m + {100.0 * c.max_landing_std_rtol:.0f}%*dist"
    )
    lines = [
        f"[bold]Grid:[/bold] {len(envelope.ball_xs)}×{len(envelope.ball_ys)} ball positions, "
        f"{len(envelope.angles_deg)} angles, {len(envelope.strengths)} strengths "
        f"({envelope.num_valid_scenarios}/{envelope.num_total_scenarios} valid = {valid_pct:.1f}%)",
        f"[bold]Kickable ball positions:[/bold] {kickable_count}/{len(envelope.slices)} "
        f"(mean reachable area={float(np.mean(areas)):.1f} m²)"
        if areas
        else f"[bold]Kickable ball positions:[/bold] 0/{len(envelope.slices)}",
        f"[bold]Validity criteria:[/bold] surv>={c.min_survival_rate:.2f}, succ>={c.min_kick_success_rate:.2f}, "
        f"acq>={c.min_acquisition_rate:.2f}, max_std={std_desc}, "
        f"max_ang_err={_fmt_opt(c.max_angle_error_deg, '.1f', '°')}",
        f"[bold]Inverse roundtrip:[/bold] recovered {rt['recovered_points']}/{rt['total_valid_points']} "
        f"({100.0 * float(rt['recovery_rate'] or 0.0):.1f}%), "
        f"mean pos err={_fmt_opt(rt['mean_position_error_m'], '.3f', ' m')}, "
        f"mean ang err={_fmt_opt(rt['mean_angle_error_deg'], '.2f', '°')}",
    ]
    out.print(Panel("\n".join(lines), title="Kick Envelope & Inverse Mapper", expand=False))


def _plot_kick_envelope_workspace(envelope: KickEnvelope, output_path: Path) -> Path | None:
    """Plot a spatial grid of reachable landing zones for each measured `(ball_x, ball_y)` position."""
    if not envelope.ball_xs or not envelope.ball_ys or len(envelope.angles_deg) < 2 or len(envelope.strengths) < 2:
        return None
    if envelope.num_valid_scenarios == 0:
        return None

    # Layout rows = ball_y descending (+y left at top), cols = ball_x ascending (+x forward to right).
    xs = list(envelope.ball_xs)
    ys = list(reversed(envelope.ball_ys))
    # Cap subplot grid to keep figures legible if user sweeps a very dense ball grid.
    if len(xs) > 6:
        idx = np.linspace(0, len(xs) - 1, 6, dtype=int)
        xs = [xs[int(i)] for i in idx]
    if len(ys) > 6:
        idx = np.linspace(0, len(ys) - 1, 6, dtype=int)
        ys = [ys[int(i)] for i in idx]

    nrows, ncols = len(ys), len(xs)
    fig = Figure(figsize=(3.3 * ncols + 1.0, 3.1 * nrows + 0.9), dpi=150)
    FigureCanvasAgg(fig)
    axes_raw = fig.subplots(nrows, ncols, squeeze=False)

    # Determine shared x/y limits across all rendered panels for easy comparison.
    all_x: list[float] = [0.0]
    all_y: list[float] = [0.0]
    meshes: dict[tuple[float, float], tuple[np.ndarray, np.ndarray, np.ndarray] | None] = {}
    for by in ys:
        for bx in xs:
            tris = envelope.reachable_triangles((bx, by))
            meshes[(bx, by)] = tris
            if tris is not None:
                all_x.extend(tris[0][..., 0].ravel().tolist())
                all_y.extend(tris[0][..., 1].ravel().tolist())

    pad = 0.5
    xlim = (min(all_x) - pad, max(all_x) + pad)
    ylim = (min(all_y) - pad, max(all_y) + pad)
    s_min = float(min(envelope.strengths))
    s_max = float(max(envelope.strengths))
    last_poly: Any = None

    for ri, by in enumerate(ys):
        for ci, bx in enumerate(xs):
            ax = axes_raw[ri][ci]
            tris = meshes[(bx, by)]
            if tris is not None:
                tri_xy, tri_str, _ = tris
                # Swap axes to show +x forward pointing UP or keep standard (+x right, +y up).
                # Keep standard robot frame (+x forward = right, +y left = up) consistent with walk plots.
                poly = PolyCollection(
                    list(tri_xy),
                    array=np.mean(tri_str, axis=1),
                    cmap="viridis",
                    clim=(s_min, s_max),
                    edgecolors="none",
                    alpha=0.85,
                )
                ax.add_collection(poly)
                last_poly = poly
            else:
                ax.text(0.5, 0.5, "No valid kicks", transform=ax.transAxes, ha="center", va="center", color="#999999")

            ax.scatter(
                [0.0],
                [0.0],
                marker="^",
                color="#111111",
                s=35,
                zorder=5,
                label="Robot" if ri == 0 and ci == 0 else None,
            )
            ax.scatter(
                [bx],
                [by],
                marker="o",
                color="#d62728",
                s=30,
                zorder=6,
                label="Ball start" if ri == 0 and ci == 0 else None,
            )
            ax.set_xlim(*xlim)
            ax.set_ylim(*ylim)
            ax.set_aspect("equal", adjustable="box")
            ax.grid(True, linestyle=":", alpha=0.4)
            ax.set_title(f"ball=({bx:.2f}, {by:+.2f}) m", fontsize=8.5)
            if ri == nrows - 1:
                ax.set_xlabel("Target X (m)", fontsize=8)
            if ci == 0:
                ax.set_ylabel("Target Y (m)", fontsize=8)
            ax.tick_params(labelsize=7)

    if last_poly is not None:
        cbar = fig.colorbar(last_poly, ax=axes_raw.ravel().tolist(), fraction=0.025, pad=0.02)
        cbar.set_label("Required Kick Strength (m/s)")

    model_label = Path(str(envelope.metadata.get("model_path", "kick_policy"))).name
    fig.suptitle(f"Reachable Ball Resting Envelope per Relative Ball Pose — {model_label}", fontsize=12)
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png", bbox_inches="tight"))
    return output_path


def _plot_kick_envelope_mapping(envelope: KickEnvelope, output_path: Path) -> Path | None:
    """Plot 3-panel envelope summary: ball workspace area, central polar fan, and distance-vs-strength map."""
    if envelope.num_valid_scenarios == 0:
        return None

    fig = Figure(figsize=(15.5, 4.8), dpi=150)
    FigureCanvasAgg(fig)
    ax_ws, ax_fan, ax_cal = fig.subplots(1, 3)

    # Panel 1: Valid ball workspace colored by reachable landing area (m^2)
    xs = list(envelope.ball_xs)
    ys = list(envelope.ball_ys)
    if len(xs) >= 2 and len(ys) >= 2:
        area_grid = np.full((len(ys), len(xs)), np.nan, dtype=np.float64)
        for ri, by in enumerate(ys):
            for ci, bx in enumerate(xs):
                area = envelope.reachable_area_m2((bx, by))
                if area > 0.0:
                    area_grid[ri, ci] = area
        dx = float(np.median(np.diff(xs)))
        dy = float(np.median(np.diff(ys)))
        extent = (xs[0] - 0.5 * dx, xs[-1] + 0.5 * dx, ys[0] - 0.5 * dy, ys[-1] + 0.5 * dy)
        im = ax_ws.imshow(
            area_grid, origin="lower", extent=extent, aspect="auto", cmap="viridis", interpolation="nearest"
        )
        fig.colorbar(im, ax=ax_ws, fraction=0.046, pad=0.04, label="Reachable Area (m²)")
        ax_ws.set_xticks(xs)
        ax_ws.set_yticks(ys)
    else:
        bxs = [sl.ball_pos_rel[0] for sl in envelope.slices]
        bys = [sl.ball_pos_rel[1] for sl in envelope.slices]
        areas = [envelope.reachable_area_m2(sl.ball_pos_rel) for sl in envelope.slices]
        sc = ax_ws.scatter(bxs, bys, c=areas, cmap="viridis", s=120)
        fig.colorbar(sc, ax=ax_ws, fraction=0.046, pad=0.04, label="Reachable Area (m²)")
    ax_ws.set_title("Kickable Ball Workspace")
    ax_ws.set_xlabel("Relative Ball X — Forward (m)")
    ax_ws.set_ylabel("Relative Ball Y — Left (m)")
    ax_ws.grid(True, linestyle=":", alpha=0.4)

    # Panel 2: Reachable landing fan at the central kickable ball position
    best_slice = max(envelope.slices, key=lambda sl: (envelope.reachable_area_m2(sl.ball_pos_rel), sl.valid_count))
    bp = best_slice.ball_pos_rel
    tris = envelope.reachable_triangles(bp)
    if tris is not None:
        tri_xy, tri_str, _ = tris
        poly = PolyCollection(
            list(tri_xy),
            array=np.mean(tri_str, axis=1),
            cmap="viridis",
            edgecolors="white",
            linewidths=0.25,
            alpha=0.85,
        )
        ax_fan.add_collection(poly)
        fig.colorbar(poly, ax=ax_fan, fraction=0.046, pad=0.04, label="Strength (m/s)")
    valid_pts = [p for p in best_slice.points if p.valid and p.rest_pos_rel is not None]
    if valid_pts:
        ax_fan.scatter(
            [p.rest_pos_rel[0] for p in valid_pts if p.rest_pos_rel is not None],
            [p.rest_pos_rel[1] for p in valid_pts if p.rest_pos_rel is not None],
            s=14,
            color="#111111",
            alpha=0.65,
            zorder=4,
            label="Measured rest pos",
        )
    ax_fan.scatter([0.0], [0.0], marker="^", color="#111111", s=55, zorder=5, label="Robot")
    ax_fan.scatter([bp[0]], [bp[1]], marker="o", color="#d62728", s=45, zorder=6, label="Ball start")
    ax_fan.autoscale()
    ax_fan.set_aspect("equal", adjustable="box")
    ax_fan.set_title(f"Landing Map at ball=({bp[0]:.2f}, {bp[1]:+.2f}) m")
    ax_fan.set_xlabel("Target Resting X (m)")
    ax_fan.set_ylabel("Target Resting Y (m)")
    ax_fan.grid(True, linestyle=":", alpha=0.4)
    ax_fan.legend(fontsize=7, loc="best")

    # Panel 3: Empirical Strength -> Resting Distance curve across all valid points (colored by |angle|)
    all_str: list[float] = []
    all_dist: list[float] = []
    all_abs_ang: list[float] = []
    for sl in envelope.slices:
        for pt in sl.points:
            if pt.valid and pt.rest_displacement is not None:
                all_str.append(pt.kick_strength)
                all_dist.append(pt.rest_displacement)
                all_abs_ang.append(abs(pt.kick_angle_deg))
    if all_str:
        sc3 = ax_cal.scatter(all_str, all_dist, c=all_abs_ang, cmap="plasma", alpha=0.65, s=18)
        fig.colorbar(sc3, ax=ax_cal, fraction=0.046, pad=0.04, label="|Command Angle| (deg)")
    ax_cal.set_title("Commanded Strength vs Ball Resting Distance")
    ax_cal.set_xlabel("Commanded Kick Strength (m/s)")
    ax_cal.set_ylabel("Achieved Resting Distance (m)")
    ax_cal.grid(True, linestyle=":", alpha=0.4)

    model_label = Path(str(envelope.metadata.get("model_path", "kick_policy"))).name
    fig.suptitle(f"Kick Envelope Diagnostics — {model_label}", fontsize=12)
    fig.tight_layout()
    atomic_write_via_temp(output_path, lambda tmp: fig.savefig(tmp, dpi=150, format="png"))
    return output_path


def save_kick_envelope_plots(envelope: KickEnvelope, output_dir: Path) -> list[Path]:
    """Generate and save kick envelope visualization figures into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    saved: list[Path] = []
    for plot_fn, filename in (
        (_plot_kick_envelope_workspace, "kick_envelope_workspace.png"),
        (_plot_kick_envelope_mapping, "kick_envelope_mapping.png"),
    ):
        path = plot_fn(envelope, output_dir / filename)
        if path is not None:
            saved.append(path)
    return saved


def reanalyze_kick_results(
    results_json_path: Path,
    output_dir: Path,
    *,
    criteria: KickValidityCriteria | None = None,
    generate_plots: bool = True,
) -> tuple[KickEnvelope, list[Path]]:
    """Rebuild `kick_envelope.json` and envelope plots from an existing `results.json` without re-simulating."""
    envelope = KickEnvelope.from_results_json(results_json_path, criteria=criteria)
    output_dir = output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    written: list[Path] = [save_kick_envelope(envelope, output_dir)]
    if generate_plots:
        written.extend(save_kick_envelope_plots(envelope, output_dir))
    return envelope, written
