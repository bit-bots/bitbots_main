"""Terminal summary tables, JSON/CSV export, and headless matplotlib plotting for kick evaluation results."""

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

from bitbots_rl_motion.evaluation.kick_sweep import (
    KickBenchmarkResult,
    KickGroupSummary,
    KickScenarioSummary,
)
from bitbots_rl_motion.evaluation.state import atomic_write_json, atomic_write_via_temp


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

    def _write_summary(tmp_path: Path) -> None:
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

    def _write_scenarios(tmp_path: Path) -> None:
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
                ]
            )
            for s in result.scenarios:
                sc = s.scenario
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
                    ]
                )

    atomic_write_via_temp(summary_path, _write_summary)
    atomic_write_via_temp(scenarios_path, _write_scenarios)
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
