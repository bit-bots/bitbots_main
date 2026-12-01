"""Terminal summary tables, JSON/CSV export, and diagnostic plots for kick envelope probe validation."""

from __future__ import annotations

import csv
import math
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.cm import ScalarMappable
from matplotlib.colors import Normalize
from matplotlib.figure import Figure
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

from bitbots_rl_motion.evaluation.kick_probe import (
    DistanceBandSummary,
    KickProbeEvaluationResult,
    KickProbeOutcome,
    KickTransferComparison,
)
from bitbots_rl_motion.evaluation.state import atomic_temp_path, atomic_write_json


def _fmt_pct(rate: float | None) -> str:
    if rate is None:
        return "—"
    return f"{100.0 * rate:.0f}%"


def _fmt_opt(val: float | None, fmt: str = ".2f", suffix: str = "") -> str:
    if val is None or not math.isfinite(val):
        return "—"
    return f"{val:{fmt}}{suffix}"


def _fmt_signed(val: float | None, fmt: str = "+.2f", suffix: str = "") -> str:
    if val is None or not math.isfinite(val):
        return "—"
    return f"{val:{fmt}}{suffix}"


def _add_band_row(table: Table, band: DistanceBandSummary, *, is_vision: bool, style: str | None = None) -> None:
    rel_str = "—" if band.mean_relative_error is None else f"{100.0 * band.mean_relative_error:.1f}%"
    row: list[str] = [
        band.label,
        f"{band.num_succeeded_probes}/{band.num_probes}",
        _fmt_pct(band.survival_rate),
        _fmt_pct(band.kick_success_rate),
    ]
    if is_vision:
        row.append(_fmt_pct(band.acquisition_rate))
    row.extend(
        [
            _fmt_opt(band.mean_landing_error_m, ".2f", " m"),
            _fmt_opt(band.median_landing_error_m, ".2f", " m"),
            _fmt_opt(band.p90_landing_error_m, ".2f", " m"),
            rel_str,
            _fmt_signed(band.mean_distance_error_m, "+.2f", " m"),
            _fmt_opt(band.mean_abs_direction_error_deg, ".1f", "°"),
        ]
    )
    if is_vision:
        row.extend(
            [
                _fmt_opt(band.mean_pre_kick_error_m, ".3f", " m"),
                _fmt_opt(band.mean_ipm_error_m, ".3f", " m"),
            ]
        )
    table.add_row(*row, style=style)


def print_probe_summary(result: KickProbeEvaluationResult, console: Console | None = None) -> None:
    """Render a Rich summary panel and per-distance-band accuracy table for a probe evaluation."""
    out = console or Console()
    is_vision = result.backend == "vision"
    cmd_source = (
        "perceived ball -> envelope.map_kick()"
        if (is_vision and result.command_from_perceived_ball)
        else "ground-truth ball -> envelope.map_kick()"
    )
    settle_desc = (
        f"settle={result.stance.settle_duration:.2f}s via {result.settle_walk_model}"
        if result.settle_walk_model is not None
        else "static (no walk settle)"
    )
    meta_lines = [
        f"[bold]Backend:[/bold] {result.backend} | [bold]Command source:[/bold] {cmd_source}",
        f"[bold]Envelope:[/bold] {result.envelope_path if result.envelope_path is not None else '(in-memory)'}",
        f"[bold]Kick policy:[/bold] {result.policy_type} ({result.model_path.name})",
        f"[bold]Stance:[/bold] {result.stance.name} "
        f"({settle_desc}, z={result.settled_base_z:.3f} m, tilt={result.settled_tilt_deg:.1f}°)",
        f"[bold]Probes:[/bold] {len(result.outcomes)} ({result.sampling}, seed={result.seed}, "
        f"trials/probe={result.trials_per_probe}, elapsed={result.elapsed_wall_sec:.1f}s)",
    ]
    title = (
        "Kick Envelope Probe Validation — Vision Stack" if is_vision else "Kick Envelope Probe Validation — Headless"
    )
    out.print(Panel("\n".join(meta_lines), title=title, expand=False))

    table = Table(show_header=True, header_style="bold cyan")
    table.add_column("Band", style="bold", no_wrap=True)
    table.add_column("OK/N", justify="right")
    table.add_column("Surv", justify="right")
    table.add_column("Kick OK", justify="right")
    if is_vision:
        table.add_column("Acq", justify="right")
    table.add_column("Mean Err", justify="right")
    table.add_column("Med Err", justify="right")
    table.add_column("P90 Err", justify="right")
    table.add_column("Rel Err", justify="right")
    table.add_column("Dist Bias", justify="right")
    table.add_column("|Dir Err|", justify="right")
    if is_vision:
        table.add_column("PreErr", justify="right")
        table.add_column("IPMErr", justify="right")

    for band in result.distance_bands:
        _add_band_row(table, band, is_vision=is_vision)
    if result.distance_bands:
        table.add_section()
    _add_band_row(table, result.overall, is_vision=is_vision, style="bold")
    out.print(table)


def print_transfer_comparison(comp: KickTransferComparison, console: Console | None = None) -> None:
    """Render a side-by-side Rich table quantifying headless-to-vision envelope transferability."""
    out = console or Console()
    n_total = len(comp.headless.outcomes)
    panel_lines = [
        f"[bold]Paired probes (both succeeded):[/bold] {comp.num_paired_both_succeeded}/{n_total}",
        f"[bold]Delta Mean Err (Vision - Headless):[/bold] {_fmt_signed(comp.delta_mean_landing_error_m, '+.3f', ' m')} "
        f"| [bold]Delta Median:[/bold] {_fmt_signed(comp.delta_median_landing_error_m, '+.3f', ' m')} "
        f"| [bold]Delta P90:[/bold] {_fmt_signed(comp.delta_p90_landing_error_m, '+.3f', ' m')}",
        f"[bold]Paired Err Diff (mean / median):[/bold] "
        f"{_fmt_signed(comp.mean_paired_error_diff_m, '+.3f', ' m')} / "
        f"{_fmt_signed(comp.median_paired_error_diff_m, '+.3f', ' m')} "
        f"| [bold]Mean Paired Landing Shift:[/bold] {_fmt_opt(comp.mean_paired_rest_pos_shift_m, '.3f', ' m')}",
        f"[bold]Delta Kick Success:[/bold] {100.0 * comp.delta_kick_success_rate:+.1f} pp "
        f"| [bold]Delta Survival:[/bold] {100.0 * comp.delta_survival_rate:+.1f} pp",
    ]
    out.print(Panel("\n".join(panel_lines), title="Headless -> Vision Transferability Summary", expand=False))

    h_bands = {b.label: b for b in comp.headless.distance_bands}
    v_bands = {b.label: b for b in comp.vision.distance_bands}
    ordered_labels: list[str] = []
    for b in comp.headless.distance_bands:
        if b.label not in ordered_labels:
            ordered_labels.append(b.label)
    for b in comp.vision.distance_bands:
        if b.label not in ordered_labels:
            ordered_labels.append(b.label)

    table = Table(show_header=True, header_style="bold magenta")
    table.add_column("Band", style="bold", no_wrap=True)
    table.add_column("N", justify="right")
    table.add_column("Hdl OK", justify="right")
    table.add_column("Vis OK", justify="right")
    table.add_column("Hdl Mean", justify="right")
    table.add_column("Vis Mean", justify="right")
    table.add_column("Delta Mean", justify="right")
    table.add_column("Hdl Med", justify="right")
    table.add_column("Vis Med", justify="right")
    table.add_column("Delta Med", justify="right")
    table.add_column("Vis PreErr", justify="right")

    for label in ordered_labels:
        _add_transfer_row(table, label, h_bands.get(label), v_bands.get(label))
    if ordered_labels:
        table.add_section()
    _add_transfer_row(table, "overall", comp.headless.overall, comp.vision.overall, style="bold")
    out.print(table)


def _add_transfer_row(
    table: Table,
    label: str,
    hb: DistanceBandSummary | None,
    vb: DistanceBandSummary | None,
    *,
    style: str | None = None,
) -> None:
    n_probes = hb.num_probes if hb is not None else (vb.num_probes if vb is not None else 0)
    h_mean = hb.mean_landing_error_m if hb is not None else None
    v_mean = vb.mean_landing_error_m if vb is not None else None
    d_mean = None if (h_mean is None or v_mean is None) else (v_mean - h_mean)

    h_med = hb.median_landing_error_m if hb is not None else None
    v_med = vb.median_landing_error_m if vb is not None else None
    d_med = None if (h_med is None or v_med is None) else (v_med - h_med)

    table.add_row(
        label,
        str(n_probes),
        _fmt_pct(hb.kick_success_rate if hb is not None else None),
        _fmt_pct(vb.kick_success_rate if vb is not None else None),
        _fmt_opt(h_mean, ".2f", " m"),
        _fmt_opt(v_mean, ".2f", " m"),
        _fmt_signed(d_mean, "+.2f", " m"),
        _fmt_opt(h_med, ".2f", " m"),
        _fmt_opt(v_med, ".2f", " m"),
        _fmt_signed(d_med, "+.2f", " m"),
        _fmt_opt(vb.mean_pre_kick_error_m if vb is not None else None, ".3f", " m"),
        style=style,
    )


def _outcome_to_dict(outcome: KickProbeOutcome) -> dict[str, Any]:
    p = outcome.probe
    return {
        "probe_id": p.probe_id,
        "backend": outcome.backend,
        "ball_pos_rel": [p.ball_pos_rel[0], p.ball_pos_rel[1]],
        "target_pos_rel": [p.target_pos_rel[0], p.target_pos_rel[1]],
        "target_distance_m": p.target_distance_m,
        "target_direction_deg": p.target_direction_deg,
        "gt_cmd_strength": p.gt_cmd_strength,
        "gt_cmd_angle_deg": p.gt_cmd_angle_deg,
        "expected_landing_std_m": p.expected_landing_std_m,
        "num_trials": outcome.num_trials,
        "survival_rate": outcome.survival_rate,
        "contact_rate": outcome.contact_rate,
        "kick_success_rate": outcome.kick_success_rate,
        "executed_cmd_strength": outcome.executed_cmd_strength,
        "executed_cmd_angle_deg": outcome.executed_cmd_angle_deg,
        "mean_actual_rest_pos_rel": (
            None
            if outcome.mean_actual_rest_pos_rel is None
            else [outcome.mean_actual_rest_pos_rel[0], outcome.mean_actual_rest_pos_rel[1]]
        ),
        "std_actual_rest_pos_m": outcome.std_actual_rest_pos_m,
        "mean_landing_error_m": outcome.mean_landing_error_m,
        "mean_relative_error": outcome.mean_relative_error,
        "mean_distance_error_m": outcome.mean_distance_error_m,
        "mean_abs_distance_error_m": outcome.mean_abs_distance_error_m,
        "mean_direction_error_deg": outcome.mean_direction_error_deg,
        "mean_abs_direction_error_deg": outcome.mean_abs_direction_error_deg,
        "mean_longitudinal_error_m": outcome.mean_longitudinal_error_m,
        "mean_lateral_error_m": outcome.mean_lateral_error_m,
        "mean_peak_ball_speed": outcome.mean_peak_ball_speed,
        "fall_reasons": list(outcome.fall_reasons),
        "abort_reasons": list(outcome.abort_reasons),
        "acquisition_rate": outcome.acquisition_rate,
        "mean_vision_detection_rate": outcome.mean_vision_detection_rate,
        "mean_pre_kick_error_m": outcome.mean_pre_kick_error_m,
        "mean_ipm_error_m": outcome.mean_ipm_error_m,
        "mean_filter_error_m": outcome.mean_filter_error_m,
    }


def probe_result_to_dict(result: KickProbeEvaluationResult) -> dict[str, Any]:
    """Convert `KickProbeEvaluationResult` to a JSON-serializable dictionary."""
    return {
        "metadata": {
            "backend": result.backend,
            "envelope_path": None if result.envelope_path is None else str(result.envelope_path),
            "policy_type": result.policy_type,
            "model_path": str(result.model_path),
            "config_path": str(result.config_path),
            "command_from_perceived_ball": result.command_from_perceived_ball,
            "trials_per_probe": result.trials_per_probe,
            "seed": result.seed,
            "sampling": result.sampling,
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
        "overall": asdict(result.overall),
        "distance_bands": [asdict(b) for b in result.distance_bands],
        "outcomes": [_outcome_to_dict(o) for o in result.outcomes],
    }


def transfer_comparison_to_dict(comp: KickTransferComparison) -> dict[str, Any]:
    """Convert `KickTransferComparison` to a JSON-serializable dictionary."""
    h_by_id = {o.probe.probe_id: o for o in comp.headless.outcomes}
    v_by_id = {o.probe.probe_id: o for o in comp.vision.outcomes}
    paired_rows: list[dict[str, Any]] = []
    for pid in sorted(set(h_by_id) & set(v_by_id)):
        ho, vo = h_by_id[pid], v_by_id[pid]
        err_diff = (
            None
            if (ho.mean_landing_error_m is None or vo.mean_landing_error_m is None)
            else (vo.mean_landing_error_m - ho.mean_landing_error_m)
        )
        rest_shift = (
            None
            if (ho.mean_actual_rest_pos_rel is None or vo.mean_actual_rest_pos_rel is None)
            else math.hypot(
                vo.mean_actual_rest_pos_rel[0] - ho.mean_actual_rest_pos_rel[0],
                vo.mean_actual_rest_pos_rel[1] - ho.mean_actual_rest_pos_rel[1],
            )
        )
        paired_rows.append(
            {
                "probe_id": pid,
                "target_distance_m": ho.probe.target_distance_m,
                "headless_kick_success_rate": ho.kick_success_rate,
                "vision_kick_success_rate": vo.kick_success_rate,
                "headless_landing_error_m": ho.mean_landing_error_m,
                "vision_landing_error_m": vo.mean_landing_error_m,
                "error_diff_m": err_diff,
                "rest_pos_shift_m": rest_shift,
                "vision_pre_kick_error_m": vo.mean_pre_kick_error_m,
                "vision_ipm_error_m": vo.mean_ipm_error_m,
                "vision_filter_error_m": vo.mean_filter_error_m,
                "vision_abort_reasons": list(vo.abort_reasons),
            }
        )

    return {
        "summary": {
            "num_probes": len(comp.headless.outcomes),
            "num_paired_both_succeeded": comp.num_paired_both_succeeded,
            "delta_mean_landing_error_m": comp.delta_mean_landing_error_m,
            "delta_median_landing_error_m": comp.delta_median_landing_error_m,
            "delta_p90_landing_error_m": comp.delta_p90_landing_error_m,
            "mean_paired_error_diff_m": comp.mean_paired_error_diff_m,
            "median_paired_error_diff_m": comp.median_paired_error_diff_m,
            "mean_paired_rest_pos_shift_m": comp.mean_paired_rest_pos_shift_m,
            "delta_kick_success_rate": comp.delta_kick_success_rate,
            "delta_survival_rate": comp.delta_survival_rate,
        },
        "headless_overall": asdict(comp.headless.overall),
        "vision_overall": asdict(comp.vision.overall),
        "headless_distance_bands": [asdict(b) for b in comp.headless.distance_bands],
        "vision_distance_bands": [asdict(b) for b in comp.vision.distance_bands],
        "paired_probes": paired_rows,
    }


def save_probe_json(result: KickProbeEvaluationResult, output_path: Path) -> Path:
    """Atomically write probe evaluation results to JSON."""
    return atomic_write_json(output_path, probe_result_to_dict(result))


def save_transfer_json(comp: KickTransferComparison, output_path: Path) -> Path:
    """Atomically write paired headless-vs-vision transfer comparison to JSON."""
    return atomic_write_json(output_path, transfer_comparison_to_dict(comp))


def save_probe_csv(result: KickProbeEvaluationResult, output_path: Path) -> Path:
    """Atomically write per-probe validation outcomes to CSV."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with atomic_temp_path(output_path) as tmp_path:
        with open(tmp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "probe_id",
                    "backend",
                    "ball_x",
                    "ball_y",
                    "target_x",
                    "target_y",
                    "target_distance_m",
                    "target_direction_deg",
                    "gt_cmd_strength",
                    "gt_cmd_angle_deg",
                    "executed_cmd_strength",
                    "executed_cmd_angle_deg",
                    "expected_landing_std_m",
                    "num_trials",
                    "survival_rate",
                    "contact_rate",
                    "kick_success_rate",
                    "actual_rest_x",
                    "actual_rest_y",
                    "std_actual_rest_pos_m",
                    "mean_landing_error_m",
                    "mean_relative_error",
                    "mean_distance_error_m",
                    "mean_abs_distance_error_m",
                    "mean_direction_error_deg",
                    "mean_abs_direction_error_deg",
                    "mean_longitudinal_error_m",
                    "mean_lateral_error_m",
                    "mean_peak_ball_speed",
                    "acquisition_rate",
                    "mean_vision_detection_rate",
                    "mean_pre_kick_error_m",
                    "mean_ipm_error_m",
                    "mean_filter_error_m",
                    "fall_reasons",
                    "abort_reasons",
                ]
            )
            for o in result.outcomes:
                p = o.probe
                rx = None if o.mean_actual_rest_pos_rel is None else o.mean_actual_rest_pos_rel[0]
                ry = None if o.mean_actual_rest_pos_rel is None else o.mean_actual_rest_pos_rel[1]
                writer.writerow(
                    [
                        p.probe_id,
                        o.backend,
                        p.ball_pos_rel[0],
                        p.ball_pos_rel[1],
                        p.target_pos_rel[0],
                        p.target_pos_rel[1],
                        p.target_distance_m,
                        p.target_direction_deg,
                        p.gt_cmd_strength,
                        p.gt_cmd_angle_deg,
                        o.executed_cmd_strength,
                        o.executed_cmd_angle_deg,
                        p.expected_landing_std_m,
                        o.num_trials,
                        o.survival_rate,
                        o.contact_rate,
                        o.kick_success_rate,
                        rx,
                        ry,
                        o.std_actual_rest_pos_m,
                        o.mean_landing_error_m,
                        o.mean_relative_error,
                        o.mean_distance_error_m,
                        o.mean_abs_distance_error_m,
                        o.mean_direction_error_deg,
                        o.mean_abs_direction_error_deg,
                        o.mean_longitudinal_error_m,
                        o.mean_lateral_error_m,
                        o.mean_peak_ball_speed,
                        o.acquisition_rate,
                        o.mean_vision_detection_rate,
                        o.mean_pre_kick_error_m,
                        o.mean_ipm_error_m,
                        o.mean_filter_error_m,
                        ";".join(o.fall_reasons),
                        ";".join(o.abort_reasons),
                    ]
                )
    return output_path


def _draw_error_vector_panel(
    ax: Any,
    result: KickProbeEvaluationResult,
    *,
    norm: Normalize,
    title: str,
) -> None:
    cmap = ScalarMappable(norm=norm, cmap="plasma")
    # Robot origin and heading arrow (+x forward = right, +y left = up)
    ax.scatter([0.0], [0.0], marker="^", s=70, color="#222222", zorder=6, label="Robot origin")

    ok_outcomes = [
        o
        for o in result.outcomes
        if o.kick_success_rate > 0.0 and o.mean_actual_rest_pos_rel is not None and o.mean_landing_error_m is not None
    ]
    fail_outcomes = [o for o in result.outcomes if o.kick_success_rate <= 0.0]

    if ok_outcomes:
        tx = np.array([o.probe.target_pos_rel[0] for o in ok_outcomes], dtype=np.float64)
        ty = np.array([o.probe.target_pos_rel[1] for o in ok_outcomes], dtype=np.float64)
        rx = np.array(
            [o.mean_actual_rest_pos_rel[0] for o in ok_outcomes if o.mean_actual_rest_pos_rel is not None],
            dtype=np.float64,
        )
        ry = np.array(
            [o.mean_actual_rest_pos_rel[1] for o in ok_outcomes if o.mean_actual_rest_pos_rel is not None],
            dtype=np.float64,
        )
        errs = np.array(
            [float(o.mean_landing_error_m) for o in ok_outcomes if o.mean_landing_error_m is not None],
            dtype=np.float64,
        )
        colors = cmap.to_rgba(errs)
        ax.scatter(
            tx,
            ty,
            facecolors="none",
            edgecolors="#444444",
            s=28,
            linewidths=0.9,
            zorder=3,
            label="Target (o)",
        )
        for i in range(len(ok_outcomes)):
            ax.annotate(
                "",
                xy=(rx[i], ry[i]),
                xytext=(tx[i], ty[i]),
                arrowprops={
                    "arrowstyle": "->",
                    "color": colors[i],
                    "lw": 1.3,
                    "alpha": 0.9,
                    "shrinkA": 0,
                    "shrinkB": 0,
                },
                zorder=4,
            )
        ax.scatter(rx, ry, c=errs, cmap="plasma", norm=norm, s=22, zorder=5, label="Actual rest")

    if fail_outcomes:
        ftx = [o.probe.target_pos_rel[0] for o in fail_outcomes]
        fty = [o.probe.target_pos_rel[1] for o in fail_outcomes]
        ax.scatter(ftx, fty, marker="x", color="#d62728", s=55, linewidths=1.8, zorder=6, label="Failed kick")

    ax.axhline(0.0, color="#aaaaaa", linewidth=0.7, linestyle=":")
    ax.axvline(0.0, color="#aaaaaa", linewidth=0.7, linestyle=":")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle="--", alpha=0.3)
    ax.set_xlabel("Target / Landing x (m, +forward)")
    ax.set_ylabel("Target / Landing y (m, +left)")
    med_str = _fmt_opt(result.overall.median_landing_error_m, ".2f", "m")
    mean_str = _fmt_opt(result.overall.mean_landing_error_m, ".2f", "m")
    ax.set_title(f"{title}\nOK={_fmt_pct(result.overall.kick_success_rate)}, mean={mean_str}, med={med_str}")
    ax.legend(fontsize=8, loc="best")


def _plot_error_vectors(
    results: list[tuple[str, KickProbeEvaluationResult]],
    output_path: Path,
) -> Path:
    all_errs: list[float] = []
    all_x: list[float] = [0.0]
    all_y: list[float] = [0.0]
    for _, res in results:
        for o in res.outcomes:
            all_x.append(o.probe.target_pos_rel[0])
            all_y.append(o.probe.target_pos_rel[1])
            if o.mean_actual_rest_pos_rel is not None:
                all_x.append(o.mean_actual_rest_pos_rel[0])
                all_y.append(o.mean_actual_rest_pos_rel[1])
            if o.kick_success_rate > 0.0 and o.mean_landing_error_m is not None:
                all_errs.append(o.mean_landing_error_m)

    vmax = max(1.0, float(np.quantile(all_errs, 0.95))) if all_errs else 2.0
    norm = Normalize(vmin=0.0, vmax=vmax)

    ncols = len(results)
    fig = Figure(figsize=(6.4 * ncols + 0.8, 5.8), dpi=150)
    FigureCanvasAgg(fig)
    axes_raw = fig.subplots(1, ncols, squeeze=False)

    pad = 0.5
    xlim = (min(all_x) - pad, max(all_x) + pad)
    ylim = (min(all_y) - pad, max(all_y) + pad)

    for ci, (label, res) in enumerate(results):
        ax = axes_raw[0][ci]
        _draw_error_vector_panel(ax, res, norm=norm, title=label)
        ax.set_xlim(xlim)
        ax.set_ylim(ylim)

    sm = ScalarMappable(norm=norm, cmap="plasma")
    sm.set_array([])
    fig.colorbar(sm, ax=axes_raw.ravel().tolist(), label="2D Landing Error (m)", shrink=0.85, pad=0.02)
    fig.suptitle("Kick Envelope Off-Grid Probe Error Vectors (Target -> Actual Rest)", fontsize=12)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with atomic_temp_path(output_path) as tmp_path:
        fig.savefig(tmp_path, format="png", bbox_inches="tight")
    return output_path


def _plot_error_distributions(
    results: list[tuple[str, KickProbeEvaluationResult, str]],
    output_path: Path,
) -> Path:
    fig = Figure(figsize=(15.0, 4.8), dpi=150)
    FigureCanvasAgg(fig)
    ax_dist, ax_bullseye, ax_cdf = fig.subplots(1, 3)

    for label, res, color in results:
        succ = [o for o in res.outcomes if o.kick_success_rate > 0.0 and o.mean_landing_error_m is not None]
        if not succ:
            continue
        dists = np.array([o.probe.target_distance_m for o in succ], dtype=np.float64)
        errs = np.array(
            [float(o.mean_landing_error_m) for o in succ if o.mean_landing_error_m is not None], dtype=np.float64
        )
        longs = np.array(
            [float(o.mean_longitudinal_error_m) for o in succ if o.mean_longitudinal_error_m is not None],
            dtype=np.float64,
        )
        lats = np.array(
            [float(o.mean_lateral_error_m) for o in succ if o.mean_lateral_error_m is not None],
            dtype=np.float64,
        )

        # Panel 1: Landing error vs target distance + binned median curve
        ax_dist.scatter(dists, errs, color=color, alpha=0.55, s=26, label=f"{label} probes")
        if len(dists) >= 6:
            edges = np.linspace(float(np.min(dists)), float(np.max(dists)) + 1e-6, min(6, max(3, len(dists) // 5 + 1)))
            bx_list: list[float] = []
            by_list: list[float] = []
            for i in range(len(edges) - 1):
                mask = (dists >= edges[i]) & (dists < edges[i + 1])
                if np.any(mask):
                    bx_list.append(float(np.mean(dists[mask])))
                    by_list.append(float(np.median(errs[mask])))
            if len(bx_list) >= 2:
                ax_dist.plot(
                    bx_list, by_list, "-o", color=color, linewidth=2.0, markersize=5, label=f"{label} binned med"
                )

        # Panel 2: Target-aligned longitudinal vs lateral error bullseye
        if len(longs) == len(lats) and len(longs) > 0:
            ax_bullseye.scatter(lats, longs, color=color, alpha=0.6, s=28, label=label)

        # Panel 3: Empirical CDF of landing error
        sorted_e = np.sort(errs)
        cdf = np.arange(1, len(sorted_e) + 1, dtype=np.float64) / float(len(sorted_e))
        ax_cdf.step(sorted_e, 100.0 * cdf, where="post", color=color, linewidth=2.0, label=f"{label} (n={len(errs)})")

    ax_dist.grid(True, linestyle="--", alpha=0.35)
    ax_dist.set_xlabel("Requested Target Distance (m)")
    ax_dist.set_ylabel("2D Landing Error (m)")
    ax_dist.set_title("Landing Error vs Target Distance")
    ax_dist.legend(fontsize=8, loc="best")

    ax_bullseye.axhline(0.0, color="#666666", linewidth=0.9, linestyle="--")
    ax_bullseye.axvline(0.0, color="#666666", linewidth=0.9, linestyle="--")
    ax_bullseye.set_aspect("equal", adjustable="datalim")
    ax_bullseye.grid(True, linestyle="--", alpha=0.35)
    ax_bullseye.set_xlabel("Lateral Error (m, +left of target ray)")
    ax_bullseye.set_ylabel("Longitudinal Error (m, +overshoot)")
    ax_bullseye.set_title("Target-Aligned Error Bullseye")
    ax_bullseye.legend(fontsize=8, loc="best")

    for ref_m in (0.5, 1.0, 2.0):
        ax_cdf.axvline(ref_m, color="#999999", linewidth=0.8, linestyle=":")
    ax_cdf.set_ylim(0.0, 103.0)
    ax_cdf.grid(True, linestyle="--", alpha=0.35)
    ax_cdf.set_xlabel("2D Landing Error Threshold (m)")
    ax_cdf.set_ylabel("Probes Within Threshold (%)")
    ax_cdf.set_title("Empirical CDF of Landing Error")
    ax_cdf.legend(fontsize=8, loc="lower right")

    fig.suptitle("Kick Envelope Probe Error Distributions", fontsize=12)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with atomic_temp_path(output_path) as tmp_path:
        fig.savefig(tmp_path, format="png", bbox_inches="tight")
    return output_path


def _plot_transfer_comparison(comp: KickTransferComparison, output_path: Path) -> Path:
    h_by_id = {o.probe.probe_id: o for o in comp.headless.outcomes}
    v_by_id = {o.probe.probe_id: o for o in comp.vision.outcomes}
    paired_h: list[float] = []
    paired_v: list[float] = []
    paired_dist: list[float] = []
    paired_diff: list[float] = []
    paired_pre_err: list[float] = []
    paired_ipm_err: list[float] = []

    for pid in sorted(set(h_by_id) & set(v_by_id)):
        ho, vo = h_by_id[pid], v_by_id[pid]
        if (
            ho.kick_success_rate > 0.0
            and vo.kick_success_rate > 0.0
            and ho.mean_landing_error_m is not None
            and vo.mean_landing_error_m is not None
        ):
            paired_h.append(ho.mean_landing_error_m)
            paired_v.append(vo.mean_landing_error_m)
            paired_dist.append(ho.probe.target_distance_m)
            paired_diff.append(vo.mean_landing_error_m - ho.mean_landing_error_m)
            if vo.mean_pre_kick_error_m is not None:
                paired_pre_err.append(vo.mean_pre_kick_error_m)
            else:
                paired_pre_err.append(float("nan"))
            if vo.mean_ipm_error_m is not None:
                paired_ipm_err.append(vo.mean_ipm_error_m)
            else:
                paired_ipm_err.append(float("nan"))

    fig = Figure(figsize=(12.2, 5.2), dpi=150)
    FigureCanvasAgg(fig)
    ax_pair, ax_perc = fig.subplots(1, 2)

    if paired_h:
        h_arr = np.asarray(paired_h, dtype=np.float64)
        v_arr = np.asarray(paired_v, dtype=np.float64)
        d_arr = np.asarray(paired_dist, dtype=np.float64)
        lim = max(1.0, float(max(np.max(h_arr), np.max(v_arr))) * 1.08)
        ax_pair.plot([0.0, lim], [0.0, lim], "--", color="#666666", linewidth=1.1, label="1:1 (zero transfer gap)")
        sc = ax_pair.scatter(h_arr, v_arr, c=d_arr, cmap="viridis", s=38, alpha=0.85, zorder=4)
        fig.colorbar(sc, ax=ax_pair, label="Target Distance (m)", shrink=0.88)
        ax_pair.set_xlim(0.0, lim)
        ax_pair.set_ylim(0.0, lim)
        ax_pair.set_aspect("equal", adjustable="box")
        ax_pair.legend(fontsize=8, loc="upper left")
    else:
        ax_pair.text(0.5, 0.5, "No paired successful probes", transform=ax_pair.transAxes, ha="center", va="center")

    ax_pair.grid(True, linestyle="--", alpha=0.35)
    ax_pair.set_xlabel("Headless Landing Error (m)")
    ax_pair.set_ylabel("Vision Landing Error (m)")
    ax_pair.set_title("Paired Probe Error: Vision vs Headless")

    diff_arr = np.asarray(paired_diff, dtype=np.float64)
    pre_arr = np.asarray(paired_pre_err, dtype=np.float64)
    ipm_arr = np.asarray(paired_ipm_err, dtype=np.float64)
    pre_mask = np.isfinite(pre_arr)
    ipm_mask = np.isfinite(ipm_arr)

    ax_perc.axhline(0.0, color="#666666", linewidth=1.0, linestyle="--")
    plotted_any = False
    if np.any(pre_mask):
        ax_perc.scatter(
            100.0 * pre_arr[pre_mask],
            diff_arr[pre_mask],
            color="#d95f02",
            s=36,
            alpha=0.85,
            label="Pre-kick filter err",
        )
        plotted_any = True
    if np.any(ipm_mask):
        ax_perc.scatter(
            100.0 * ipm_arr[ipm_mask],
            diff_arr[ipm_mask],
            color="#1b9e77",
            marker="^",
            s=36,
            alpha=0.75,
            label="Mean IPM err",
        )
        plotted_any = True
    if plotted_any:
        ax_perc.legend(fontsize=8, loc="best")
    else:
        ax_perc.text(
            0.5, 0.5, "No vision perception errors recorded", transform=ax_perc.transAxes, ha="center", va="center"
        )

    ax_perc.grid(True, linestyle="--", alpha=0.35)
    ax_perc.set_xlabel("Vision Ball Perception Error (cm)")
    ax_perc.set_ylabel("Transfer Error Delta: Vision - Headless (m)")
    ax_perc.set_title("Transfer Gap vs Perception Error")

    fig.suptitle("Headless -> Vision Kick Envelope Transferability", fontsize=12)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with atomic_temp_path(output_path) as tmp_path:
        fig.savefig(tmp_path, format="png", bbox_inches="tight")
    return output_path


def save_probe_plots(
    result: KickProbeEvaluationResult,
    output_dir: Path,
    *,
    comparison: KickTransferComparison | None = None,
) -> list[Path]:
    """Generate diagnostic PNG plots for a single-backend or paired headless-vs-vision probe validation."""
    output_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []

    if comparison is not None:
        vec_inputs = [
            ("Headless", comparison.headless),
            ("Vision Stack", comparison.vision),
        ]
        dist_inputs = [
            ("Headless", comparison.headless, "#1f77b4"),
            ("Vision Stack", comparison.vision, "#d95f02"),
        ]
    else:
        label = "Vision Stack" if result.backend == "vision" else "Headless"
        color = "#d95f02" if result.backend == "vision" else "#1f77b4"
        vec_inputs = [(label, result)]
        dist_inputs = [(label, result, color)]

    written.append(_plot_error_vectors(vec_inputs, output_dir / "probe_error_vectors.png"))
    written.append(_plot_error_distributions(dist_inputs, output_dir / "probe_error_distributions.png"))
    if comparison is not None:
        written.append(_plot_transfer_comparison(comparison, output_dir / "probe_transfer_comparison.png"))

    return written
