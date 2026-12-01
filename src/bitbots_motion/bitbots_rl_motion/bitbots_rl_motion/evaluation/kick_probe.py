"""Random off-grid probe validation of `KickEnvelope` across headless and vision kick environments."""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np

from bitbots_rl_motion.evaluation.kick_envelope import KickEnvelope, _wrap_deg
from bitbots_rl_motion.evaluation.kick_policy import KickPolicyConfig
from bitbots_rl_motion.evaluation.kick_simulator import (
    HeadlessKickSim,
    KickRolloutResult,
    KickStanceSnapshot,
)
from bitbots_rl_motion.evaluation.kick_sweep import KickSweepConfig, _circular_mean_deg
from bitbots_rl_motion.evaluation.kick_vision_simulator import (
    VisionKickRolloutResult,
    VisionKickSim,
    VisionStackConfig,
)
from bitbots_rl_motion.evaluation.policy import WalkPolicyConfig
from bitbots_rl_motion.evaluation.simulator import (
    FallCriteria,
    NoiseConfig,
    StanceSpec,
    resolve_robot_xml_path,
)
from bitbots_rl_motion.evaluation.worker_pool import (
    DEFAULT_MAX_WORKER_RSS_MB,
    run_tasks_with_memory_watchdog,
)

ProbeBackendName = Literal["headless", "vision"]
ProbeSamplingMode = Literal["uniform_polar", "uniform_area"]

DISTANCE_BANDS: tuple[tuple[str, float, float], ...] = (
    ("<2m", 0.0, 2.0),
    ("2-5m", 2.0, 5.0),
    ("5-9m", 5.0, 9.0),
    (">9m", 9.0, float("inf")),
)


@dataclass(frozen=True)
class KickProbeSpec:
    """Single off-grid random `(ball_pos_rel, target_pos_rel)` probe sampled inside a `KickEnvelope`."""

    probe_id: int
    ball_pos_rel: tuple[float, float]
    target_pos_rel: tuple[float, float]
    target_distance_m: float
    target_direction_deg: float
    gt_cmd_strength: float
    gt_cmd_angle_deg: float
    expected_landing_std_m: float | None


@dataclass(frozen=True)
class KickProbeOutcome:
    """Aggregated outcome of executing a `KickProbeSpec` in either the headless or vision environment."""

    probe: KickProbeSpec
    backend: ProbeBackendName
    num_trials: int
    survival_rate: float
    contact_rate: float
    kick_success_rate: float
    executed_cmd_strength: float | None
    executed_cmd_angle_deg: float | None
    mean_actual_rest_pos_rel: tuple[float, float] | None
    std_actual_rest_pos_m: float
    mean_landing_error_m: float | None
    mean_relative_error: float | None
    mean_distance_error_m: float | None
    mean_abs_distance_error_m: float | None
    mean_direction_error_deg: float | None
    mean_abs_direction_error_deg: float | None
    mean_longitudinal_error_m: float | None
    mean_lateral_error_m: float | None
    mean_peak_ball_speed: float
    fall_reasons: tuple[str, ...]
    abort_reasons: tuple[str, ...]
    acquisition_rate: float | None = None
    mean_vision_detection_rate: float | None = None
    mean_pre_kick_error_m: float | None = None
    mean_ipm_error_m: float | None = None
    mean_filter_error_m: float | None = None


@dataclass(frozen=True)
class DistanceBandSummary:
    """Summary accuracy metrics across all probes or within a single target-distance band."""

    label: str
    num_probes: int
    num_succeeded_probes: int
    survival_rate: float
    kick_success_rate: float
    acquisition_rate: float | None
    mean_landing_error_m: float | None
    median_landing_error_m: float | None
    p90_landing_error_m: float | None
    max_landing_error_m: float | None
    mean_relative_error: float | None
    median_relative_error: float | None
    mean_distance_error_m: float | None
    mean_abs_distance_error_m: float | None
    mean_direction_error_deg: float | None
    mean_abs_direction_error_deg: float | None
    mean_lateral_error_m: float | None
    mean_pre_kick_error_m: float | None
    mean_ipm_error_m: float | None
    mean_filter_error_m: float | None


@dataclass(frozen=True)
class KickProbeEvaluationResult:
    """Full result of probing a `KickEnvelope` in a single simulator backend (`headless` or `vision`)."""

    backend: ProbeBackendName
    envelope_path: Path | None
    policy_type: str
    model_path: Path
    config_path: Path
    stance: StanceSpec
    settle_walk_model: str | None
    settled_base_z: float
    settled_tilt_deg: float
    command_from_perceived_ball: bool
    trials_per_probe: int
    seed: int
    sampling: ProbeSamplingMode
    outcomes: tuple[KickProbeOutcome, ...]
    overall: DistanceBandSummary
    distance_bands: tuple[DistanceBandSummary, ...]
    elapsed_wall_sec: float


@dataclass(frozen=True)
class KickTransferComparison:
    """Paired transferability comparison between headless and vision runs on identical random probes."""

    headless: KickProbeEvaluationResult
    vision: KickProbeEvaluationResult
    num_paired_both_succeeded: int
    delta_mean_landing_error_m: float | None
    delta_median_landing_error_m: float | None
    delta_p90_landing_error_m: float | None
    mean_paired_error_diff_m: float | None
    median_paired_error_diff_m: float | None
    mean_paired_rest_pos_shift_m: float | None
    delta_kick_success_rate: float
    delta_survival_rate: float


def sample_random_kick_probes(
    envelope: KickEnvelope,
    num_probes: int,
    *,
    seed: int = 0,
    sampling: ProbeSamplingMode = "uniform_polar",
    min_distance_m: float | None = None,
    max_distance_m: float | None = None,
    max_target_angle_deg: float = 180.0,
    ball_x_range: tuple[float, float] | None = None,
    ball_y_range: tuple[float, float] | None = None,
    max_attempts: int = 50_000,
) -> list[KickProbeSpec]:
    """Sample `num_probes` reproducible off-grid `(ball_xy, target_xy)` probes strictly inside `envelope`."""
    if num_probes < 1:
        raise ValueError(f"num_probes must be >= 1, got {num_probes}.")
    if not envelope.ball_xs or not envelope.ball_ys or envelope.num_valid_scenarios == 0:
        raise ValueError("Cannot sample probes from an empty KickEnvelope with no valid kicks.")
    if min_distance_m is not None and min_distance_m < 0.0:
        raise ValueError(f"min_distance_m must be >= 0, got {min_distance_m}.")
    if max_distance_m is not None and max_distance_m <= 0.0:
        raise ValueError(f"max_distance_m must be > 0, got {max_distance_m}.")
    if min_distance_m is not None and max_distance_m is not None and min_distance_m >= max_distance_m:
        raise ValueError(f"min_distance_m ({min_distance_m}) must be < max_distance_m ({max_distance_m}).")
    if not (0.0 < max_target_angle_deg <= 180.0):
        raise ValueError(f"max_target_angle_deg must be in (0, 180], got {max_target_angle_deg}.")

    bx_lo = envelope.ball_xs[0] if ball_x_range is None else max(envelope.ball_xs[0], float(ball_x_range[0]))
    bx_hi = envelope.ball_xs[-1] if ball_x_range is None else min(envelope.ball_xs[-1], float(ball_x_range[1]))
    by_lo = envelope.ball_ys[0] if ball_y_range is None else max(envelope.ball_ys[0], float(ball_y_range[0]))
    by_hi = envelope.ball_ys[-1] if ball_y_range is None else min(envelope.ball_ys[-1], float(ball_y_range[1]))
    if bx_lo > bx_hi or by_lo > by_hi:
        raise ValueError(
            f"Requested ball range x=[{bx_lo}, {bx_hi}], y=[{by_lo}, {by_hi}] does not intersect envelope "
            f"x=[{envelope.ball_xs[0]}, {envelope.ball_xs[-1]}], y=[{envelope.ball_ys[0]}, {envelope.ball_ys[-1]}]."
        )

    rng = np.random.default_rng(seed)
    probes: list[KickProbeSpec] = []
    attempts = 0

    while len(probes) < num_probes and attempts < max_attempts:
        attempts += 1
        bx = float(rng.uniform(bx_lo, bx_hi)) if bx_hi > bx_lo else bx_lo
        by = float(rng.uniform(by_lo, by_hi)) if by_hi > by_lo else by_lo
        ball_xy = (bx, by)

        if sampling == "uniform_area":
            tris = envelope.reachable_triangles(ball_xy)
            if tris is None:
                continue
            tri_xy = tris[0]
            v0, v1, v2 = tri_xy[:, 0, :], tri_xy[:, 1, :], tri_xy[:, 2, :]
            areas = 0.5 * np.abs(
                (v1[:, 0] - v0[:, 0]) * (v2[:, 1] - v0[:, 1]) - (v1[:, 1] - v0[:, 1]) * (v2[:, 0] - v0[:, 0])
            )
            total_area = float(np.sum(areas))
            if total_area <= 1e-9:
                continue
            tri_idx = int(rng.choice(len(areas), p=areas / total_area))
            # Uniform barycentric sample inside triangle
            r1 = math.sqrt(float(rng.uniform(0.0, 1.0)))
            r2 = float(rng.uniform(0.0, 1.0))
            pt = (1.0 - r1) * v0[tri_idx] + r1 * (1.0 - r2) * v1[tri_idx] + r1 * r2 * v2[tri_idx]
            tx, ty = float(pt[0]), float(pt[1])
            dx, dy = tx - bx, ty - by
            dist = math.hypot(dx, dy)
            direction_deg = _wrap_deg(math.degrees(math.atan2(dy, dx)))
            if min_distance_m is not None and dist < min_distance_m:
                continue
            if max_distance_m is not None and dist > max_distance_m:
                continue
            if abs(direction_deg) > max_target_angle_deg + 1e-6:
                continue
        else:
            direction_deg = float(rng.uniform(-max_target_angle_deg, max_target_angle_deg))
            rng_dist = envelope.reachable_range(ball_xy, direction_deg)
            if rng_dist is None:
                continue
            r_lo = rng_dist[0] if min_distance_m is None else max(rng_dist[0], min_distance_m)
            r_hi = rng_dist[1] if max_distance_m is None else min(rng_dist[1], max_distance_m)
            if r_hi <= r_lo + 1e-4:
                continue
            dist = float(rng.uniform(r_lo, r_hi))
            rad = math.radians(direction_deg)
            tx = bx + dist * math.cos(rad)
            ty = by + dist * math.sin(rad)

        mapping = envelope.query((tx, ty), ball_xy, clamp=False)
        if not mapping.in_envelope or mapping.kick_strength is None or mapping.kick_angle_deg is None:
            continue

        probes.append(
            KickProbeSpec(
                probe_id=len(probes),
                ball_pos_rel=ball_xy,
                target_pos_rel=(tx, ty),
                target_distance_m=dist,
                target_direction_deg=_wrap_deg(direction_deg),
                gt_cmd_strength=mapping.kick_strength,
                gt_cmd_angle_deg=mapping.kick_angle_deg,
                expected_landing_std_m=mapping.expected_landing_std_m,
            )
        )

    if len(probes) < num_probes:
        raise ValueError(
            f"Only sampled {len(probes)}/{num_probes} valid probes after {max_attempts} attempts; "
            "check distance/angle/ball-range filters against the envelope."
        )
    return probes


def _opt_mean(values: Sequence[float | None]) -> float | None:
    valid = [float(v) for v in values if v is not None and math.isfinite(v)]
    return float(np.mean(valid)) if valid else None


def aggregate_probe_rollouts(
    probe: KickProbeSpec,
    backend: ProbeBackendName,
    rollouts: Sequence[KickRolloutResult | VisionKickRolloutResult],
) -> KickProbeOutcome:
    """Aggregate one or more rollouts of a single `KickProbeSpec` into accuracy and transfer metrics."""
    if not rollouts:
        raise ValueError("rollouts must be non-empty.")

    n = len(rollouts)
    survived_runs = [r for r in rollouts if r.survived]
    failed_runs = [r for r in rollouts if not r.survived]
    contact_runs = [r for r in rollouts if r.ball_contacted]
    success_runs = [r for r in rollouts if r.kick_succeeded]

    bx, by = probe.ball_pos_rel
    tx, ty = probe.target_pos_rel
    t_dist = probe.target_distance_m
    t_dir_rad = math.radians(probe.target_direction_deg)
    ux, uy = math.cos(t_dir_rad), math.sin(t_dir_rad)
    # Left-normal to target ray
    nx, ny = -uy, ux

    # Compute landing accuracy over successful kicks (falling back to contacted kicks only if none succeeded).
    eval_runs = success_runs if success_runs else contact_runs
    rest_pts: list[tuple[float, float]] = []
    landing_errs: list[float] = []
    dist_errs: list[float] = []
    dir_errs: list[float] = []
    long_errs: list[float] = []
    lat_errs: list[float] = []

    for r in eval_runs:
        rp = r.ball_rest_pos_rel if r.ball_rest_pos_rel is not None else r.ball_end_pos_rel
        rest_pts.append(rp)
        ex, ey = rp[0] - tx, rp[1] - ty
        landing_errs.append(math.hypot(ex, ey))
        long_errs.append(ex * ux + ey * uy)
        lat_errs.append(ex * nx + ey * ny)

        adx, ady = rp[0] - bx, rp[1] - by
        a_dist = math.hypot(adx, ady)
        dist_errs.append(a_dist - t_dist)
        if a_dist > 1e-4:
            a_dir = math.degrees(math.atan2(ady, adx))
            dir_errs.append(_wrap_deg(a_dir - probe.target_direction_deg))

    mean_rest_xy: tuple[float, float] | None = None
    std_rest_m = 0.0
    if rest_pts:
        arr = np.asarray(rest_pts, dtype=np.float64)
        mean_rest_xy = (float(np.mean(arr[:, 0])), float(np.mean(arr[:, 1])))
        diffs = arr - np.asarray(mean_rest_xy, dtype=np.float64)
        std_rest_m = float(math.sqrt(float(np.mean(np.sum(diffs * diffs, axis=1)))))

    # Executed commands (in vision mode with perceived-ball lookup, may differ from gt_cmd_*)
    exec_runs = [
        r
        for r in rollouts
        if not (
            isinstance(r, VisionKickRolloutResult)
            and r.kick_abort_reason in ("ball_not_acquired", "command_out_of_envelope")
        )
    ]
    exec_strength = float(np.mean([r.kick_strength for r in exec_runs])) if exec_runs else None
    exec_angle = _circular_mean_deg([r.kick_angle_deg for r in exec_runs]) if exec_runs else None

    fall_reasons = tuple(sorted({r.fall_reason for r in failed_runs if r.fall_reason is not None}))
    abort_reasons = tuple(
        sorted(
            {
                r.kick_abort_reason
                for r in rollouts
                if isinstance(r, VisionKickRolloutResult) and r.kick_abort_reason is not None
            }
        )
    )

    is_vision = all(isinstance(r, VisionKickRolloutResult) for r in rollouts)
    if is_vision:
        v_runs = [r for r in rollouts if isinstance(r, VisionKickRolloutResult)]
        acq_rate: float | None = sum(1 for r in v_runs if r.ball_acquired) / n
        det_rate: float | None = float(np.mean([r.vision_detection_rate for r in v_runs]))
        pre_err = _opt_mean([r.pre_kick_error_m for r in v_runs])
        ipm_err = _opt_mean([r.mean_ipm_error_m for r in v_runs])
        filt_err = _opt_mean([r.mean_filter_error_m for r in v_runs])
    else:
        acq_rate = None
        det_rate = None
        pre_err = None
        ipm_err = None
        filt_err = None

    mean_err = float(np.mean(landing_errs)) if landing_errs else None
    return KickProbeOutcome(
        probe=probe,
        backend=backend,
        num_trials=n,
        survival_rate=len(survived_runs) / n,
        contact_rate=len(contact_runs) / n,
        kick_success_rate=len(success_runs) / n,
        executed_cmd_strength=exec_strength,
        executed_cmd_angle_deg=exec_angle,
        mean_actual_rest_pos_rel=mean_rest_xy,
        std_actual_rest_pos_m=std_rest_m,
        mean_landing_error_m=mean_err,
        mean_relative_error=(mean_err / t_dist) if (mean_err is not None and t_dist > 1e-6) else None,
        mean_distance_error_m=float(np.mean(dist_errs)) if dist_errs else None,
        mean_abs_distance_error_m=float(np.mean([abs(e) for e in dist_errs])) if dist_errs else None,
        mean_direction_error_deg=_circular_mean_deg(dir_errs),
        mean_abs_direction_error_deg=float(np.mean([abs(e) for e in dir_errs])) if dir_errs else None,
        mean_longitudinal_error_m=float(np.mean(long_errs)) if long_errs else None,
        mean_lateral_error_m=float(np.mean(lat_errs)) if lat_errs else None,
        mean_peak_ball_speed=float(np.mean([r.peak_ball_speed for r in rollouts])),
        fall_reasons=fall_reasons,
        abort_reasons=abort_reasons,
        acquisition_rate=acq_rate,
        mean_vision_detection_rate=det_rate,
        mean_pre_kick_error_m=pre_err,
        mean_ipm_error_m=ipm_err,
        mean_filter_error_m=filt_err,
    )


def _summarize_band(label: str, outcomes: Sequence[KickProbeOutcome]) -> DistanceBandSummary:
    if not outcomes:
        return DistanceBandSummary(
            label=label,
            num_probes=0,
            num_succeeded_probes=0,
            survival_rate=0.0,
            kick_success_rate=0.0,
            acquisition_rate=None,
            mean_landing_error_m=None,
            median_landing_error_m=None,
            p90_landing_error_m=None,
            max_landing_error_m=None,
            mean_relative_error=None,
            median_relative_error=None,
            mean_distance_error_m=None,
            mean_abs_distance_error_m=None,
            mean_direction_error_deg=None,
            mean_abs_direction_error_deg=None,
            mean_lateral_error_m=None,
            mean_pre_kick_error_m=None,
            mean_ipm_error_m=None,
            mean_filter_error_m=None,
        )

    succ = [o for o in outcomes if o.kick_success_rate > 0.0 and o.mean_landing_error_m is not None]
    errs = [float(o.mean_landing_error_m) for o in succ if o.mean_landing_error_m is not None]
    rel_errs = [float(o.mean_relative_error) for o in succ if o.mean_relative_error is not None]
    dir_errs = [float(o.mean_direction_error_deg) for o in succ if o.mean_direction_error_deg is not None]

    return DistanceBandSummary(
        label=label,
        num_probes=len(outcomes),
        num_succeeded_probes=len(succ),
        survival_rate=float(np.mean([o.survival_rate for o in outcomes])),
        kick_success_rate=float(np.mean([o.kick_success_rate for o in outcomes])),
        acquisition_rate=_opt_mean([o.acquisition_rate for o in outcomes]),
        mean_landing_error_m=float(np.mean(errs)) if errs else None,
        median_landing_error_m=float(np.median(errs)) if errs else None,
        p90_landing_error_m=float(np.quantile(errs, 0.90)) if errs else None,
        max_landing_error_m=float(np.max(errs)) if errs else None,
        mean_relative_error=float(np.mean(rel_errs)) if rel_errs else None,
        median_relative_error=float(np.median(rel_errs)) if rel_errs else None,
        mean_distance_error_m=_opt_mean([o.mean_distance_error_m for o in succ]),
        mean_abs_distance_error_m=_opt_mean([o.mean_abs_distance_error_m for o in succ]),
        mean_direction_error_deg=_circular_mean_deg(dir_errs),
        mean_abs_direction_error_deg=_opt_mean([o.mean_abs_direction_error_deg for o in succ]),
        mean_lateral_error_m=_opt_mean([o.mean_lateral_error_m for o in succ]),
        mean_pre_kick_error_m=_opt_mean([o.mean_pre_kick_error_m for o in outcomes]),
        mean_ipm_error_m=_opt_mean([o.mean_ipm_error_m for o in outcomes]),
        mean_filter_error_m=_opt_mean([o.mean_filter_error_m for o in outcomes]),
    )


def summarize_probe_outcomes(
    outcomes: Sequence[KickProbeOutcome],
) -> tuple[DistanceBandSummary, tuple[DistanceBandSummary, ...]]:
    """Compute overall and per-distance-band summaries across `outcomes`."""
    overall = _summarize_band("overall", outcomes)
    bands: list[DistanceBandSummary] = []
    for label, lo, hi in DISTANCE_BANDS:
        sub = [o for o in outcomes if lo <= o.probe.target_distance_m < hi]
        if sub:
            bands.append(_summarize_band(label, sub))
    return overall, tuple(bands)


# Worker state for headless probe evaluation
_PROBE_WORKER_SIM: HeadlessKickSim | None = None
_PROBE_WORKER_SNAP: KickStanceSnapshot | None = None
_PROBE_WORKER_CFG: KickSweepConfig | None = None


def _init_probe_worker(
    kick_config: KickPolicyConfig,
    robot_xml_path: Path,
    fall_criteria: FallCriteria,
    noise_config: NoiseConfig,
    snapshot: KickStanceSnapshot,
    sweep_cfg: KickSweepConfig,
) -> None:
    global _PROBE_WORKER_SIM, _PROBE_WORKER_SNAP, _PROBE_WORKER_CFG
    _PROBE_WORKER_SIM = HeadlessKickSim(
        kick_config=kick_config,
        robot_xml_path=robot_xml_path,
        fall_criteria=fall_criteria,
        noise_config=noise_config,
        intra_op_threads=1,
    )
    _PROBE_WORKER_SNAP = snapshot
    _PROBE_WORKER_CFG = sweep_cfg


def _run_headless_probe_in_worker(probe: KickProbeSpec) -> KickProbeOutcome:
    assert _PROBE_WORKER_SIM is not None
    assert _PROBE_WORKER_SNAP is not None
    assert _PROBE_WORKER_CFG is not None
    return _evaluate_single_headless_probe(_PROBE_WORKER_SIM, _PROBE_WORKER_SNAP, probe, _PROBE_WORKER_CFG)


def _evaluate_single_headless_probe(
    sim: HeadlessKickSim,
    snapshot: KickStanceSnapshot,
    probe: KickProbeSpec,
    sweep_cfg: KickSweepConfig,
) -> KickProbeOutcome:
    rollouts = [
        sim.evaluate(
            snapshot=snapshot,
            ball_pos_rel=probe.ball_pos_rel,
            kick_angle_deg=probe.gt_cmd_angle_deg,
            kick_strength=probe.gt_cmd_strength,
            max_duration=sweep_cfg.max_duration,
            post_kick_duration=sweep_cfg.post_kick_duration,
            kick_speed_threshold=sweep_cfg.kick_speed_threshold,
            seed=sweep_cfg.base_seed + probe.probe_id * 1000 + trial_idx,
        )
        for trial_idx in range(sweep_cfg.trials_per_scenario)
    ]
    return aggregate_probe_rollouts(probe, "headless", rollouts)


def evaluate_probes_headless(
    probes: Sequence[KickProbeSpec],
    kick_config: KickPolicyConfig,
    *,
    envelope_path: Path | None = None,
    stance: StanceSpec | None = None,
    settle_walk_config: WalkPolicyConfig | None = None,
    fall_criteria: FallCriteria | None = None,
    noise_config: NoiseConfig | None = None,
    sweep_config: KickSweepConfig | None = None,
    robot_xml_path: Path | None = None,
    sampling: ProbeSamplingMode = "uniform_polar",
    progress_callback: Callable[[int, int, KickProbeOutcome], None] | None = None,
) -> KickProbeEvaluationResult:
    """Execute `probes` in `HeadlessKickSim` (with optional parallel workers and RSS memory watchdog)."""
    if not probes:
        raise ValueError("At least one KickProbeSpec must be provided.")

    t_start = time.perf_counter()
    stance_spec = stance or StanceSpec(name="walkready", settle_duration=1.5)
    fall_cfg = fall_criteria or FallCriteria()
    noise_cfg = noise_config or NoiseConfig()
    sweep_cfg = sweep_config or KickSweepConfig(max_worker_rss_mb=DEFAULT_MAX_WORKER_RSS_MB)
    resolved_robot_xml = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()

    sim = HeadlessKickSim(
        kick_config=kick_config,
        robot_xml_path=resolved_robot_xml,
        fall_criteria=fall_cfg,
        noise_config=noise_cfg,
        intra_op_threads=1,
    )
    snapshot = sim.prepare_stance(stance_spec, settle_walk_config=settle_walk_config, seed=sweep_cfg.base_seed)

    outcomes: list[KickProbeOutcome] = []
    total = len(probes)

    def _on_done(outcome: KickProbeOutcome) -> None:
        outcomes.append(outcome)
        if progress_callback is not None:
            progress_callback(len(outcomes), total, outcome)

    use_pool = (sweep_cfg.workers > 1 and total > 1) or (sweep_cfg.max_worker_rss_mb is not None and total > 20)
    if not use_pool:
        for probe in probes:
            _on_done(_evaluate_single_headless_probe(sim, snapshot, probe, sweep_cfg))
    else:
        del sim
        run_tasks_with_memory_watchdog(
            probes,
            _run_headless_probe_in_worker,
            initializer=_init_probe_worker,
            initargs=(kick_config, resolved_robot_xml, fall_cfg, noise_cfg, snapshot, sweep_cfg),
            max_workers=sweep_cfg.workers,
            max_worker_rss_mb=sweep_cfg.max_worker_rss_mb,
            on_result=_on_done,
        )

    outcomes.sort(key=lambda o: o.probe.probe_id)
    overall, bands = summarize_probe_outcomes(outcomes)
    return KickProbeEvaluationResult(
        backend="headless",
        envelope_path=envelope_path,
        policy_type=kick_config.policy_type,
        model_path=kick_config.model_path,
        config_path=kick_config.config_path,
        stance=stance_spec,
        settle_walk_model=snapshot.settle_walk_model,
        settled_base_z=snapshot.settled_base_z,
        settled_tilt_deg=snapshot.settled_tilt_deg,
        command_from_perceived_ball=False,
        trials_per_probe=sweep_cfg.trials_per_scenario,
        seed=sweep_cfg.base_seed,
        sampling=sampling,
        outcomes=tuple(outcomes),
        overall=overall,
        distance_bands=bands,
        elapsed_wall_sec=time.perf_counter() - t_start,
    )


class _EnvelopeCommandResolver:
    """Picklable/closure-free callable resolving `(strength, angle)` from perceived ball pose in vision probes."""

    def __init__(self, envelope: KickEnvelope, target_xy: tuple[float, float], *, clamp: bool = True) -> None:
        self._envelope = envelope
        self._target_xy = target_xy
        self._clamp = clamp

    def __call__(self, perceived_ball_xy: tuple[float, float]) -> tuple[float, float] | None:
        return self._envelope.map_kick(self._target_xy, perceived_ball_xy, clamp=self._clamp)


def evaluate_probes_vision(
    probes: Sequence[KickProbeSpec],
    envelope: KickEnvelope,
    kick_config: KickPolicyConfig,
    *,
    envelope_path: Path | None = None,
    vision_config: VisionStackConfig | None = None,
    stance: StanceSpec | None = None,
    settle_walk_config: WalkPolicyConfig | None = None,
    fall_criteria: FallCriteria | None = None,
    noise_config: NoiseConfig | None = None,
    sweep_config: KickSweepConfig | None = None,
    robot_xml_path: Path | None = None,
    command_from_perceived_ball: bool = True,
    sampling: ProbeSamplingMode = "uniform_polar",
    progress_callback: Callable[[int, int, KickProbeOutcome], None] | None = None,
) -> KickProbeEvaluationResult:
    """Execute `probes` end-to-end in `VisionKickSim` (real bitbots_vision + soccer_ipm + bitbots_ball_filter)."""
    if not probes:
        raise ValueError("At least one KickProbeSpec must be provided.")

    t_start = time.perf_counter()
    v_cfg = vision_config or VisionStackConfig()
    stance_spec = stance or StanceSpec(name="walkready", settle_duration=1.5)
    fall_cfg = fall_criteria or FallCriteria()
    noise_cfg = noise_config or NoiseConfig()
    sweep_cfg = sweep_config or KickSweepConfig(workers=1)
    resolved_robot_xml = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()

    outcomes: list[KickProbeOutcome] = []
    total = len(probes)

    with VisionKickSim(
        kick_config=kick_config,
        vision_config=v_cfg,
        robot_xml_path=resolved_robot_xml,
        fall_criteria=fall_cfg,
        noise_config=noise_cfg,
    ) as sim:
        snapshot = sim.prepare_stance(stance_spec, settle_walk_config=settle_walk_config, seed=sweep_cfg.base_seed)
        for idx, probe in enumerate(probes, start=1):
            resolver = (
                _EnvelopeCommandResolver(envelope, probe.target_pos_rel, clamp=True)
                if command_from_perceived_ball
                else None
            )
            rollouts = [
                sim.evaluate(
                    snapshot=snapshot,
                    ball_pos_rel=probe.ball_pos_rel,
                    kick_angle_deg=probe.gt_cmd_angle_deg,
                    kick_strength=probe.gt_cmd_strength,
                    max_duration=sweep_cfg.max_duration,
                    post_kick_duration=sweep_cfg.post_kick_duration,
                    kick_speed_threshold=sweep_cfg.kick_speed_threshold,
                    seed=sweep_cfg.base_seed + probe.probe_id * 1000 + trial_idx,
                    command_resolver=resolver,
                )
                for trial_idx in range(sweep_cfg.trials_per_scenario)
            ]
            outcome = aggregate_probe_rollouts(probe, "vision", rollouts)
            outcomes.append(outcome)
            if progress_callback is not None:
                progress_callback(idx, total, outcome)

    overall, bands = summarize_probe_outcomes(outcomes)
    return KickProbeEvaluationResult(
        backend="vision",
        envelope_path=envelope_path,
        policy_type=kick_config.policy_type,
        model_path=kick_config.model_path,
        config_path=kick_config.config_path,
        stance=stance_spec,
        settle_walk_model=snapshot.settle_walk_model,
        settled_base_z=snapshot.settled_base_z,
        settled_tilt_deg=snapshot.settled_tilt_deg,
        command_from_perceived_ball=command_from_perceived_ball,
        trials_per_probe=sweep_cfg.trials_per_scenario,
        seed=sweep_cfg.base_seed,
        sampling=sampling,
        outcomes=tuple(outcomes),
        overall=overall,
        distance_bands=bands,
        elapsed_wall_sec=time.perf_counter() - t_start,
    )


def compare_headless_vs_vision_probes(
    headless: KickProbeEvaluationResult,
    vision: KickProbeEvaluationResult,
) -> KickTransferComparison:
    """Compute paired transferability deltas between headless and vision runs over the same probe IDs."""
    h_by_id = {o.probe.probe_id: o for o in headless.outcomes}
    v_by_id = {o.probe.probe_id: o for o in vision.outcomes}
    common_ids = sorted(set(h_by_id) & set(v_by_id))

    paired_err_diffs: list[float] = []
    paired_rest_shifts: list[float] = []
    for pid in common_ids:
        ho, vo = h_by_id[pid], v_by_id[pid]
        if (
            ho.kick_success_rate > 0.0
            and vo.kick_success_rate > 0.0
            and ho.mean_landing_error_m is not None
            and vo.mean_landing_error_m is not None
        ):
            paired_err_diffs.append(vo.mean_landing_error_m - ho.mean_landing_error_m)
            if ho.mean_actual_rest_pos_rel is not None and vo.mean_actual_rest_pos_rel is not None:
                paired_rest_shifts.append(
                    math.hypot(
                        vo.mean_actual_rest_pos_rel[0] - ho.mean_actual_rest_pos_rel[0],
                        vo.mean_actual_rest_pos_rel[1] - ho.mean_actual_rest_pos_rel[1],
                    )
                )

    def _opt_diff(a: float | None, b: float | None) -> float | None:
        return None if (a is None or b is None) else (a - b)

    return KickTransferComparison(
        headless=headless,
        vision=vision,
        num_paired_both_succeeded=len(paired_err_diffs),
        delta_mean_landing_error_m=_opt_diff(
            vision.overall.mean_landing_error_m, headless.overall.mean_landing_error_m
        ),
        delta_median_landing_error_m=_opt_diff(
            vision.overall.median_landing_error_m, headless.overall.median_landing_error_m
        ),
        delta_p90_landing_error_m=_opt_diff(vision.overall.p90_landing_error_m, headless.overall.p90_landing_error_m),
        mean_paired_error_diff_m=float(np.mean(paired_err_diffs)) if paired_err_diffs else None,
        median_paired_error_diff_m=float(np.median(paired_err_diffs)) if paired_err_diffs else None,
        mean_paired_rest_pos_shift_m=float(np.mean(paired_rest_shifts)) if paired_rest_shifts else None,
        delta_kick_success_rate=vision.overall.kick_success_rate - headless.overall.kick_success_rate,
        delta_survival_rate=vision.overall.survival_rate - headless.overall.survival_rate,
    )
