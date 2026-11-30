"""Systematic kick evaluation sweeps varying relative ball position, kick angle, and kick strength."""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, Protocol, runtime_checkable

import numpy as np

from bitbots_rl_motion.evaluation.kick_policy import KickPolicyConfig
from bitbots_rl_motion.evaluation.kick_simulator import (
    HeadlessKickSim,
    KickRolloutResult,
    KickStanceSnapshot,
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

KickPresetName = Literal["overview", "ball_grid", "angles", "strengths", "grid", "envelope"]

DEFAULT_BALL_X = (0.20, 0.35, 0.50, 0.65, 0.80)
DEFAULT_BALL_Y = (-0.30, -0.15, 0.0, 0.15, 0.30)
DEFAULT_KICK_ANGLES = (-150.0, -120.0, -90.0, -60.0, -30.0, 0.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0)
DEFAULT_KICK_STRENGTHS = (1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0)

# Dense 4D grid covering ball workspace (12.5 cm step) x 360-deg directions (15 deg step) x gameplay kick strengths.
DEFAULT_ENVELOPE_BALL_X = (0.15, 0.275, 0.40, 0.525, 0.65, 0.775, 0.90)
DEFAULT_ENVELOPE_BALL_Y = (-0.375, -0.25, -0.125, 0.0, 0.125, 0.25, 0.375)
DEFAULT_ENVELOPE_KICK_ANGLES = tuple(float(a) for a in range(-165, 181, 15))
DEFAULT_ENVELOPE_KICK_STRENGTHS = (0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0)


@runtime_checkable
class KickEvaluator(Protocol):
    """Minimal evaluator interface required by evaluate_kick_scenario."""

    def evaluate(
        self,
        snapshot: KickStanceSnapshot,
        ball_pos_rel: tuple[float, float],
        kick_angle_deg: float,
        kick_strength: float,
        *,
        max_duration: float = 4.0,
        post_kick_duration: float = 1.0,
        kick_speed_threshold: float = 0.5,
        seed: int | None = None,
    ) -> KickRolloutResult: ...


@dataclass(frozen=True)
class KickScenario:
    """Single kick test condition in (ball_x, ball_y, kick_angle_deg, kick_strength) space."""

    group: str
    ball_pos_rel: tuple[float, float]
    kick_angle_deg: float
    kick_strength: float


@dataclass(frozen=True)
class KickSweepConfig:
    """Rollout duration, success thresholds, repetition, and parallelism settings."""

    max_duration: float = 4.0
    post_kick_duration: float = 1.0
    kick_speed_threshold: float = 0.5
    trials_per_scenario: int = 1
    base_seed: int = 0
    workers: int = 1
    max_worker_rss_mb: float | None = DEFAULT_MAX_WORKER_RSS_MB

    def __post_init__(self) -> None:
        if self.max_duration <= 0.0:
            raise ValueError(f"max_duration must be > 0, got {self.max_duration}.")
        if self.post_kick_duration < 0.0:
            raise ValueError(f"post_kick_duration must be >= 0, got {self.post_kick_duration}.")
        if self.kick_speed_threshold <= 0.0:
            raise ValueError(f"kick_speed_threshold must be > 0, got {self.kick_speed_threshold}.")
        if self.trials_per_scenario < 1:
            raise ValueError(f"trials_per_scenario must be >= 1, got {self.trials_per_scenario}.")
        if self.workers < 1:
            raise ValueError(f"workers must be >= 1, got {self.workers}.")
        if self.max_worker_rss_mb is not None and self.max_worker_rss_mb <= 0.0:
            raise ValueError(f"max_worker_rss_mb must be > 0 or None, got {self.max_worker_rss_mb}.")


@dataclass(frozen=True)
class KickScenarioSummary:
    """Aggregated outcome of one or more trials for a single KickScenario."""

    scenario: KickScenario
    num_trials: int
    survived: bool
    survival_rate: float
    contact_rate: float
    kick_succeeded: bool
    kick_success_rate: float
    mean_time_to_contact: float | None
    mean_peak_ball_speed: float
    std_peak_ball_speed: float
    mean_peak_ball_speed_3d: float
    mean_speed_error: float | None
    mean_launch_angle_deg: float | None
    mean_angle_error_deg: float | None
    mean_abs_angle_error_deg: float | None
    mean_ball_displacement: float
    mean_max_ball_height: float
    max_tilt_deg: float
    min_base_z: float
    fall_reasons: tuple[str, ...]
    min_time_to_fall: float | None
    mean_ball_rest_pos_rel: tuple[float, float] | None = None
    std_ball_rest_pos_m: float = 0.0
    mean_ball_rest_displacement: float = 0.0
    std_ball_rest_displacement: float = 0.0


@dataclass(frozen=True)
class KickGroupSummary:
    """Aggregate statistics across a group of kick scenarios (or the entire benchmark)."""

    group: str
    num_scenarios: int
    survival_rate: float
    contact_rate: float
    kick_success_rate: float
    mean_peak_ball_speed: float | None
    mean_abs_speed_error: float | None
    mean_abs_angle_error_deg: float | None
    mean_time_to_contact: float | None


@dataclass(frozen=True)
class KickBenchmarkResult:
    """Top-level result container across all evaluated kick scenarios."""

    kick_config: KickPolicyConfig
    robot_xml_path: Path
    stance: StanceSpec
    settle_walk_model: str | None
    settled_base_z: float
    settled_tilt_deg: float
    fall_criteria: FallCriteria
    noise_config: NoiseConfig
    sweep_config: KickSweepConfig
    scenarios: tuple[KickScenarioSummary, ...]
    group_summaries: tuple[KickGroupSummary, ...]
    overall_summary: KickGroupSummary
    elapsed_wall_sec: float


def parse_float_spec(spec: str) -> list[float]:
    """Parse either a comma-separated list ('0.2,0.4,0.6') or 'start:stop:step' range ('-90:90:30')."""
    text = spec.strip()
    if not text:
        raise ValueError("Empty numeric specification.")
    if ":" in text and "," not in text:
        parts = [p.strip() for p in text.split(":")]
        if len(parts) != 3:
            raise ValueError(f"Range specification '{spec}' must have format 'start:stop:step'.")
        start, stop, step = (float(p) for p in parts)
        if step <= 0.0:
            raise ValueError(f"Range step must be > 0, got {step} in '{spec}'.")
        if start > stop:
            raise ValueError(f"Range start ({start}) must be <= stop ({stop}) in '{spec}'.")
        values: list[float] = []
        idx = 0
        while True:
            val = start + idx * step
            if val > stop + 1e-9:
                break
            values.append(round(min(val, stop), 10))
            idx += 1
        if not values:
            raise ValueError(f"Range specification '{spec}' produced no values.")
        return values

    values = [float(p.strip()) for p in text.split(",") if p.strip()]
    if not values:
        raise ValueError(f"Could not parse any floats from '{spec}'.")
    return values


def build_kick_preset(
    preset: KickPresetName = "overview",
    *,
    ball_xs: Sequence[float] = DEFAULT_BALL_X,
    ball_ys: Sequence[float] = DEFAULT_BALL_Y,
    kick_angles_deg: Sequence[float] = DEFAULT_KICK_ANGLES,
    kick_strengths: Sequence[float] = DEFAULT_KICK_STRENGTHS,
    nominal_ball_pos: tuple[float, float] = (0.35, 0.0),
    nominal_angle_deg: float = 0.0,
    nominal_strength: float = 4.0,
) -> list[KickScenario]:
    """Construct standard sets of kick scenarios varying ball position, kick angle, and kick strength."""
    xs = [float(v) for v in ball_xs]
    ys = [float(v) for v in ball_ys]
    angles = [float(v) for v in kick_angles_deg]
    strengths = [float(v) for v in kick_strengths]

    if not xs or not ys or not angles or not strengths:
        raise ValueError("ball_xs, ball_ys, kick_angles_deg, and kick_strengths must all be non-empty.")

    if preset == "overview":
        scenarios: list[KickScenario] = []
        for bx in xs:
            for by in ys:
                scenarios.append(KickScenario("ball_position", (bx, by), nominal_angle_deg, nominal_strength))
        for ang in angles:
            scenarios.append(KickScenario("kick_angle", nominal_ball_pos, ang, nominal_strength))
        for strength in strengths:
            scenarios.append(KickScenario("kick_strength", nominal_ball_pos, nominal_angle_deg, strength))
        return scenarios

    if preset == "ball_grid":
        return [KickScenario("ball_position", (bx, by), nominal_angle_deg, nominal_strength) for bx in xs for by in ys]

    if preset == "angles":
        return [KickScenario("kick_angle", nominal_ball_pos, ang, nominal_strength) for ang in angles]

    if preset == "strengths":
        return [KickScenario("kick_strength", nominal_ball_pos, nominal_angle_deg, s) for s in strengths]

    if preset == "grid":
        return [
            KickScenario("grid", (bx, by), ang, strength)
            for bx in xs
            for by in ys
            for ang in angles
            for strength in strengths
        ]

    if preset == "envelope":
        return [
            KickScenario("envelope", (bx, by), ang, strength)
            for bx in xs
            for by in ys
            for ang in angles
            for strength in strengths
        ]

    raise ValueError(f"Unknown kick preset '{preset}'.")


def _circular_mean_deg(angles_deg: Sequence[float]) -> float | None:
    if not angles_deg:
        return None
    rads = np.radians(np.asarray(angles_deg, dtype=np.float64))
    return float(math.degrees(math.atan2(float(np.mean(np.sin(rads))), float(np.mean(np.cos(rads))))))


def aggregate_kick_trials(scenario: KickScenario, rollouts: list[KickRolloutResult]) -> KickScenarioSummary:
    """Aggregate one or more rollouts of the same KickScenario."""
    n = len(rollouts)
    survived_runs = [r for r in rollouts if r.survived]
    failed_runs = [r for r in rollouts if not r.survived]
    contact_runs = [r for r in rollouts if r.ball_contacted]
    success_runs = [r for r in rollouts if r.kick_succeeded]

    contact_times = [r.time_to_contact for r in contact_runs if r.time_to_contact is not None]
    speed_errors = [r.speed_error for r in contact_runs if r.speed_error is not None]
    launch_angles = [r.launch_angle_deg for r in contact_runs if r.launch_angle_deg is not None]
    angle_errors = [r.angle_error_deg for r in contact_runs if r.angle_error_deg is not None]

    peak_speeds = [r.peak_ball_speed for r in rollouts]
    fall_reasons = tuple(sorted({r.fall_reason for r in failed_runs if r.fall_reason is not None}))
    fall_times = [r.time_to_fall for r in failed_runs if r.time_to_fall is not None]

    rest_source = success_runs or contact_runs or rollouts
    rest_pts = np.array(
        [r.ball_rest_pos_rel if r.ball_rest_pos_rel is not None else r.ball_end_pos_rel for r in rest_source],
        dtype=np.float64,
    )
    mean_rest_xy = (float(np.mean(rest_pts[:, 0])), float(np.mean(rest_pts[:, 1])))
    diffs = rest_pts - np.array([mean_rest_xy[0], mean_rest_xy[1]], dtype=np.float64)
    std_rest_pos_m = float(math.sqrt(float(np.mean(np.sum(diffs * diffs, axis=1)))))
    rest_disps = [
        r.ball_rest_displacement if r.ball_rest_displacement is not None else r.ball_displacement for r in rest_source
    ]

    return KickScenarioSummary(
        scenario=scenario,
        num_trials=n,
        survived=len(failed_runs) == 0,
        survival_rate=len(survived_runs) / n,
        contact_rate=len(contact_runs) / n,
        kick_succeeded=len(success_runs) == n,
        kick_success_rate=len(success_runs) / n,
        mean_time_to_contact=float(np.mean(contact_times)) if contact_times else None,
        mean_peak_ball_speed=float(np.mean(peak_speeds)),
        std_peak_ball_speed=float(np.std(peak_speeds)),
        mean_peak_ball_speed_3d=float(np.mean([r.peak_ball_speed_3d for r in rollouts])),
        mean_speed_error=float(np.mean(speed_errors)) if speed_errors else None,
        mean_launch_angle_deg=_circular_mean_deg(launch_angles),
        mean_angle_error_deg=_circular_mean_deg(angle_errors),
        mean_abs_angle_error_deg=float(np.mean([abs(a) for a in angle_errors])) if angle_errors else None,
        mean_ball_displacement=float(np.mean([r.ball_displacement for r in rollouts])),
        mean_max_ball_height=float(np.mean([r.max_ball_height for r in rollouts])),
        max_tilt_deg=float(max(r.max_tilt_deg for r in rollouts)),
        min_base_z=float(min(r.min_base_z for r in rollouts)),
        fall_reasons=fall_reasons,
        min_time_to_fall=min(fall_times) if fall_times else None,
        mean_ball_rest_pos_rel=mean_rest_xy,
        std_ball_rest_pos_m=std_rest_pos_m,
        mean_ball_rest_displacement=float(np.mean(rest_disps)),
        std_ball_rest_displacement=float(np.std(rest_disps)),
    )


def summarize_kick_group(group: str, summaries: Sequence[KickScenarioSummary]) -> KickGroupSummary:
    """Compute aggregate statistics over a collection of KickScenarioSummary entries."""
    if not summaries:
        return KickGroupSummary(
            group=group,
            num_scenarios=0,
            survival_rate=0.0,
            contact_rate=0.0,
            kick_success_rate=0.0,
            mean_peak_ball_speed=None,
            mean_abs_speed_error=None,
            mean_abs_angle_error_deg=None,
            mean_time_to_contact=None,
        )

    successful = [s for s in summaries if s.kick_success_rate > 0.0]
    speed_errs = [abs(s.mean_speed_error) for s in successful if s.mean_speed_error is not None]
    angle_errs = [s.mean_abs_angle_error_deg for s in successful if s.mean_abs_angle_error_deg is not None]
    contact_times = [s.mean_time_to_contact for s in successful if s.mean_time_to_contact is not None]

    return KickGroupSummary(
        group=group,
        num_scenarios=len(summaries),
        survival_rate=float(np.mean([s.survival_rate for s in summaries])),
        contact_rate=float(np.mean([s.contact_rate for s in summaries])),
        kick_success_rate=float(np.mean([s.kick_success_rate for s in summaries])),
        mean_peak_ball_speed=float(np.mean([s.mean_peak_ball_speed for s in successful])) if successful else None,
        mean_abs_speed_error=float(np.mean(speed_errs)) if speed_errs else None,
        mean_abs_angle_error_deg=float(np.mean(angle_errs)) if angle_errs else None,
        mean_time_to_contact=float(np.mean(contact_times)) if contact_times else None,
    )


def evaluate_kick_scenario(
    sim: KickEvaluator,
    snapshot: KickStanceSnapshot,
    scenario: KickScenario,
    sweep_cfg: KickSweepConfig,
) -> KickScenarioSummary:
    """Evaluate all configured trials for a single KickScenario."""
    rollouts = [
        sim.evaluate(
            snapshot=snapshot,
            ball_pos_rel=scenario.ball_pos_rel,
            kick_angle_deg=scenario.kick_angle_deg,
            kick_strength=scenario.kick_strength,
            max_duration=sweep_cfg.max_duration,
            post_kick_duration=sweep_cfg.post_kick_duration,
            kick_speed_threshold=sweep_cfg.kick_speed_threshold,
            seed=sweep_cfg.base_seed + trial_idx,
        )
        for trial_idx in range(sweep_cfg.trials_per_scenario)
    ]
    return aggregate_kick_trials(scenario, rollouts)


# Worker process state for multiprocessing across independent scenarios.
_WORKER_KICK_SIM: HeadlessKickSim | None = None
_WORKER_KICK_SNAPSHOT: KickStanceSnapshot | None = None
_WORKER_KICK_CFG: KickSweepConfig | None = None


def _init_kick_worker(
    kick_config: KickPolicyConfig,
    robot_xml_path: Path,
    fall_criteria: FallCriteria,
    noise_config: NoiseConfig,
    snapshot: KickStanceSnapshot,
    sweep_cfg: KickSweepConfig,
) -> None:
    global _WORKER_KICK_SIM, _WORKER_KICK_SNAPSHOT, _WORKER_KICK_CFG
    _WORKER_KICK_SIM = HeadlessKickSim(
        kick_config=kick_config,
        robot_xml_path=robot_xml_path,
        fall_criteria=fall_criteria,
        noise_config=noise_config,
        intra_op_threads=1,
    )
    _WORKER_KICK_SNAPSHOT = snapshot
    _WORKER_KICK_CFG = sweep_cfg


def _run_kick_scenario_in_worker(scenario: KickScenario) -> KickScenarioSummary:
    assert _WORKER_KICK_SIM is not None
    assert _WORKER_KICK_SNAPSHOT is not None
    assert _WORKER_KICK_CFG is not None
    return evaluate_kick_scenario(_WORKER_KICK_SIM, _WORKER_KICK_SNAPSHOT, scenario, _WORKER_KICK_CFG)


def run_kick_benchmark(
    kick_config: KickPolicyConfig,
    scenarios: list[KickScenario],
    *,
    stance: StanceSpec | None = None,
    settle_walk_config: WalkPolicyConfig | None = None,
    fall_criteria: FallCriteria | None = None,
    noise_config: NoiseConfig | None = None,
    sweep_config: KickSweepConfig | None = None,
    robot_xml_path: Path | None = None,
    output_dir: Path | None = None,
    progress_callback: Callable[[int, int, KickScenarioSummary], None] | None = None,
) -> KickBenchmarkResult:
    """Prepare the starting stance once and evaluate all requested kick scenarios.

    When `output_dir` is provided, writes `status.json` on startup, validates against any existing
    status file (refusing conflicting parameters while allowing newly added scenarios), skips already
    completed scenarios, and atomically updates `status.json`, `results.json`, and CSVs after each run.
    """
    if not scenarios:
        raise ValueError("At least one KickScenario must be provided.")

    t_start = time.perf_counter()
    stance_spec = stance or StanceSpec(name="walkready", settle_duration=1.5)
    fall_cfg = fall_criteria or FallCriteria()
    noise_cfg = noise_config or NoiseConfig()
    sweep_cfg = sweep_config or KickSweepConfig()
    resolved_robot_xml = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()

    store = None
    prior_elapsed = 0.0
    if output_dir is not None:
        from bitbots_rl_motion.evaluation.kick_reporting import save_kick_csvs, save_kick_json
        from bitbots_rl_motion.evaluation.state import KickStatusStore, kick_base_parameters

        base_params = kick_base_parameters(
            kick_config=kick_config,
            robot_xml_path=resolved_robot_xml,
            stance=stance_spec,
            settle_walk_config=settle_walk_config,
            fall_criteria=fall_cfg,
            noise_config=noise_cfg,
            sweep_config=sweep_cfg,
        )
        store = KickStatusStore(output_dir, base_params, scenarios)
        prior_elapsed = store.elapsed_wall_sec
        pending_scenarios = store.pending_unique_scenarios
        total_unique = len(store.completed) + len(pending_scenarios)
    else:
        pending_scenarios = list(scenarios)
        total_unique = len(scenarios)

    def _build_benchmark(
        ordered_summaries: list[KickScenarioSummary],
        settle_walk_model: str | None,
        settled_z: float,
        settled_tilt: float,
        elapsed_sec: float,
    ) -> KickBenchmarkResult:
        groups_ordered: list[str] = []
        for s in ordered_summaries:
            if s.scenario.group not in groups_ordered:
                groups_ordered.append(s.scenario.group)
        group_summaries = tuple(
            summarize_kick_group(g, [s for s in ordered_summaries if s.scenario.group == g]) for g in groups_ordered
        )
        overall_summary = summarize_kick_group("overall", ordered_summaries)
        return KickBenchmarkResult(
            kick_config=kick_config,
            robot_xml_path=resolved_robot_xml,
            stance=stance_spec,
            settle_walk_model=settle_walk_model,
            settled_base_z=settled_z,
            settled_tilt_deg=settled_tilt,
            fall_criteria=fall_cfg,
            noise_config=noise_cfg,
            sweep_config=sweep_cfg,
            scenarios=tuple(ordered_summaries),
            group_summaries=group_summaries,
            overall_summary=overall_summary,
            elapsed_wall_sec=elapsed_sec,
        )

    def _persist_incremental(
        settle_walk_model: str | None, settled_z: float, settled_tilt: float, elapsed_sec: float
    ) -> None:
        if store is None or output_dir is None:
            return
        partial = _build_benchmark(
            store.ordered_completed_summaries, settle_walk_model, settled_z, settled_tilt, elapsed_sec
        )
        save_kick_json(partial, store.output_dir / "results.json")
        save_kick_csvs(partial, store.output_dir)

    if store is not None and not pending_scenarios:
        settled_z = 0.0 if store.settled_base_z is None else store.settled_base_z
        settled_tilt = 0.0 if store.settled_tilt_deg is None else store.settled_tilt_deg
        store.mark_completed(prior_elapsed)
        final_result = _build_benchmark(
            store.ordered_completed_summaries,
            store.settle_walk_model,
            settled_z,
            settled_tilt,
            prior_elapsed,
        )
        save_kick_json(final_result, store.output_dir / "results.json")
        save_kick_csvs(final_result, store.output_dir)
        return final_result

    sim = HeadlessKickSim(
        kick_config=kick_config,
        robot_xml_path=resolved_robot_xml,
        fall_criteria=fall_cfg,
        noise_config=noise_cfg,
        intra_op_threads=1,
    )
    snapshot = sim.prepare_stance(stance_spec, settle_walk_config=settle_walk_config)
    if store is not None:
        store.record_stance_summary(snapshot.settled_base_z, snapshot.settled_tilt_deg, snapshot.settle_walk_model)

    results: list[KickScenarioSummary] = []
    completed_count = total_unique - len(pending_scenarios)
    # For large sweeps (>50 pending), batch disk checkpoints every ~5s (and always flush in `finally`)
    # to avoid rewriting multi-megabyte JSON/CSV files thousands of times while keeping interruption loss <=5s.
    batch_checkpoints = len(pending_scenarios) > 50
    checkpoint_interval_sec = 5.0
    last_flush_time = time.perf_counter()
    unflushed_count = 0

    def _flush_store(elapsed_now: float) -> None:
        nonlocal last_flush_time, unflushed_count
        if store is None:
            return
        store.write(state="running")
        _persist_incremental(
            snapshot.settle_walk_model, snapshot.settled_base_z, snapshot.settled_tilt_deg, elapsed_now
        )
        last_flush_time = time.perf_counter()
        unflushed_count = 0

    def _on_scenario_done(res: KickScenarioSummary) -> None:
        nonlocal completed_count, unflushed_count
        completed_count += 1
        elapsed_now = prior_elapsed + (time.perf_counter() - t_start)
        if store is not None:
            if not batch_checkpoints:
                store.record_scenario_summary(res, elapsed_now, flush=True)
                _persist_incremental(
                    snapshot.settle_walk_model, snapshot.settled_base_z, snapshot.settled_tilt_deg, elapsed_now
                )
            else:
                store.record_scenario_summary(res, elapsed_now, flush=False)
                unflushed_count += 1
                if unflushed_count >= 50 or (time.perf_counter() - last_flush_time) >= checkpoint_interval_sec:
                    _flush_store(elapsed_now)
        else:
            results.append(res)
        if progress_callback is not None:
            progress_callback(completed_count, total_unique, res)

    use_watchdog_pool = (sweep_cfg.workers > 1 and len(pending_scenarios) > 1) or (
        sweep_cfg.max_worker_rss_mb is not None and len(pending_scenarios) > 20
    )
    try:
        if not use_watchdog_pool:
            for scenario in pending_scenarios:
                res = evaluate_kick_scenario(sim, snapshot, scenario, sweep_cfg)
                _on_scenario_done(res)
        else:
            robot_xml_for_workers = sim.robot_xml_path
            # Release the parent simulator before spawning workers so parent RSS stays minimal.
            del sim
            run_tasks_with_memory_watchdog(
                pending_scenarios,
                _run_kick_scenario_in_worker,
                initializer=_init_kick_worker,
                initargs=(
                    kick_config,
                    robot_xml_for_workers,
                    fall_cfg,
                    noise_cfg,
                    snapshot,
                    sweep_cfg,
                ),
                max_workers=sweep_cfg.workers,
                max_worker_rss_mb=sweep_cfg.max_worker_rss_mb,
                on_result=_on_scenario_done,
            )
    finally:
        if store is not None and unflushed_count > 0:
            _flush_store(prior_elapsed + (time.perf_counter() - t_start))

    elapsed_total = prior_elapsed + (time.perf_counter() - t_start)
    if store is not None:
        store.mark_completed(elapsed_total)
        final_result = _build_benchmark(
            store.ordered_completed_summaries,
            snapshot.settle_walk_model,
            snapshot.settled_base_z,
            snapshot.settled_tilt_deg,
            elapsed_total,
        )
        save_kick_json(final_result, store.output_dir / "results.json")
        save_kick_csvs(final_result, store.output_dir)
        return final_result

    return _build_benchmark(
        results,
        snapshot.settle_walk_model,
        snapshot.settled_base_z,
        snapshot.settled_tilt_deg,
        elapsed_total,
    )
