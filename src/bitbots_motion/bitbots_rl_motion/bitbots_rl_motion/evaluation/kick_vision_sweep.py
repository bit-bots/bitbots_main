"""Full-system kick evaluation sweeps incorporating real ROS 2 vision, IPM, TF, and ball-filter errors."""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol, runtime_checkable

import numpy as np

from bitbots_rl_motion.evaluation.kick_policy import KickPolicyConfig
from bitbots_rl_motion.evaluation.kick_simulator import KickStanceSnapshot
from bitbots_rl_motion.evaluation.kick_sweep import (
    KickScenario,
    KickSweepConfig,
    _circular_mean_deg,
)
from bitbots_rl_motion.evaluation.kick_vision_simulator import (
    VisionKickRolloutResult,
    VisionKickSim,
    VisionStackConfig,
    resolve_kid_field_xml_path,
)
from bitbots_rl_motion.evaluation.policy import WalkPolicyConfig
from bitbots_rl_motion.evaluation.simulator import (
    FallCriteria,
    NoiseConfig,
    StanceSpec,
    resolve_robot_xml_path,
)


@runtime_checkable
class VisionKickEvaluator(Protocol):
    """Minimal evaluator interface required by evaluate_vision_kick_scenario."""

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
    ) -> VisionKickRolloutResult: ...


@dataclass(frozen=True)
class VisionKickScenarioSummary:
    """Aggregated outcome of one or more full-system vision+IPM+kick trials for a single KickScenario."""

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
    # End-to-end perception / IPM / filter aggregates
    acquisition_rate: float
    ball_loss_rate: float
    abort_reasons: tuple[str, ...]
    mean_vision_detection_rate: float
    mean_ipm_projection_rate: float
    total_vision_frames: int
    mean_pre_kick_error_m: float | None
    mean_ipm_error_m: float | None
    max_ipm_error_m: float | None
    mean_ipm_bias_x_m: float | None
    mean_ipm_bias_y_m: float | None
    mean_filter_error_m: float | None
    max_filter_error_m: float | None
    mean_ball_rest_pos_rel: tuple[float, float] | None = None
    std_ball_rest_pos_m: float = 0.0
    mean_ball_rest_displacement: float = 0.0
    std_ball_rest_displacement: float = 0.0


@dataclass(frozen=True)
class VisionKickGroupSummary:
    """Aggregate kick and perception statistics across a group of scenarios (or the entire benchmark)."""

    group: str
    num_scenarios: int
    survival_rate: float
    contact_rate: float
    kick_success_rate: float
    mean_peak_ball_speed: float | None
    mean_abs_speed_error: float | None
    mean_abs_angle_error_deg: float | None
    mean_time_to_contact: float | None
    # Perception / IPM / filter aggregates
    acquisition_rate: float
    ball_loss_rate: float
    mean_vision_detection_rate: float
    mean_ipm_projection_rate: float
    mean_pre_kick_error_m: float | None
    mean_ipm_error_m: float | None
    mean_ipm_bias_x_m: float | None
    mean_ipm_bias_y_m: float | None
    mean_filter_error_m: float | None


@dataclass(frozen=True)
class VisionKickBenchmarkResult:
    """Top-level result container across all evaluated full-system kick scenarios."""

    kick_config: KickPolicyConfig
    robot_xml_path: Path
    world_xml_path: Path
    vision_config: VisionStackConfig
    stance: StanceSpec
    settle_walk_model: str | None
    settled_base_z: float
    settled_tilt_deg: float
    fall_criteria: FallCriteria
    noise_config: NoiseConfig
    sweep_config: KickSweepConfig
    scenarios: tuple[VisionKickScenarioSummary, ...]
    group_summaries: tuple[VisionKickGroupSummary, ...]
    overall_summary: VisionKickGroupSummary
    elapsed_wall_sec: float


def _opt_mean(values: Sequence[float | None]) -> float | None:
    valid = [float(v) for v in values if v is not None]
    return float(np.mean(valid)) if valid else None


def _opt_max(values: Sequence[float | None]) -> float | None:
    valid = [float(v) for v in values if v is not None]
    return float(np.max(valid)) if valid else None


def aggregate_vision_kick_trials(
    scenario: KickScenario,
    rollouts: list[VisionKickRolloutResult],
) -> VisionKickScenarioSummary:
    """Aggregate one or more full-system rollouts of the same KickScenario."""
    if not rollouts:
        raise ValueError("rollouts must be non-empty.")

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
    abort_reasons = tuple(sorted({r.kick_abort_reason for r in rollouts if r.kick_abort_reason is not None}))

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

    return VisionKickScenarioSummary(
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
        acquisition_rate=sum(1 for r in rollouts if r.ball_acquired) / n,
        ball_loss_rate=sum(1 for r in rollouts if r.ball_lost_during_kick) / n,
        abort_reasons=abort_reasons,
        mean_vision_detection_rate=float(np.mean([r.vision_detection_rate for r in rollouts])),
        mean_ipm_projection_rate=float(np.mean([r.ipm_projection_rate for r in rollouts])),
        total_vision_frames=sum(r.vision_frames for r in rollouts),
        mean_pre_kick_error_m=_opt_mean([r.pre_kick_error_m for r in rollouts]),
        mean_ipm_error_m=_opt_mean([r.mean_ipm_error_m for r in rollouts]),
        max_ipm_error_m=_opt_max([r.max_ipm_error_m for r in rollouts]),
        mean_ipm_bias_x_m=_opt_mean([r.mean_ipm_bias_x_m for r in rollouts]),
        mean_ipm_bias_y_m=_opt_mean([r.mean_ipm_bias_y_m for r in rollouts]),
        mean_filter_error_m=_opt_mean([r.mean_filter_error_m for r in rollouts]),
        max_filter_error_m=_opt_max([r.max_filter_error_m for r in rollouts]),
        mean_ball_rest_pos_rel=mean_rest_xy,
        std_ball_rest_pos_m=std_rest_pos_m,
        mean_ball_rest_displacement=float(np.mean(rest_disps)),
        std_ball_rest_displacement=float(np.std(rest_disps)),
    )


def summarize_vision_kick_group(
    group: str,
    summaries: Sequence[VisionKickScenarioSummary],
) -> VisionKickGroupSummary:
    """Compute aggregate kick and perception statistics over a collection of scenarios."""
    if not summaries:
        return VisionKickGroupSummary(
            group=group,
            num_scenarios=0,
            survival_rate=0.0,
            contact_rate=0.0,
            kick_success_rate=0.0,
            mean_peak_ball_speed=None,
            mean_abs_speed_error=None,
            mean_abs_angle_error_deg=None,
            mean_time_to_contact=None,
            acquisition_rate=0.0,
            ball_loss_rate=0.0,
            mean_vision_detection_rate=0.0,
            mean_ipm_projection_rate=0.0,
            mean_pre_kick_error_m=None,
            mean_ipm_error_m=None,
            mean_ipm_bias_x_m=None,
            mean_ipm_bias_y_m=None,
            mean_filter_error_m=None,
        )

    successful = [s for s in summaries if s.kick_success_rate > 0.0]
    speed_errs = [abs(s.mean_speed_error) for s in successful if s.mean_speed_error is not None]
    angle_errs = [s.mean_abs_angle_error_deg for s in successful if s.mean_abs_angle_error_deg is not None]
    contact_times = [s.mean_time_to_contact for s in successful if s.mean_time_to_contact is not None]

    return VisionKickGroupSummary(
        group=group,
        num_scenarios=len(summaries),
        survival_rate=float(np.mean([s.survival_rate for s in summaries])),
        contact_rate=float(np.mean([s.contact_rate for s in summaries])),
        kick_success_rate=float(np.mean([s.kick_success_rate for s in summaries])),
        mean_peak_ball_speed=float(np.mean([s.mean_peak_ball_speed for s in successful])) if successful else None,
        mean_abs_speed_error=float(np.mean(speed_errs)) if speed_errs else None,
        mean_abs_angle_error_deg=float(np.mean(angle_errs)) if angle_errs else None,
        mean_time_to_contact=float(np.mean(contact_times)) if contact_times else None,
        acquisition_rate=float(np.mean([s.acquisition_rate for s in summaries])),
        ball_loss_rate=float(np.mean([s.ball_loss_rate for s in summaries])),
        mean_vision_detection_rate=float(np.mean([s.mean_vision_detection_rate for s in summaries])),
        mean_ipm_projection_rate=float(np.mean([s.mean_ipm_projection_rate for s in summaries])),
        mean_pre_kick_error_m=_opt_mean([s.mean_pre_kick_error_m for s in summaries]),
        mean_ipm_error_m=_opt_mean([s.mean_ipm_error_m for s in summaries]),
        mean_ipm_bias_x_m=_opt_mean([s.mean_ipm_bias_x_m for s in summaries]),
        mean_ipm_bias_y_m=_opt_mean([s.mean_ipm_bias_y_m for s in summaries]),
        mean_filter_error_m=_opt_mean([s.mean_filter_error_m for s in summaries]),
    )


def evaluate_vision_kick_scenario(
    sim: VisionKickEvaluator,
    snapshot: KickStanceSnapshot,
    scenario: KickScenario,
    sweep_cfg: KickSweepConfig,
) -> VisionKickScenarioSummary:
    """Evaluate all configured full-system trials for a single KickScenario."""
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
    return aggregate_vision_kick_trials(scenario, rollouts)


def run_vision_kick_benchmark(
    kick_config: KickPolicyConfig,
    scenarios: list[KickScenario],
    *,
    vision_config: VisionStackConfig | None = None,
    stance: StanceSpec | None = None,
    settle_walk_config: WalkPolicyConfig | None = None,
    fall_criteria: FallCriteria | None = None,
    noise_config: NoiseConfig | None = None,
    sweep_config: KickSweepConfig | None = None,
    robot_xml_path: Path | None = None,
    output_dir: Path | None = None,
    progress_callback: Callable[[int, int, VisionKickScenarioSummary], None] | None = None,
) -> VisionKickBenchmarkResult:
    """Start the real ROS 2 vision/IPM/ball-filter stack once and evaluate all requested kick scenarios.

    When `output_dir` is provided, manages `status.json` (`kind: "kick_vision"`) atomically, refuses
    conflicting parameters, skips already completed scenarios, allows adding new scenarios, and
    atomically updates `status.json`, `results.json`, and CSV exports after every scenario.
    """
    if not scenarios:
        raise ValueError("At least one KickScenario must be provided.")

    t_start = time.perf_counter()
    v_cfg = vision_config or VisionStackConfig()
    stance_spec = stance or StanceSpec(name="walkready", settle_duration=1.5)
    fall_cfg = fall_criteria or FallCriteria()
    noise_cfg = noise_config or NoiseConfig()
    sweep_cfg = sweep_config or KickSweepConfig(workers=1)
    resolved_robot_xml = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()
    resolved_world_xml = (v_cfg.world_xml_path or resolve_kid_field_xml_path()).expanduser().resolve()

    store = None
    prior_elapsed = 0.0
    if output_dir is not None:
        from bitbots_rl_motion.evaluation.kick_vision_reporting import (
            save_vision_kick_csvs,
            save_vision_kick_json,
        )
        from bitbots_rl_motion.evaluation.state import (
            KickVisionStatusStore,
            kick_vision_base_parameters,
        )

        base_params = kick_vision_base_parameters(
            kick_config=kick_config,
            robot_xml_path=resolved_robot_xml,
            world_xml_path=resolved_world_xml,
            vision_config=v_cfg,
            stance=stance_spec,
            settle_walk_config=settle_walk_config,
            fall_criteria=fall_cfg,
            noise_config=noise_cfg,
            sweep_config=sweep_cfg,
        )
        store = KickVisionStatusStore(output_dir, base_params, scenarios)
        prior_elapsed = store.elapsed_wall_sec
        pending_scenarios = store.pending_unique_scenarios
        total_unique = len(store.completed) + len(pending_scenarios)
    else:
        pending_scenarios = list(scenarios)
        total_unique = len(scenarios)

    def _build_benchmark(
        ordered_summaries: list[VisionKickScenarioSummary],
        settle_walk_model: str | None,
        settled_z: float,
        settled_tilt: float,
        elapsed_sec: float,
    ) -> VisionKickBenchmarkResult:
        groups_ordered: list[str] = []
        for s in ordered_summaries:
            if s.scenario.group not in groups_ordered:
                groups_ordered.append(s.scenario.group)
        group_summaries = tuple(
            summarize_vision_kick_group(g, [s for s in ordered_summaries if s.scenario.group == g])
            for g in groups_ordered
        )
        overall_summary = summarize_vision_kick_group("overall", ordered_summaries)
        return VisionKickBenchmarkResult(
            kick_config=kick_config,
            robot_xml_path=resolved_robot_xml,
            world_xml_path=resolved_world_xml,
            vision_config=v_cfg,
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
        settle_walk_model: str | None,
        settled_z: float,
        settled_tilt: float,
    ) -> None:
        if store is None or output_dir is None:
            return
        partial = _build_benchmark(
            store.ordered_completed_summaries,
            settle_walk_model,
            settled_z,
            settled_tilt,
            prior_elapsed + (time.perf_counter() - t_start),
        )
        save_vision_kick_json(partial, output_dir / "results.json")
        save_vision_kick_csvs(partial, output_dir)

    # Fast path: resuming an already-complete folder with no new scenarios does not need to launch ROS 2.
    if not pending_scenarios and store is not None:
        settled_z = store.settled_base_z if store.settled_base_z is not None else 0.0
        settled_tilt = store.settled_tilt_deg if store.settled_tilt_deg is not None else 0.0
        settle_walk_model = store.settle_walk_model
        total_elapsed = prior_elapsed + (time.perf_counter() - t_start)
        store.mark_completed(total_elapsed)
        result = _build_benchmark(
            store.ordered_completed_summaries,
            settle_walk_model,
            settled_z,
            settled_tilt,
            total_elapsed,
        )
        if output_dir is not None:
            save_vision_kick_json(result, output_dir / "results.json")
            save_vision_kick_csvs(result, output_dir)
        return result

    completed_count = len(store.completed) if store is not None else 0
    local_summaries: list[VisionKickScenarioSummary] = []

    with VisionKickSim(
        kick_config=kick_config,
        vision_config=v_cfg,
        robot_xml_path=resolved_robot_xml,
        fall_criteria=fall_cfg,
        noise_config=noise_cfg,
    ) as sim:
        snapshot = sim.prepare_stance(
            stance_spec,
            settle_walk_config=settle_walk_config,
            seed=sweep_cfg.base_seed,
        )
        settled_z = snapshot.settled_base_z
        settled_tilt = snapshot.settled_tilt_deg
        settle_walk_model = snapshot.settle_walk_model
        if store is not None:
            store.record_stance_summary(settled_z, settled_tilt, settle_walk_model)

        for scenario in pending_scenarios:
            summary = evaluate_vision_kick_scenario(sim, snapshot, scenario, sweep_cfg)
            completed_count += 1
            if store is not None:
                store.record_scenario_summary(summary, prior_elapsed + (time.perf_counter() - t_start))
                _persist_incremental(settle_walk_model, settled_z, settled_tilt)
            else:
                local_summaries.append(summary)
            if progress_callback is not None:
                progress_callback(completed_count, total_unique, summary)

    total_elapsed = prior_elapsed + (time.perf_counter() - t_start)
    if store is not None:
        store.mark_completed(total_elapsed)
        ordered = store.ordered_completed_summaries
    else:
        ordered = local_summaries

    result = _build_benchmark(ordered, settle_walk_model, settled_z, settled_tilt, total_elapsed)
    if store is not None and output_dir is not None:
        save_vision_kick_json(result, output_dir / "results.json")
        save_vision_kick_csvs(result, output_dir)
    return result
