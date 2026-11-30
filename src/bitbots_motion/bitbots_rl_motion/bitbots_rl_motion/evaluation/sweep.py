"""Systematic cmd_vel ray sweeps and binary-search stability boundary finder."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal, Protocol, runtime_checkable

import numpy as np

from bitbots_rl_motion.evaluation.envelope import ValidityCriteria
from bitbots_rl_motion.evaluation.policy import WalkPolicyConfig
from bitbots_rl_motion.evaluation.simulator import (
    FallCriteria,
    HeadlessWalkSim,
    NoiseConfig,
    RolloutResult,
    SimulationSnapshot,
    StanceSpec,
    resolve_robot_xml_path,
)
from bitbots_rl_motion.evaluation.worker_pool import (
    DEFAULT_MAX_WORKER_RSS_MB,
    run_tasks_with_memory_watchdog,
)

PresetName = Literal["axes", "planar", "planar_only", "turning_walk", "all", "envelope"]
RayUnits = Literal["m/s", "rad/s", "mixed"]
DEFAULT_ENVELOPE_THETAS: tuple[float, ...] = (-3.0, -2.5, -2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0)


@runtime_checkable
class WalkEvaluator(Protocol):
    """Minimal evaluator interface required by sweep_ray."""

    def evaluate(
        self,
        snapshot: SimulationSnapshot,
        cmd_vel: tuple[float, float, float],
        eval_duration: float = 4.0,
        warmup_duration: float = 1.5,
        stop_signal: bool = False,
        seed: int | None = None,
    ) -> RolloutResult: ...


@dataclass(frozen=True)
class RaySpec:
    """A ray `origin + s * direction` in 3D cmd_vel = (vx, vy, vtheta) space along which `s >= 0` is swept."""

    name: str
    direction: tuple[float, float, float]
    max_bound: float
    coarse_step: float
    tolerance: float
    units: RayUnits = "m/s"
    origin: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        vec = np.asarray(self.direction, dtype=np.float64)
        norm = float(np.linalg.norm(vec))
        if norm <= 0.0 or not np.all(np.isfinite(vec)):
            raise ValueError(f"Ray '{self.name}' direction must be finite and non-zero, got {self.direction}.")
        unit = tuple(float(v / norm) for v in vec)
        object.__setattr__(self, "direction", unit)

        orig = np.asarray(self.origin, dtype=np.float64)
        if orig.shape != (3,) or not np.all(np.isfinite(orig)):
            raise ValueError(f"Ray '{self.name}' origin must be a finite 3-tuple, got {self.origin}.")
        object.__setattr__(self, "origin", (float(orig[0]), float(orig[1]), float(orig[2])))

        if self.max_bound <= 0.0:
            raise ValueError(f"Ray '{self.name}' max_bound must be > 0, got {self.max_bound}.")
        if self.coarse_step <= 0.0:
            raise ValueError(f"Ray '{self.name}' coarse_step must be > 0, got {self.coarse_step}.")
        if self.tolerance <= 0.0:
            raise ValueError(f"Ray '{self.name}' tolerance must be > 0, got {self.tolerance}.")

    @property
    def is_planar(self) -> bool:
        """True for horizontal translational rays in the theta=0 plane."""
        return abs(self.direction[2]) < 1e-9 and abs(self.origin[2]) < 1e-9

    @property
    def is_planar_slice(self) -> bool:
        """True for horizontal translational rays at any fixed theta slice `origin[2]`."""
        return abs(self.direction[2]) < 1e-9 and abs(self.origin[0]) < 1e-9 and abs(self.origin[1]) < 1e-9

    @property
    def slice_theta(self) -> float:
        return self.origin[2]

    @property
    def is_pure_angular(self) -> bool:
        return (
            abs(self.direction[0]) < 1e-9
            and abs(self.direction[1]) < 1e-9
            and abs(self.origin[0]) < 1e-9
            and abs(self.origin[1]) < 1e-9
            and abs(self.origin[2]) < 1e-9
        )

    @property
    def planar_angle_deg(self) -> float | None:
        if not self.is_planar_slice:
            return None
        return math.degrees(math.atan2(self.direction[1], self.direction[0])) % 360.0

    def cmd_vel_at(self, magnitude: float) -> tuple[float, float, float]:
        return (
            float(self.origin[0] + magnitude * self.direction[0]),
            float(self.origin[1] + magnitude * self.direction[1]),
            float(self.origin[2] + magnitude * self.direction[2]),
        )


@dataclass(frozen=True)
class SweepConfig:
    """Parameters governing rollout duration, repetition, validity criteria, and search behavior."""

    eval_duration: float = 4.0
    warmup_duration: float = 1.5
    trials_per_point: int = 1
    base_seed: int = 0
    workers: int = 1
    clip_command: bool = False
    validity_criteria: ValidityCriteria = field(default_factory=ValidityCriteria)
    max_worker_rss_mb: float | None = DEFAULT_MAX_WORKER_RSS_MB

    def __post_init__(self) -> None:
        if self.eval_duration <= 0.0:
            raise ValueError(f"eval_duration must be > 0, got {self.eval_duration}.")
        if not (0.0 <= self.warmup_duration < self.eval_duration):
            raise ValueError(
                f"warmup_duration ({self.warmup_duration}) must satisfy 0 <= warmup < eval ({self.eval_duration})."
            )
        if self.trials_per_point < 1:
            raise ValueError(f"trials_per_point must be >= 1, got {self.trials_per_point}.")
        if self.workers < 1:
            raise ValueError(f"workers must be >= 1, got {self.workers}.")
        if self.max_worker_rss_mb is not None and self.max_worker_rss_mb <= 0.0:
            raise ValueError(f"max_worker_rss_mb must be > 0 or None, got {self.max_worker_rss_mb}.")


@dataclass(frozen=True)
class TrialSummary:
    """Aggregated outcome of one or more trials at a single magnitude along a ray."""

    magnitude: float
    cmd_vel: tuple[float, float, float]
    survived: bool
    survival_rate: float
    num_trials: int
    actual_vel: tuple[float, float, float] | None
    actual_vel_std: tuple[float, float, float] | None
    projected_actual_speed: float | None
    tracking_error: tuple[float, float, float] | None
    max_tilt_deg: float
    min_base_z: float
    mean_base_z: float
    fall_reasons: tuple[str, ...]
    min_time_to_fall: float | None


@dataclass(frozen=True)
class RayResult:
    """Complete measurement result along a single cmd_vel ray."""

    ray: RaySpec
    samples: tuple[TrialSummary, ...]
    max_stable_magnitude: float
    max_stable_cmd_vel: tuple[float, float, float]
    hit_max_bound: bool
    actual_vel_at_max_stable: tuple[float, float, float] | None
    projected_speed_at_max_stable: float | None
    peak_achieved_speed: float | None
    cmd_magnitude_at_peak_achieved: float | None
    cmd_vel_at_peak_achieved: tuple[float, float, float] | None
    actual_vel_at_peak_achieved: tuple[float, float, float] | None
    first_fall_magnitude: float | None
    first_fall_reason: str | None
    first_fall_time: float | None
    max_valid_magnitude: float = 0.0
    max_valid_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class BenchmarkResult:
    """Top-level result container across all swept rays."""

    policy_config: WalkPolicyConfig
    robot_xml_path: Path
    stance: StanceSpec
    settled_base_z: float
    settled_tilt_deg: float
    fall_criteria: FallCriteria
    noise_config: NoiseConfig
    sweep_config: SweepConfig
    rays: tuple[RayResult, ...]
    elapsed_wall_sec: float


def build_ray_preset(
    preset: PresetName = "axes",
    *,
    linear_max: float = 3.0,
    linear_step: float = 0.1,
    linear_tol: float = 0.02,
    angular_max: float = 5.0,
    angular_step: float = 0.25,
    angular_tol: float = 0.05,
    planar_angles: int = 16,
    theta_values: Sequence[float] | None = None,
) -> list[RaySpec]:
    """Construct standard sets of cmd_vel rays for systematic walk range measurement."""
    if planar_angles < 4:
        raise ValueError(f"planar_angles must be >= 4, got {planar_angles}.")

    def _cardinal_linear() -> list[RaySpec]:
        return [
            RaySpec("+vx", (1.0, 0.0, 0.0), linear_max, linear_step, linear_tol, "m/s"),
            RaySpec("-vx", (-1.0, 0.0, 0.0), linear_max, linear_step, linear_tol, "m/s"),
            RaySpec("+vy", (0.0, 1.0, 0.0), linear_max, linear_step, linear_tol, "m/s"),
            RaySpec("-vy", (0.0, -1.0, 0.0), linear_max, linear_step, linear_tol, "m/s"),
        ]

    def _cardinal_angular() -> list[RaySpec]:
        return [
            RaySpec("+vtheta", (0.0, 0.0, 1.0), angular_max, angular_step, angular_tol, "rad/s"),
            RaySpec("-vtheta", (0.0, 0.0, -1.0), angular_max, angular_step, angular_tol, "rad/s"),
        ]

    def _planar_rays(fixed_theta: float = 0.0) -> list[RaySpec]:
        cardinal_names = {0.0: "+vx", 90.0: "+vy", 180.0: "-vx", 270.0: "-vy"}
        prefix = "" if abs(fixed_theta) < 1e-9 else f"th={fixed_theta:+.2f}/"
        rays: list[RaySpec] = []
        for idx in range(planar_angles):
            angle_deg = (360.0 * idx) / planar_angles
            angle_rad = math.radians(angle_deg)
            base_name = next((lbl for deg, lbl in cardinal_names.items() if abs(angle_deg - deg) < 1e-6), None)
            if base_name is None:
                base_name = f"xy_{angle_deg:g}deg"
            rays.append(
                RaySpec(
                    name=f"{prefix}{base_name}",
                    direction=(math.cos(angle_rad), math.sin(angle_rad), 0.0),
                    max_bound=linear_max,
                    coarse_step=linear_step,
                    tolerance=linear_tol,
                    units="m/s",
                    origin=(0.0, 0.0, float(fixed_theta)),
                )
            )
        return rays

    def _turning_walk_rays() -> list[RaySpec]:
        # Combined translation + yaw rays using a 1:2 linear-to-angular ratio (typical walk scale).
        mixed_max = math.hypot(linear_max, angular_max) * 0.5
        mixed_step = math.hypot(linear_step, angular_step) * 0.5
        mixed_tol = math.hypot(linear_tol, angular_tol) * 0.5
        return [
            RaySpec("+vx+vtheta", (0.5, 0.0, 1.0), mixed_max, mixed_step, mixed_tol, "mixed"),
            RaySpec("+vx-vtheta", (0.5, 0.0, -1.0), mixed_max, mixed_step, mixed_tol, "mixed"),
            RaySpec("-vx+vtheta", (-0.5, 0.0, 1.0), mixed_max, mixed_step, mixed_tol, "mixed"),
            RaySpec("-vx-vtheta", (-0.5, 0.0, -1.0), mixed_max, mixed_step, mixed_tol, "mixed"),
        ]

    if preset == "axes":
        return _cardinal_linear() + _cardinal_angular()
    if preset == "planar":
        return _planar_rays(0.0) + _cardinal_angular()
    if preset == "planar_only":
        return _planar_rays(0.0)
    if preset == "turning_walk":
        return _turning_walk_rays()
    if preset == "all":
        return _planar_rays(0.0) + _cardinal_angular() + _turning_walk_rays()
    if preset == "envelope":
        thetas = list(DEFAULT_ENVELOPE_THETAS if theta_values is None else (float(t) for t in theta_values))
        if not thetas:
            raise ValueError("theta_values must be non-empty for preset 'envelope'.")
        # Deduplicate preserving sorted order; pure rotation rays come first so [theta_min, theta_max] are exact.
        unique_thetas = sorted({round(t, 6) for t in thetas})
        rays = _cardinal_angular()
        for theta_val in unique_thetas:
            rays.extend(_planar_rays(theta_val))
        return rays
    raise ValueError(f"Unknown ray preset '{preset}'.")


def parse_custom_ray(
    spec_str: str,
    *,
    linear_max: float = 3.0,
    linear_step: float = 0.1,
    linear_tol: float = 0.02,
    angular_max: float = 5.0,
    angular_step: float = 0.25,
    angular_tol: float = 0.05,
) -> RaySpec:
    """Parse a CLI ray specification of the form '[name:]dx,dy,dz'."""
    if ":" in spec_str:
        name, coords_str = spec_str.split(":", 1)
        name = name.strip()
    else:
        coords_str = spec_str
        name = ""

    parts = [p.strip() for p in coords_str.split(",")]
    if len(parts) != 3:
        raise ValueError(f"Custom ray '{spec_str}' must have 3 comma-separated components '[name:]dx,dy,dz'.")
    dx, dy, dz = (float(p) for p in parts)
    if not name:
        name = f"ray({dx:g},{dy:g},{dz:g})"

    if abs(dz) < 1e-9:
        return RaySpec(name, (dx, dy, 0.0), linear_max, linear_step, linear_tol, "m/s")
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return RaySpec(name, (0.0, 0.0, dz), angular_max, angular_step, angular_tol, "rad/s")
    mixed_max = math.hypot(linear_max, angular_max) * 0.5
    mixed_step = math.hypot(linear_step, angular_step) * 0.5
    mixed_tol = math.hypot(linear_tol, angular_tol) * 0.5
    return RaySpec(name, (dx, dy, dz), mixed_max, mixed_step, mixed_tol, "mixed")


def _aggregate_trials(
    magnitude: float,
    ray: RaySpec,
    rollouts: list[RolloutResult],
) -> TrialSummary:
    cmd_vel = ray.cmd_vel_at(magnitude)
    survived_runs = [r for r in rollouts if r.survived]
    failed_runs = [r for r in rollouts if not r.survived]
    survival_rate = len(survived_runs) / len(rollouts)
    all_survived = len(failed_runs) == 0

    vel_runs = [r for r in survived_runs if r.actual_vel is not None]
    actual_vel: tuple[float, float, float] | None = None
    actual_vel_std: tuple[float, float, float] | None = None
    projected_speed: float | None = None
    tracking_error: tuple[float, float, float] | None = None

    if vel_runs:
        vels = np.array([r.actual_vel for r in vel_runs], dtype=np.float64)
        mean_v = np.mean(vels, axis=0)
        actual_vel = (float(mean_v[0]), float(mean_v[1]), float(mean_v[2]))

        stds = np.array(
            [r.actual_vel_std for r in vel_runs if r.actual_vel_std is not None],
            dtype=np.float64,
        )
        mean_std = np.mean(stds, axis=0) if len(stds) else np.zeros(3)
        actual_vel_std = (float(mean_std[0]), float(mean_std[1]), float(mean_std[2]))

        projected_speed = float(np.dot(mean_v, np.asarray(ray.direction, dtype=np.float64)))
        tracking_error = (
            actual_vel[0] - cmd_vel[0],
            actual_vel[1] - cmd_vel[1],
            actual_vel[2] - cmd_vel[2],
        )

    fall_reasons = tuple(sorted({r.fall_reason for r in failed_runs if r.fall_reason is not None}))
    fall_times = [r.time_to_fall for r in failed_runs if r.time_to_fall is not None]
    min_ttf = min(fall_times) if fall_times else None

    return TrialSummary(
        magnitude=float(magnitude),
        cmd_vel=cmd_vel,
        survived=all_survived,
        survival_rate=float(survival_rate),
        num_trials=len(rollouts),
        actual_vel=actual_vel,
        actual_vel_std=actual_vel_std,
        projected_actual_speed=projected_speed,
        tracking_error=tracking_error,
        max_tilt_deg=float(max(r.max_tilt_deg for r in rollouts)),
        min_base_z=float(min(r.min_base_z for r in rollouts)),
        mean_base_z=float(np.mean([r.mean_base_z for r in rollouts])),
        fall_reasons=fall_reasons,
        min_time_to_fall=min_ttf,
    )


def _evaluate_magnitude(
    sim: WalkEvaluator,
    snapshot: SimulationSnapshot,
    ray: RaySpec,
    magnitude: float,
    sweep_cfg: SweepConfig,
) -> TrialSummary:
    cmd_vel = ray.cmd_vel_at(magnitude)
    rollouts = [
        sim.evaluate(
            snapshot=snapshot,
            cmd_vel=cmd_vel,
            eval_duration=sweep_cfg.eval_duration,
            warmup_duration=sweep_cfg.warmup_duration,
            seed=sweep_cfg.base_seed + trial_idx,
        )
        for trial_idx in range(sweep_cfg.trials_per_point)
    ]
    return _aggregate_trials(magnitude, ray, rollouts)


def _zero_summary_for_ray(zero_rollouts: list[RolloutResult], ray: RaySpec) -> TrialSummary:
    return _aggregate_trials(0.0, ray, zero_rollouts)


def _summary_is_valid(summary: TrialSummary, criteria: ValidityCriteria) -> bool:
    return criteria.is_valid(summary.cmd_vel, summary.actual_vel, summary.survival_rate)


def _compute_continuous_valid_magnitude(samples: tuple[TrialSummary, ...], criteria: ValidityCriteria) -> float:
    if not samples:
        return 0.0
    max_valid = 0.0
    for idx, sample in enumerate(samples):
        ok = _summary_is_valid(sample, criteria)
        if idx == 0 and abs(sample.magnitude) < 1e-9:
            if not ok:
                return 0.0
            max_valid = 0.0
        else:
            if not ok:
                break
            max_valid = sample.magnitude
    return max_valid


def sweep_ray(
    sim: WalkEvaluator,
    snapshot: SimulationSnapshot,
    ray: RaySpec,
    sweep_cfg: SweepConfig,
    zero_rollouts: list[RolloutResult] | None = None,
) -> RayResult:
    """Scan outward along a single ray until first fall, then binary-search stability & validity boundaries."""
    samples_by_mag: dict[float, TrialSummary] = {}
    validity = sweep_cfg.validity_criteria

    if zero_rollouts is not None:
        zero_summary = _zero_summary_for_ray(zero_rollouts, ray)
    else:
        zero_summary = _evaluate_magnitude(sim, snapshot, ray, 0.0, sweep_cfg)
    samples_by_mag[0.0] = zero_summary

    if not zero_summary.survived:
        return RayResult(
            ray=ray,
            samples=(zero_summary,),
            max_stable_magnitude=0.0,
            max_stable_cmd_vel=ray.cmd_vel_at(0.0),
            hit_max_bound=False,
            actual_vel_at_max_stable=None,
            projected_speed_at_max_stable=None,
            peak_achieved_speed=None,
            cmd_magnitude_at_peak_achieved=None,
            cmd_vel_at_peak_achieved=None,
            actual_vel_at_peak_achieved=None,
            first_fall_magnitude=0.0,
            first_fall_reason=zero_summary.fall_reasons[0] if zero_summary.fall_reasons else "unknown",
            first_fall_time=zero_summary.min_time_to_fall,
            max_valid_magnitude=0.0,
            max_valid_cmd_vel=ray.cmd_vel_at(0.0),
        )

    # Phase 1: Coarse outward scan to bracket the first failure (and populate the velocity curve).
    coarse_points: list[float] = []
    step_idx = 1
    while True:
        mag = round(step_idx * ray.coarse_step, 10)
        if mag >= ray.max_bound - 1e-9:
            coarse_points.append(float(ray.max_bound))
            break
        coarse_points.append(mag)
        step_idx += 1

    last_safe = 0.0
    first_fall_summary: TrialSummary | None = None
    for mag in coarse_points:
        summary = _evaluate_magnitude(sim, snapshot, ray, mag, sweep_cfg)
        samples_by_mag[mag] = summary
        if summary.survived:
            last_safe = mag
        else:
            first_fall_summary = summary
            break

    # Phase 2: Binary search between last_safe and first_fall_summary.magnitude.
    hit_max_bound = first_fall_summary is None
    if first_fall_summary is not None:
        low = last_safe
        high = first_fall_summary.magnitude
        while (high - low) > ray.tolerance + 1e-12:
            mid = round(0.5 * (low + high), 10)
            if mid in samples_by_mag:
                break
            mid_summary = _evaluate_magnitude(sim, snapshot, ray, mid, sweep_cfg)
            samples_by_mag[mid] = mid_summary
            if mid_summary.survived:
                low = mid
            else:
                high = mid
                first_fall_summary = mid_summary
        max_stable_mag = low
    else:
        max_stable_mag = last_safe

    # Phase 3: If tracking validity degrades before falling, binary-search the continuous validity boundary too.
    if _summary_is_valid(zero_summary, validity):
        sorted_mags = sorted(samples_by_mag)
        valid_low = 0.0
        invalid_high: float | None = None
        for mag in sorted_mags:
            if mag <= 0.0:
                continue
            if _summary_is_valid(samples_by_mag[mag], validity):
                valid_low = mag
            else:
                invalid_high = mag
                break
        if invalid_high is not None:
            v_lo = valid_low
            v_hi = invalid_high
            while (v_hi - v_lo) > ray.tolerance + 1e-12:
                mid = round(0.5 * (v_lo + v_hi), 10)
                if mid in samples_by_mag:
                    break
                mid_summary = _evaluate_magnitude(sim, snapshot, ray, mid, sweep_cfg)
                samples_by_mag[mid] = mid_summary
                if _summary_is_valid(mid_summary, validity):
                    v_lo = mid
                else:
                    v_hi = mid

    ordered_samples = tuple(samples_by_mag[k] for k in sorted(samples_by_mag))
    max_stable_sample = samples_by_mag[max_stable_mag]
    max_valid_mag = _compute_continuous_valid_magnitude(ordered_samples, validity)

    # Identify peak achieved velocity along the ray within the continuous stable range [0, max_stable_mag].
    stable_with_vel = [
        s
        for s in ordered_samples
        if s.survived and s.magnitude <= max_stable_mag + 1e-9 and s.projected_actual_speed is not None
    ]
    peak_sample: TrialSummary | None = (
        max(stable_with_vel, key=lambda s: float(s.projected_actual_speed or -math.inf)) if stable_with_vel else None
    )

    return RayResult(
        ray=ray,
        samples=ordered_samples,
        max_stable_magnitude=max_stable_mag,
        max_stable_cmd_vel=ray.cmd_vel_at(max_stable_mag),
        hit_max_bound=hit_max_bound,
        actual_vel_at_max_stable=max_stable_sample.actual_vel,
        projected_speed_at_max_stable=max_stable_sample.projected_actual_speed,
        peak_achieved_speed=None if peak_sample is None else peak_sample.projected_actual_speed,
        cmd_magnitude_at_peak_achieved=None if peak_sample is None else peak_sample.magnitude,
        cmd_vel_at_peak_achieved=None if peak_sample is None else peak_sample.cmd_vel,
        actual_vel_at_peak_achieved=None if peak_sample is None else peak_sample.actual_vel,
        first_fall_magnitude=None if first_fall_summary is None else first_fall_summary.magnitude,
        first_fall_reason=(
            None
            if first_fall_summary is None
            else (first_fall_summary.fall_reasons[0] if first_fall_summary.fall_reasons else "unknown")
        ),
        first_fall_time=None if first_fall_summary is None else first_fall_summary.min_time_to_fall,
        max_valid_magnitude=max_valid_mag,
        max_valid_cmd_vel=ray.cmd_vel_at(max_valid_mag),
    )


def _origin_cache_key(origin: tuple[float, float, float]) -> tuple[float, float, float]:
    return (round(origin[0], 6), round(origin[1], 6), round(origin[2], 6))


# Worker process state for multiprocessing over independent rays.
_WORKER_SIM: HeadlessWalkSim | None = None
_WORKER_SNAPSHOT: SimulationSnapshot | None = None
_WORKER_ORIGIN_ROLLOUTS: dict[tuple[float, float, float], list[RolloutResult]] | None = None
_WORKER_SWEEP_CFG: SweepConfig | None = None


def _init_worker(
    policy_config: WalkPolicyConfig,
    robot_xml_path: Path,
    fall_criteria: FallCriteria,
    noise_config: NoiseConfig,
    snapshot: SimulationSnapshot,
    origin_rollouts: dict[tuple[float, float, float], list[RolloutResult]],
    sweep_cfg: SweepConfig,
) -> None:
    global _WORKER_SIM, _WORKER_SNAPSHOT, _WORKER_ORIGIN_ROLLOUTS, _WORKER_SWEEP_CFG
    _WORKER_SIM = HeadlessWalkSim(
        policy_config=policy_config,
        robot_xml_path=robot_xml_path,
        fall_criteria=fall_criteria,
        noise_config=noise_config,
        intra_op_threads=1,
        clip_command=sweep_cfg.clip_command,
    )
    _WORKER_SNAPSHOT = snapshot
    _WORKER_ORIGIN_ROLLOUTS = origin_rollouts
    _WORKER_SWEEP_CFG = sweep_cfg


def _run_ray_in_worker(ray: RaySpec) -> RayResult:
    assert _WORKER_SIM is not None
    assert _WORKER_SNAPSHOT is not None
    assert _WORKER_ORIGIN_ROLLOUTS is not None
    assert _WORKER_SWEEP_CFG is not None
    return sweep_ray(
        sim=_WORKER_SIM,
        snapshot=_WORKER_SNAPSHOT,
        ray=ray,
        sweep_cfg=_WORKER_SWEEP_CFG,
        zero_rollouts=_WORKER_ORIGIN_ROLLOUTS.get(_origin_cache_key(ray.origin)),
    )


def run_walk_range_benchmark(
    policy_config: WalkPolicyConfig,
    rays: list[RaySpec],
    *,
    stance: StanceSpec | None = None,
    fall_criteria: FallCriteria | None = None,
    noise_config: NoiseConfig | None = None,
    sweep_config: SweepConfig | None = None,
    robot_xml_path: Path | None = None,
    output_dir: Path | None = None,
    progress_callback: Callable[[int, int, RayResult], None] | None = None,
) -> BenchmarkResult:
    """Prepare the starting stance once and measure walk range across all requested cmd_vel rays.

    When `output_dir` is provided, writes `status.json` on startup, validates against any existing
    status file (refusing conflicting parameters while allowing newly added rays), skips already
    completed rays, and atomically updates `status.json`, `results.json`, and CSVs after each ray.
    """
    import time

    if not rays:
        raise ValueError("At least one RaySpec must be provided.")

    t_start = time.perf_counter()
    stance_spec = stance or StanceSpec()
    fall_cfg = fall_criteria or FallCriteria()
    noise_cfg = noise_config or NoiseConfig()
    sweep_cfg = sweep_config or SweepConfig()
    resolved_robot_xml = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()

    store = None
    prior_elapsed = 0.0
    if output_dir is not None:
        from bitbots_rl_motion.evaluation.envelope import ENVELOPE_FILENAME
        from bitbots_rl_motion.evaluation.reporting import save_csvs, save_json, save_walk_envelope
        from bitbots_rl_motion.evaluation.state import WalkStatusStore, walk_base_parameters

        base_params = walk_base_parameters(
            policy_config=policy_config,
            robot_xml_path=resolved_robot_xml,
            stance=stance_spec,
            fall_criteria=fall_cfg,
            noise_config=noise_cfg,
            sweep_config=sweep_cfg,
        )
        store = WalkStatusStore(output_dir, base_params, rays)
        prior_elapsed = store.elapsed_wall_sec
        pending_rays = store.pending_rays
        total_rays = len(store.rays)
    else:
        pending_rays = list(rays)
        total_rays = len(rays)

    def _build_benchmark(
        ordered_rays: list[RayResult],
        settled_z: float,
        settled_tilt: float,
        elapsed_sec: float,
    ) -> BenchmarkResult:
        return BenchmarkResult(
            policy_config=policy_config,
            robot_xml_path=resolved_robot_xml,
            stance=stance_spec,
            settled_base_z=settled_z,
            settled_tilt_deg=settled_tilt,
            fall_criteria=fall_cfg,
            noise_config=noise_cfg,
            sweep_config=sweep_cfg,
            rays=tuple(ordered_rays),
            elapsed_wall_sec=elapsed_sec,
        )

    def _persist_incremental(settled_z: float, settled_tilt: float, elapsed_sec: float) -> None:
        if store is None or output_dir is None:
            return
        partial = _build_benchmark(store.ordered_completed_results, settled_z, settled_tilt, elapsed_sec)
        save_json(partial, store.output_dir / "results.json")
        save_csvs(partial, store.output_dir)

    if store is not None and not pending_rays:
        settled_z = 0.0 if store.settled_base_z is None else store.settled_base_z
        settled_tilt = 0.0 if store.settled_tilt_deg is None else store.settled_tilt_deg
        store.mark_completed(prior_elapsed)
        final_result = _build_benchmark(store.ordered_completed_results, settled_z, settled_tilt, prior_elapsed)
        save_json(final_result, store.output_dir / "results.json")
        save_csvs(final_result, store.output_dir)
        save_walk_envelope(final_result, store.output_dir / ENVELOPE_FILENAME)
        return final_result

    sim = HeadlessWalkSim(
        policy_config=policy_config,
        robot_xml_path=resolved_robot_xml,
        fall_criteria=fall_cfg,
        noise_config=noise_cfg,
        intra_op_threads=1,
        clip_command=sweep_cfg.clip_command,
    )
    snapshot = sim.prepare_stance(stance_spec)
    if store is not None:
        store.record_stance_summary(snapshot.settled_base_z, snapshot.settled_tilt_deg)

    # Evaluate each unique ray origin once and share across all rays anchored at that origin
    # (e.g. all 16 directional rays in a fixed-theta envelope slice share one (0, 0, theta) rollout).
    origin_rollouts: dict[tuple[float, float, float], list[RolloutResult]] = {}
    for ray in pending_rays:
        okey = _origin_cache_key(ray.origin)
        if okey not in origin_rollouts:
            origin_rollouts[okey] = [
                sim.evaluate(
                    snapshot=snapshot,
                    cmd_vel=ray.origin,
                    eval_duration=sweep_cfg.eval_duration,
                    warmup_duration=sweep_cfg.warmup_duration,
                    seed=sweep_cfg.base_seed + trial_idx,
                )
                for trial_idx in range(sweep_cfg.trials_per_point)
            ]

    results: list[RayResult] = []
    completed_count = total_rays - len(pending_rays)

    def _on_ray_done(res: RayResult) -> None:
        nonlocal completed_count
        completed_count += 1
        elapsed_now = prior_elapsed + (time.perf_counter() - t_start)
        if store is not None:
            store.record_ray_result(res, elapsed_now)
            _persist_incremental(snapshot.settled_base_z, snapshot.settled_tilt_deg, elapsed_now)
        else:
            results.append(res)
        if progress_callback is not None:
            progress_callback(completed_count, total_rays, res)

    use_watchdog_pool = (sweep_cfg.workers > 1 and len(pending_rays) > 1) or (
        sweep_cfg.max_worker_rss_mb is not None and len(pending_rays) > 20
    )
    if not use_watchdog_pool:
        for ray in pending_rays:
            res = sweep_ray(
                sim,
                snapshot,
                ray,
                sweep_cfg,
                zero_rollouts=origin_rollouts[_origin_cache_key(ray.origin)],
            )
            _on_ray_done(res)
    else:
        robot_xml_for_workers = sim.robot_xml_path
        del sim
        run_tasks_with_memory_watchdog(
            pending_rays,
            _run_ray_in_worker,
            initializer=_init_worker,
            initargs=(
                policy_config,
                robot_xml_for_workers,
                fall_cfg,
                noise_cfg,
                snapshot,
                origin_rollouts,
                sweep_cfg,
            ),
            max_workers=sweep_cfg.workers,
            max_worker_rss_mb=sweep_cfg.max_worker_rss_mb,
            on_result=_on_ray_done,
        )

    elapsed_total = prior_elapsed + (time.perf_counter() - t_start)
    if store is not None:
        store.mark_completed(elapsed_total)
        final_result = _build_benchmark(
            store.ordered_completed_results,
            snapshot.settled_base_z,
            snapshot.settled_tilt_deg,
            elapsed_total,
        )
        save_json(final_result, store.output_dir / "results.json")
        save_csvs(final_result, store.output_dir)
        save_walk_envelope(final_result, store.output_dir / ENVELOPE_FILENAME)
        return final_result

    return _build_benchmark(results, snapshot.settled_base_z, snapshot.settled_tilt_deg, elapsed_total)
