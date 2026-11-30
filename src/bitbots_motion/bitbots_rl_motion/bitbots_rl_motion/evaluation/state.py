"""Atomic file persistence and resumable status-file management for walk and kick evaluations."""

from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import subprocess
import tempfile
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Literal, cast

from bitbots_rl_motion.evaluation.kick_policy import KickPolicyConfig
from bitbots_rl_motion.evaluation.kick_sweep import (
    KickScenario,
    KickScenarioSummary,
    KickSweepConfig,
)
from bitbots_rl_motion.evaluation.kick_vision_simulator import (
    HeadModeName,
    VisionStackConfig,
    resolve_default_extrinsic_config_path,
    resolve_default_ipm_config_path,
    resolve_default_odometry_config_path,
    resolve_default_vision_config_path,
    resolve_kid_field_xml_path,
)
from bitbots_rl_motion.evaluation.kick_vision_sweep import VisionKickScenarioSummary
from bitbots_rl_motion.evaluation.policy import WalkPolicyConfig
from bitbots_rl_motion.evaluation.simulator import FallCriteria, NoiseConfig, StanceSpec
from bitbots_rl_motion.evaluation.sweep import (
    RayResult,
    RaySpec,
    RayUnits,
    SweepConfig,
    TrialSummary,
)

STATUS_FILENAME = "status.json"
STATUS_SCHEMA_VERSION = 1
EvaluationKind = Literal["walk", "kick", "kick_vision"]


class ConflictingStatusError(ValueError):
    """Raised when targeting an output directory whose status.json conflicts with the requested run."""


class CorruptStatusError(RuntimeError):
    """Raised when an existing status.json cannot be parsed or fails schema validation."""


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def file_sha256(path: Path) -> str:
    """Compute SHA-256 hex digest of a file."""
    hasher = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


@contextmanager
def atomic_temp_path(target_path: Path) -> Iterator[Path]:
    """Yield a sibling temporary path and atomically fsync + replace `target_path` on clean exit.

    Prefer this context manager over closure-based callbacks so runtime type-checkers (e.g. beartype)
    do not retain per-call closure objects across repeated writes.
    """
    target_path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(
        prefix=f".{target_path.name}.",
        suffix=".tmp",
        dir=str(target_path.parent),
    )
    os.close(fd)
    tmp_path = Path(tmp_name)
    try:
        yield tmp_path
        with open(tmp_path, "rb") as f:
            os.fsync(f.fileno())
        os.replace(tmp_path, target_path)
    except BaseException:
        if tmp_path.exists():
            try:
                tmp_path.unlink()
            except OSError:
                pass
        raise


def atomic_write_via_temp(target_path: Path, writer: Callable[[Path], None]) -> Path:
    """Atomically replace `target_path` by writing to a sibling temporary file, fsyncing, and renaming."""
    with atomic_temp_path(target_path) as tmp_path:
        writer(tmp_path)
    return target_path


def atomic_write_text(target_path: Path, text: str) -> Path:
    """Atomically write UTF-8 text to `target_path`."""
    with atomic_temp_path(target_path) as tmp_path:
        with open(tmp_path, "w", encoding="utf-8") as f:
            f.write(text)
            f.flush()
    return target_path


def atomic_write_json(target_path: Path, payload: Any) -> Path:
    """Atomically stream formatted JSON directly to `target_path` without buffering a giant string."""
    with atomic_temp_path(target_path) as tmp_path:
        with open(tmp_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)
            f.write("\n")
            f.flush()
    return target_path


def send_desktop_notification(
    title: str,
    body: str,
    urgency: Literal["low", "normal", "critical"] = "normal",
) -> bool:
    """Send a desktop notification via `notify-send`. Returns True on success, False if unavailable."""
    exe = shutil.which("notify-send")
    if exe is None:
        return False
    try:
        proc = subprocess.run(
            [exe, "-u", urgency, title, body],
            check=False,
            capture_output=True,
            timeout=5.0,
        )
        return proc.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def load_status_file(output_dir: Path) -> dict[str, Any]:
    """Load and validate an existing status.json file from `output_dir`."""
    status_path = output_dir / STATUS_FILENAME
    if not status_path.is_file():
        raise FileNotFoundError(f"Status file not found: {status_path}")
    try:
        raw = json.loads(status_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise CorruptStatusError(f"Existing status file {status_path} is unreadable or corrupt: {exc}") from exc

    if not isinstance(raw, dict):
        raise CorruptStatusError(f"Status file {status_path} must contain a JSON object.")

    version = raw.get("schema_version")
    if version != STATUS_SCHEMA_VERSION:
        raise CorruptStatusError(
            f"Status file {status_path} has unsupported schema_version {version!r} (expected {STATUS_SCHEMA_VERSION})."
        )

    for required_key in ("kind", "state", "base_parameters", "requested_scenarios", "completed"):
        if required_key not in raw:
            raise CorruptStatusError(f"Status file {status_path} is missing required field '{required_key}'.")

    if raw["kind"] not in ("walk", "kick", "kick_vision"):
        raise CorruptStatusError(f"Status file {status_path} has unknown kind {raw['kind']!r}.")
    if not isinstance(raw["base_parameters"], dict):
        raise CorruptStatusError(f"Status file {status_path} field 'base_parameters' must be an object.")
    if not isinstance(raw["requested_scenarios"], list):
        raise CorruptStatusError(f"Status file {status_path} field 'requested_scenarios' must be a list.")
    if not isinstance(raw["completed"], dict):
        raise CorruptStatusError(f"Status file {status_path} field 'completed' must be an object.")
    return raw


def _values_equal(a: Any, b: Any, tol: float = 1e-9) -> bool:
    if isinstance(a, bool) or isinstance(b, bool):
        return type(a) is type(b) and a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(float(a), float(b), rel_tol=tol, abs_tol=tol)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_values_equal(x, y, tol) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return set(a.keys()) == set(b.keys()) and all(_values_equal(a[k], b[k], tol) for k in a)
    return bool(a == b)


def diff_base_parameters(existing: dict[str, Any], requested: dict[str, Any], prefix: str = "") -> list[str]:
    """Return human-readable descriptions of every mismatch between two base_parameters dicts."""
    diffs: list[str] = []
    all_keys = sorted(set(existing.keys()) | set(requested.keys()))
    for key in all_keys:
        field_name = f"{prefix}.{key}" if prefix else key
        if key not in existing:
            diffs.append(f"{field_name}: missing in existing status, requested={requested[key]!r}")
        elif key not in requested:
            diffs.append(f"{field_name}: existing={existing[key]!r}, missing in requested parameters")
        else:
            ev, rv = existing[key], requested[key]
            if isinstance(ev, dict) and isinstance(rv, dict):
                diffs.extend(diff_base_parameters(ev, rv, prefix=field_name))
            elif not _values_equal(ev, rv):
                diffs.append(f"{field_name}: existing={ev!r} vs requested={rv!r}")
    return diffs


def _stance_to_dict(stance: StanceSpec) -> dict[str, Any]:
    return {
        "name": stance.name,
        "settle_duration": float(stance.settle_duration),
        "settle_cmd_vel": [float(v) for v in stance.settle_cmd_vel],
        "settle_stop_signal": bool(stance.settle_stop_signal),
        "hold_duration": float(stance.hold_duration),
        "joint_positions_rad": (
            None
            if stance.joint_positions_rad is None
            else {k: float(v) for k, v in sorted(stance.joint_positions_rad.items())}
        ),
    }


def stance_from_dict(data: dict[str, Any]) -> StanceSpec:
    cmd = data["settle_cmd_vel"]
    jpos = data.get("joint_positions_rad")
    return StanceSpec(
        name=str(data["name"]),
        settle_duration=float(data["settle_duration"]),
        settle_cmd_vel=(float(cmd[0]), float(cmd[1]), float(cmd[2])),
        settle_stop_signal=bool(data.get("settle_stop_signal", False)),
        hold_duration=float(data.get("hold_duration", 0.0)),
        joint_positions_rad=None if jpos is None else {str(k): float(v) for k, v in jpos.items()},
    )


def _fall_criteria_to_dict(fc: FallCriteria) -> dict[str, Any]:
    return {
        "max_tilt_deg": float(fc.max_tilt_deg),
        "min_base_height": float(fc.min_base_height),
        "detect_non_foot_contact": bool(fc.detect_non_foot_contact),
    }


def fall_criteria_from_dict(data: dict[str, Any]) -> FallCriteria:
    return FallCriteria(
        max_tilt_deg=float(data["max_tilt_deg"]),
        min_base_height=float(data["min_base_height"]),
        detect_non_foot_contact=bool(data["detect_non_foot_contact"]),
    )


def _noise_config_to_dict(nc: NoiseConfig) -> dict[str, Any]:
    return {
        "gyro_gaussian_stddev": float(nc.gyro_gaussian_stddev),
        "orientation_gaussian_stddev": float(nc.orientation_gaussian_stddev),
        "seed": int(nc.seed),
    }


def noise_config_from_dict(data: dict[str, Any]) -> NoiseConfig:
    return NoiseConfig(
        gyro_gaussian_stddev=float(data["gyro_gaussian_stddev"]),
        orientation_gaussian_stddev=float(data["orientation_gaussian_stddev"]),
        seed=int(data["seed"]),
    )


# ---------------------------------------------------------------------------
# Walk serialization & resumable status store
# ---------------------------------------------------------------------------


def walk_base_parameters(
    policy_config: WalkPolicyConfig,
    robot_xml_path: Path,
    stance: StanceSpec,
    fall_criteria: FallCriteria,
    noise_config: NoiseConfig,
    sweep_config: SweepConfig,
) -> dict[str, Any]:
    """Build the canonical base_parameters dictionary for a walk evaluation run."""
    return {
        "policy_type": policy_config.policy_type,
        "config_path": str(policy_config.config_path.resolve()),
        "model_path": str(policy_config.model_path.resolve()),
        "model_sha256": file_sha256(policy_config.model_path),
        "robot_xml_path": str(robot_xml_path.resolve()),
        "stance": _stance_to_dict(stance),
        "fall_criteria": _fall_criteria_to_dict(fall_criteria),
        "noise_config": _noise_config_to_dict(noise_config),
        "eval_duration": float(sweep_config.eval_duration),
        "warmup_duration": float(sweep_config.warmup_duration),
        "trials_per_point": int(sweep_config.trials_per_point),
        "base_seed": int(sweep_config.base_seed),
        "clip_command": bool(sweep_config.clip_command),
        "validity_criteria": sweep_config.validity_criteria.to_dict(),
    }


def ray_direction_key(ray: RaySpec) -> str:
    """Canonical (origin, direction) key for detecting conflicting search specs on the same ray geometry."""
    ox, oy, oz = ray.origin
    dx, dy, dz = ray.direction
    return (
        f"o={round(ox, 6):.6f},{round(oy, 6):.6f},{round(oz, 6):.6f}|"
        f"d={round(dx, 6):.6f},{round(dy, 6):.6f},{round(dz, 6):.6f}"
    )


def ray_canonical_key(ray: RaySpec) -> str:
    """Canonical key uniquely identifying a RaySpec including its origin, direction, bounds, and resolution."""
    return (
        f"{ray_direction_key(ray)}|max={round(ray.max_bound, 6):.6f}"
        f"|step={round(ray.coarse_step, 6):.6f}|tol={round(ray.tolerance, 6):.6f}|u={ray.units}"
    )


def ray_spec_to_dict(ray: RaySpec) -> dict[str, Any]:
    return {
        "name": ray.name,
        "origin": [float(v) for v in ray.origin],
        "direction": [float(v) for v in ray.direction],
        "max_bound": float(ray.max_bound),
        "coarse_step": float(ray.coarse_step),
        "tolerance": float(ray.tolerance),
        "units": ray.units,
    }


def ray_spec_from_dict(data: dict[str, Any]) -> RaySpec:
    d = data["direction"]
    o = data.get("origin", [0.0, 0.0, 0.0])
    return RaySpec(
        name=str(data["name"]),
        direction=(float(d[0]), float(d[1]), float(d[2])),
        max_bound=float(data["max_bound"]),
        coarse_step=float(data["coarse_step"]),
        tolerance=float(data["tolerance"]),
        units=cast(RayUnits, str(data["units"])),
        origin=(float(o[0]), float(o[1]), float(o[2])),
    )


def _opt_vec3_from_json(val: Any) -> tuple[float, float, float] | None:
    if val is None:
        return None
    return (float(val[0]), float(val[1]), float(val[2]))


def trial_summary_to_dict(s: TrialSummary) -> dict[str, Any]:
    return {
        "magnitude": float(s.magnitude),
        "cmd_vel": [float(v) for v in s.cmd_vel],
        "survived": bool(s.survived),
        "survival_rate": float(s.survival_rate),
        "num_trials": int(s.num_trials),
        "actual_vel": None if s.actual_vel is None else [float(v) for v in s.actual_vel],
        "actual_vel_std": None if s.actual_vel_std is None else [float(v) for v in s.actual_vel_std],
        "projected_actual_speed": None if s.projected_actual_speed is None else float(s.projected_actual_speed),
        "tracking_error": None if s.tracking_error is None else [float(v) for v in s.tracking_error],
        "max_tilt_deg": float(s.max_tilt_deg),
        "min_base_z": float(s.min_base_z),
        "mean_base_z": float(s.mean_base_z),
        "fall_reasons": list(s.fall_reasons),
        "min_time_to_fall": None if s.min_time_to_fall is None else float(s.min_time_to_fall),
    }


def trial_summary_from_dict(data: dict[str, Any]) -> TrialSummary:
    cmd = data["cmd_vel"]
    return TrialSummary(
        magnitude=float(data["magnitude"]),
        cmd_vel=(float(cmd[0]), float(cmd[1]), float(cmd[2])),
        survived=bool(data["survived"]),
        survival_rate=float(data["survival_rate"]),
        num_trials=int(data["num_trials"]),
        actual_vel=_opt_vec3_from_json(data.get("actual_vel")),
        actual_vel_std=_opt_vec3_from_json(data.get("actual_vel_std")),
        projected_actual_speed=(
            None if data.get("projected_actual_speed") is None else float(data["projected_actual_speed"])
        ),
        tracking_error=_opt_vec3_from_json(data.get("tracking_error")),
        max_tilt_deg=float(data["max_tilt_deg"]),
        min_base_z=float(data["min_base_z"]),
        mean_base_z=float(data["mean_base_z"]),
        fall_reasons=tuple(str(r) for r in data.get("fall_reasons", [])),
        min_time_to_fall=None if data.get("min_time_to_fall") is None else float(data["min_time_to_fall"]),
    )


def ray_result_to_dict(r: RayResult) -> dict[str, Any]:
    return {
        "ray": ray_spec_to_dict(r.ray),
        "samples": [trial_summary_to_dict(s) for s in r.samples],
        "max_stable_magnitude": float(r.max_stable_magnitude),
        "max_stable_cmd_vel": [float(v) for v in r.max_stable_cmd_vel],
        "hit_max_bound": bool(r.hit_max_bound),
        "actual_vel_at_max_stable": (
            None if r.actual_vel_at_max_stable is None else [float(v) for v in r.actual_vel_at_max_stable]
        ),
        "projected_speed_at_max_stable": (
            None if r.projected_speed_at_max_stable is None else float(r.projected_speed_at_max_stable)
        ),
        "peak_achieved_speed": None if r.peak_achieved_speed is None else float(r.peak_achieved_speed),
        "cmd_magnitude_at_peak_achieved": (
            None if r.cmd_magnitude_at_peak_achieved is None else float(r.cmd_magnitude_at_peak_achieved)
        ),
        "cmd_vel_at_peak_achieved": (
            None if r.cmd_vel_at_peak_achieved is None else [float(v) for v in r.cmd_vel_at_peak_achieved]
        ),
        "actual_vel_at_peak_achieved": (
            None if r.actual_vel_at_peak_achieved is None else [float(v) for v in r.actual_vel_at_peak_achieved]
        ),
        "first_fall_magnitude": None if r.first_fall_magnitude is None else float(r.first_fall_magnitude),
        "first_fall_reason": r.first_fall_reason,
        "first_fall_time": None if r.first_fall_time is None else float(r.first_fall_time),
        "max_valid_magnitude": float(r.max_valid_magnitude),
        "max_valid_cmd_vel": [float(v) for v in r.max_valid_cmd_vel],
    }


def ray_result_from_dict(data: dict[str, Any]) -> RayResult:
    max_cmd = data["max_stable_cmd_vel"]
    ray_spec = ray_spec_from_dict(data["ray"])
    max_valid_mag = float(data.get("max_valid_magnitude", 0.0))
    raw_valid_cmd = data.get("max_valid_cmd_vel")
    max_valid_cmd = (
        ray_spec.cmd_vel_at(max_valid_mag)
        if raw_valid_cmd is None
        else (float(raw_valid_cmd[0]), float(raw_valid_cmd[1]), float(raw_valid_cmd[2]))
    )
    return RayResult(
        ray=ray_spec,
        samples=tuple(trial_summary_from_dict(s) for s in data["samples"]),
        max_stable_magnitude=float(data["max_stable_magnitude"]),
        max_stable_cmd_vel=(float(max_cmd[0]), float(max_cmd[1]), float(max_cmd[2])),
        hit_max_bound=bool(data["hit_max_bound"]),
        actual_vel_at_max_stable=_opt_vec3_from_json(data.get("actual_vel_at_max_stable")),
        projected_speed_at_max_stable=(
            None if data.get("projected_speed_at_max_stable") is None else float(data["projected_speed_at_max_stable"])
        ),
        peak_achieved_speed=None if data.get("peak_achieved_speed") is None else float(data["peak_achieved_speed"]),
        cmd_magnitude_at_peak_achieved=(
            None
            if data.get("cmd_magnitude_at_peak_achieved") is None
            else float(data["cmd_magnitude_at_peak_achieved"])
        ),
        cmd_vel_at_peak_achieved=_opt_vec3_from_json(data.get("cmd_vel_at_peak_achieved")),
        actual_vel_at_peak_achieved=_opt_vec3_from_json(data.get("actual_vel_at_peak_achieved")),
        first_fall_magnitude=None if data.get("first_fall_magnitude") is None else float(data["first_fall_magnitude"]),
        first_fall_reason=data.get("first_fall_reason"),
        first_fall_time=None if data.get("first_fall_time") is None else float(data["first_fall_time"]),
        max_valid_magnitude=max_valid_mag,
        max_valid_cmd_vel=max_valid_cmd,
    )


class WalkStatusStore:
    """Manages atomic status.json lifecycle, compatibility checks, and incremental updates for walk runs."""

    def __init__(
        self,
        output_dir: Path,
        base_parameters: dict[str, Any],
        requested_rays: list[RaySpec],
    ) -> None:
        self.output_dir = output_dir.expanduser().resolve()
        self.status_path = self.output_dir / STATUS_FILENAME
        self.base_parameters = base_parameters
        self.created_at = _utc_now_iso()
        self.settled_base_z: float | None = None
        self.settled_tilt_deg: float | None = None
        self.elapsed_wall_sec: float = 0.0

        self.rays: list[RaySpec] = []
        self.completed: dict[str, RayResult] = {}

        if self.status_path.is_file():
            existing = load_status_file(self.output_dir)
            if existing["kind"] != "walk":
                raise ConflictingStatusError(
                    f"Target folder {self.output_dir} contains a '{existing['kind']}' status.json; "
                    f"refusing to target it with a 'walk' evaluation."
                )
            diffs = diff_base_parameters(existing["base_parameters"], base_parameters)
            if diffs:
                details = "\n  - ".join(diffs)
                raise ConflictingStatusError(
                    f"Target folder {self.output_dir} has a conflicting status.json:\n  - {details}"
                )
            self.created_at = str(existing.get("created_at", self.created_at))
            self.elapsed_wall_sec = float(existing.get("elapsed_wall_sec", 0.0))
            snap_info = existing.get("stance_snapshot_summary")
            if isinstance(snap_info, dict):
                if snap_info.get("settled_base_z") is not None:
                    self.settled_base_z = float(snap_info["settled_base_z"])
                if snap_info.get("settled_tilt_deg") is not None:
                    self.settled_tilt_deg = float(snap_info["settled_tilt_deg"])

            for raw_ray in existing["requested_scenarios"]:
                self.rays.append(ray_spec_from_dict(raw_ray))
            for key, raw_res in existing["completed"].items():
                self.completed[str(key)] = ray_result_from_dict(raw_res)

        self._merge_rays(requested_rays)
        self.write(state="running")

    def _merge_rays(self, incoming: list[RaySpec]) -> None:
        by_canonical = {ray_canonical_key(r): r for r in self.rays}
        by_dir = {ray_direction_key(r): r for r in self.rays}
        by_name = {r.name: r for r in self.rays}

        for ray in incoming:
            ckey = ray_canonical_key(ray)
            if ckey in by_canonical:
                continue
            dkey = ray_direction_key(ray)
            if dkey in by_dir:
                prev = by_dir[dkey]
                raise ConflictingStatusError(
                    f"Ray '{ray.name}' (direction {ray.direction}) conflicts with existing ray '{prev.name}' "
                    f"in {self.status_path}: existing=(max={prev.max_bound}, step={prev.coarse_step}, "
                    f"tol={prev.tolerance}) vs requested=(max={ray.max_bound}, step={ray.coarse_step}, "
                    f"tol={ray.tolerance})."
                )
            if ray.name in by_name:
                prev = by_name[ray.name]
                raise ConflictingStatusError(
                    f"Ray name '{ray.name}' already exists with direction {prev.direction} "
                    f"(requested direction {ray.direction}) in {self.status_path}."
                )
            self.rays.append(ray)
            by_canonical[ckey] = ray
            by_dir[dkey] = ray
            by_name[ray.name] = ray

    @property
    def pending_rays(self) -> list[RaySpec]:
        return [r for r in self.rays if ray_canonical_key(r) not in self.completed]

    @property
    def ordered_completed_results(self) -> list[RayResult]:
        return [self.completed[ray_canonical_key(r)] for r in self.rays if ray_canonical_key(r) in self.completed]

    def record_stance_summary(self, settled_base_z: float, settled_tilt_deg: float) -> None:
        self.settled_base_z = float(settled_base_z)
        self.settled_tilt_deg = float(settled_tilt_deg)
        self.write(state="running")

    def record_ray_result(self, result: RayResult, elapsed_wall_sec: float) -> None:
        self.completed[ray_canonical_key(result.ray)] = result
        self.elapsed_wall_sec = float(elapsed_wall_sec)
        self.write(state="running")

    def mark_completed(self, elapsed_wall_sec: float) -> None:
        self.elapsed_wall_sec = float(elapsed_wall_sec)
        self.write(state="completed")

    def write(self, *, state: Literal["running", "completed"]) -> Path:
        payload: dict[str, Any] = {
            "schema_version": STATUS_SCHEMA_VERSION,
            "kind": "walk",
            "state": state,
            "created_at": self.created_at,
            "updated_at": _utc_now_iso(),
            "base_parameters": self.base_parameters,
            "stance_snapshot_summary": {
                "settled_base_z": self.settled_base_z,
                "settled_tilt_deg": self.settled_tilt_deg,
            },
            "requested_scenarios": [ray_spec_to_dict(r) for r in self.rays],
            "completed_count": len(self.completed),
            "total_count": len(self.rays),
            "elapsed_wall_sec": self.elapsed_wall_sec,
            "completed": {k: ray_result_to_dict(v) for k, v in self.completed.items()},
        }
        return atomic_write_json(self.status_path, payload)


# ---------------------------------------------------------------------------
# Kick serialization & resumable status store
# ---------------------------------------------------------------------------


def kick_base_parameters(
    kick_config: KickPolicyConfig,
    robot_xml_path: Path,
    stance: StanceSpec,
    settle_walk_config: WalkPolicyConfig | None,
    fall_criteria: FallCriteria,
    noise_config: NoiseConfig,
    sweep_config: KickSweepConfig,
) -> dict[str, Any]:
    """Build the canonical base_parameters dictionary for a kick evaluation run."""
    return {
        "policy_type": kick_config.policy_type,
        "config_path": str(kick_config.config_path.resolve()),
        "model_path": str(kick_config.model_path.resolve()),
        "model_sha256": file_sha256(kick_config.model_path),
        "robot_xml_path": str(robot_xml_path.resolve()),
        "stance": _stance_to_dict(stance),
        "settle_walk_config_path": (
            None if settle_walk_config is None else str(settle_walk_config.config_path.resolve())
        ),
        "settle_walk_model_path": (
            None if settle_walk_config is None else str(settle_walk_config.model_path.resolve())
        ),
        "settle_walk_model_sha256": (
            None if settle_walk_config is None else file_sha256(settle_walk_config.model_path)
        ),
        "fall_criteria": _fall_criteria_to_dict(fall_criteria),
        "noise_config": _noise_config_to_dict(noise_config),
        "max_duration": float(sweep_config.max_duration),
        "post_kick_duration": float(sweep_config.post_kick_duration),
        "kick_speed_threshold": float(sweep_config.kick_speed_threshold),
        "trials_per_scenario": int(sweep_config.trials_per_scenario),
        "base_seed": int(sweep_config.base_seed),
    }


def kick_physics_key(ball_pos_rel: tuple[float, float], kick_angle_deg: float, kick_strength: float) -> str:
    """Canonical physics key for a kick scenario (independent of reporting group)."""
    return (
        f"bx={round(ball_pos_rel[0], 6):.6f}|by={round(ball_pos_rel[1], 6):.6f}"
        f"|ang={round(kick_angle_deg, 6):.6f}|str={round(kick_strength, 6):.6f}"
    )


def kick_scenario_key(scenario: KickScenario) -> str:
    """Canonical key including reporting group so requested_scenarios deduplicates per group."""
    return (
        f"g={scenario.group}|{kick_physics_key(scenario.ball_pos_rel, scenario.kick_angle_deg, scenario.kick_strength)}"
    )


def kick_scenario_to_dict(sc: KickScenario) -> dict[str, Any]:
    return {
        "group": sc.group,
        "ball_pos_rel": [float(sc.ball_pos_rel[0]), float(sc.ball_pos_rel[1])],
        "kick_angle_deg": float(sc.kick_angle_deg),
        "kick_strength": float(sc.kick_strength),
    }


def kick_scenario_from_dict(data: dict[str, Any]) -> KickScenario:
    bp = data["ball_pos_rel"]
    return KickScenario(
        group=str(data["group"]),
        ball_pos_rel=(float(bp[0]), float(bp[1])),
        kick_angle_deg=float(data["kick_angle_deg"]),
        kick_strength=float(data["kick_strength"]),
    )


def kick_summary_to_dict(s: KickScenarioSummary) -> dict[str, Any]:
    return {
        "scenario": kick_scenario_to_dict(s.scenario),
        "num_trials": int(s.num_trials),
        "survived": bool(s.survived),
        "survival_rate": float(s.survival_rate),
        "contact_rate": float(s.contact_rate),
        "kick_succeeded": bool(s.kick_succeeded),
        "kick_success_rate": float(s.kick_success_rate),
        "mean_time_to_contact": None if s.mean_time_to_contact is None else float(s.mean_time_to_contact),
        "mean_peak_ball_speed": float(s.mean_peak_ball_speed),
        "std_peak_ball_speed": float(s.std_peak_ball_speed),
        "mean_peak_ball_speed_3d": float(s.mean_peak_ball_speed_3d),
        "mean_speed_error": None if s.mean_speed_error is None else float(s.mean_speed_error),
        "mean_launch_angle_deg": None if s.mean_launch_angle_deg is None else float(s.mean_launch_angle_deg),
        "mean_angle_error_deg": None if s.mean_angle_error_deg is None else float(s.mean_angle_error_deg),
        "mean_abs_angle_error_deg": (None if s.mean_abs_angle_error_deg is None else float(s.mean_abs_angle_error_deg)),
        "mean_ball_displacement": float(s.mean_ball_displacement),
        "mean_max_ball_height": float(s.mean_max_ball_height),
        "max_tilt_deg": float(s.max_tilt_deg),
        "min_base_z": float(s.min_base_z),
        "fall_reasons": list(s.fall_reasons),
        "min_time_to_fall": None if s.min_time_to_fall is None else float(s.min_time_to_fall),
        "mean_ball_rest_pos_rel": (
            None if s.mean_ball_rest_pos_rel is None else [float(v) for v in s.mean_ball_rest_pos_rel]
        ),
        "std_ball_rest_pos_m": float(s.std_ball_rest_pos_m),
        "mean_ball_rest_displacement": float(s.mean_ball_rest_displacement),
        "std_ball_rest_displacement": float(s.std_ball_rest_displacement),
    }


def kick_summary_from_dict(data: dict[str, Any]) -> KickScenarioSummary:
    raw_rest = data.get("mean_ball_rest_pos_rel")
    return KickScenarioSummary(
        scenario=kick_scenario_from_dict(data["scenario"]),
        num_trials=int(data["num_trials"]),
        survived=bool(data["survived"]),
        survival_rate=float(data["survival_rate"]),
        contact_rate=float(data["contact_rate"]),
        kick_succeeded=bool(data["kick_succeeded"]),
        kick_success_rate=float(data["kick_success_rate"]),
        mean_time_to_contact=None if data.get("mean_time_to_contact") is None else float(data["mean_time_to_contact"]),
        mean_peak_ball_speed=float(data["mean_peak_ball_speed"]),
        std_peak_ball_speed=float(data["std_peak_ball_speed"]),
        mean_peak_ball_speed_3d=float(data["mean_peak_ball_speed_3d"]),
        mean_speed_error=None if data.get("mean_speed_error") is None else float(data["mean_speed_error"]),
        mean_launch_angle_deg=(
            None if data.get("mean_launch_angle_deg") is None else float(data["mean_launch_angle_deg"])
        ),
        mean_angle_error_deg=(
            None if data.get("mean_angle_error_deg") is None else float(data["mean_angle_error_deg"])
        ),
        mean_abs_angle_error_deg=(
            None if data.get("mean_abs_angle_error_deg") is None else float(data["mean_abs_angle_error_deg"])
        ),
        mean_ball_displacement=float(data["mean_ball_displacement"]),
        mean_max_ball_height=float(data["mean_max_ball_height"]),
        max_tilt_deg=float(data["max_tilt_deg"]),
        min_base_z=float(data["min_base_z"]),
        fall_reasons=tuple(str(r) for r in data.get("fall_reasons", [])),
        min_time_to_fall=None if data.get("min_time_to_fall") is None else float(data["min_time_to_fall"]),
        mean_ball_rest_pos_rel=None if raw_rest is None else (float(raw_rest[0]), float(raw_rest[1])),
        std_ball_rest_pos_m=float(data.get("std_ball_rest_pos_m", 0.0)),
        mean_ball_rest_displacement=float(data.get("mean_ball_rest_displacement", data["mean_ball_displacement"])),
        std_ball_rest_displacement=float(data.get("std_ball_rest_displacement", 0.0)),
    )


def _rebind_kick_summary(summary: KickScenarioSummary, scenario: KickScenario) -> KickScenarioSummary:
    """Return a copy of `summary` associated with `scenario` (same physics, possibly different reporting group)."""
    if summary.scenario == scenario:
        return summary
    return KickScenarioSummary(
        scenario=scenario,
        num_trials=summary.num_trials,
        survived=summary.survived,
        survival_rate=summary.survival_rate,
        contact_rate=summary.contact_rate,
        kick_succeeded=summary.kick_succeeded,
        kick_success_rate=summary.kick_success_rate,
        mean_time_to_contact=summary.mean_time_to_contact,
        mean_peak_ball_speed=summary.mean_peak_ball_speed,
        std_peak_ball_speed=summary.std_peak_ball_speed,
        mean_peak_ball_speed_3d=summary.mean_peak_ball_speed_3d,
        mean_speed_error=summary.mean_speed_error,
        mean_launch_angle_deg=summary.mean_launch_angle_deg,
        mean_angle_error_deg=summary.mean_angle_error_deg,
        mean_abs_angle_error_deg=summary.mean_abs_angle_error_deg,
        mean_ball_displacement=summary.mean_ball_displacement,
        mean_max_ball_height=summary.mean_max_ball_height,
        max_tilt_deg=summary.max_tilt_deg,
        min_base_z=summary.min_base_z,
        fall_reasons=summary.fall_reasons,
        min_time_to_fall=summary.min_time_to_fall,
        mean_ball_rest_pos_rel=summary.mean_ball_rest_pos_rel,
        std_ball_rest_pos_m=summary.std_ball_rest_pos_m,
        mean_ball_rest_displacement=summary.mean_ball_rest_displacement,
        std_ball_rest_displacement=summary.std_ball_rest_displacement,
    )


class KickStatusStore:
    """Manages atomic status.json lifecycle, compatibility checks, and incremental updates for kick runs."""

    def __init__(
        self,
        output_dir: Path,
        base_parameters: dict[str, Any],
        requested_scenarios: list[KickScenario],
    ) -> None:
        self.output_dir = output_dir.expanduser().resolve()
        self.status_path = self.output_dir / STATUS_FILENAME
        self.base_parameters = base_parameters
        self.created_at = _utc_now_iso()
        self.settled_base_z: float | None = None
        self.settled_tilt_deg: float | None = None
        self.settle_walk_model: str | None = None
        self.elapsed_wall_sec: float = 0.0

        self.scenarios: list[KickScenario] = []
        # Keyed by kick_physics_key so identical physics conditions across groups share one simulation.
        self.completed: dict[str, KickScenarioSummary] = {}

        if self.status_path.is_file():
            existing = load_status_file(self.output_dir)
            if existing["kind"] != "kick":
                raise ConflictingStatusError(
                    f"Target folder {self.output_dir} contains a '{existing['kind']}' status.json; "
                    f"refusing to target it with a 'kick' evaluation."
                )
            diffs = diff_base_parameters(existing["base_parameters"], base_parameters)
            if diffs:
                details = "\n  - ".join(diffs)
                raise ConflictingStatusError(
                    f"Target folder {self.output_dir} has a conflicting status.json:\n  - {details}"
                )
            self.created_at = str(existing.get("created_at", self.created_at))
            self.elapsed_wall_sec = float(existing.get("elapsed_wall_sec", 0.0))
            snap_info = existing.get("stance_snapshot_summary")
            if isinstance(snap_info, dict):
                if snap_info.get("settled_base_z") is not None:
                    self.settled_base_z = float(snap_info["settled_base_z"])
                if snap_info.get("settled_tilt_deg") is not None:
                    self.settled_tilt_deg = float(snap_info["settled_tilt_deg"])
                if snap_info.get("settle_walk_model") is not None:
                    self.settle_walk_model = str(snap_info["settle_walk_model"])

            for raw_sc in existing["requested_scenarios"]:
                self.scenarios.append(kick_scenario_from_dict(raw_sc))
            for key, raw_res in existing["completed"].items():
                self.completed[str(key)] = kick_summary_from_dict(raw_res)

        self._merge_scenarios(requested_scenarios)
        self.write(state="running")

    def _merge_scenarios(self, incoming: list[KickScenario]) -> None:
        seen = {kick_scenario_key(sc) for sc in self.scenarios}
        for sc in incoming:
            skey = kick_scenario_key(sc)
            if skey not in seen:
                self.scenarios.append(sc)
                seen.add(skey)

    @property
    def pending_unique_scenarios(self) -> list[KickScenario]:
        """Pending scenarios deduplicated by physics key so identical trials are not simulated twice."""
        pending: list[KickScenario] = []
        seen_phys: set[str] = set()
        for sc in self.scenarios:
            pkey = kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength)
            if pkey in self.completed or pkey in seen_phys:
                continue
            pending.append(sc)
            seen_phys.add(pkey)
        return pending

    @property
    def ordered_completed_summaries(self) -> list[KickScenarioSummary]:
        out: list[KickScenarioSummary] = []
        for sc in self.scenarios:
            pkey = kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength)
            if pkey in self.completed:
                out.append(_rebind_kick_summary(self.completed[pkey], sc))
        return out

    def record_stance_summary(
        self, settled_base_z: float, settled_tilt_deg: float, settle_walk_model: str | None
    ) -> None:
        self.settled_base_z = float(settled_base_z)
        self.settled_tilt_deg = float(settled_tilt_deg)
        self.settle_walk_model = settle_walk_model
        self.write(state="running")

    def record_scenario_summary(
        self, summary: KickScenarioSummary, elapsed_wall_sec: float, *, flush: bool = True
    ) -> None:
        sc = summary.scenario
        pkey = kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength)
        self.completed[pkey] = summary
        self.elapsed_wall_sec = float(elapsed_wall_sec)
        if flush:
            self.write(state="running")

    def mark_completed(self, elapsed_wall_sec: float) -> None:
        self.elapsed_wall_sec = float(elapsed_wall_sec)
        self.write(state="completed")

    def write(self, *, state: Literal["running", "completed"]) -> Path:
        unique_total = len(
            {kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength) for sc in self.scenarios}
        )
        payload: dict[str, Any] = {
            "schema_version": STATUS_SCHEMA_VERSION,
            "kind": "kick",
            "state": state,
            "created_at": self.created_at,
            "updated_at": _utc_now_iso(),
            "base_parameters": self.base_parameters,
            "stance_snapshot_summary": {
                "settled_base_z": self.settled_base_z,
                "settled_tilt_deg": self.settled_tilt_deg,
                "settle_walk_model": self.settle_walk_model,
            },
            "requested_scenarios": [kick_scenario_to_dict(sc) for sc in self.scenarios],
            "completed_unique_count": len(self.completed),
            "total_unique_count": unique_total,
            "total_scenarios_count": len(self.scenarios),
            "elapsed_wall_sec": self.elapsed_wall_sec,
            "completed": {k: kick_summary_to_dict(v) for k, v in self.completed.items()},
        }
        return atomic_write_json(self.status_path, payload)


# ---------------------------------------------------------------------------
# Full-system kick (vision + IPM + ball_filter) serialization & status store
# ---------------------------------------------------------------------------


def vision_stack_config_to_dict(
    vision_config: VisionStackConfig,
    world_xml_path: Path | None = None,
) -> dict[str, Any]:
    """Serialize all perception/physics-affecting fields of `VisionStackConfig` canonically."""
    resolved_world = (
        (world_xml_path or vision_config.world_xml_path or resolve_kid_field_xml_path()).expanduser().resolve()
    )
    resolved_vision = (vision_config.vision_config_path or resolve_default_vision_config_path()).expanduser().resolve()
    resolved_ipm = (vision_config.ipm_config_path or resolve_default_ipm_config_path()).expanduser().resolve()
    resolved_extrinsic = (
        (vision_config.extrinsic_config_path or resolve_default_extrinsic_config_path()).expanduser().resolve()
    )
    resolved_odom = (
        (vision_config.odometry_config_path or resolve_default_odometry_config_path()).expanduser().resolve()
    )
    return {
        "world_xml_path": str(resolved_world),
        "vision_config_path": str(resolved_vision),
        "ipm_config_path": str(resolved_ipm),
        "extrinsic_config_path": str(resolved_extrinsic),
        "odometry_config_path": str(resolved_odom),
        "ball_diameter": None if vision_config.ball_diameter is None else float(vision_config.ball_diameter),
        "ball_conf_threshold": (
            None if vision_config.ball_conf_threshold is None else float(vision_config.ball_conf_threshold)
        ),
        "camera_period_steps": int(vision_config.camera_period_steps),
        "pre_kick_frames": int(vision_config.pre_kick_frames),
        "head_mode": str(vision_config.head_mode),
        "head_yaw_rad": float(vision_config.head_yaw_rad),
        "head_pitch_rad": float(vision_config.head_pitch_rad),
        "head_max_speed_rad_s": float(vision_config.head_max_speed_rad_s),
        "abort_on_ball_loss": bool(vision_config.abort_on_ball_loss),
        "robot_spawn_pose": [float(v) for v in vision_config.robot_spawn_pose],
    }


def vision_stack_config_from_dict(data: dict[str, Any]) -> VisionStackConfig:
    """Deserialize a `VisionStackConfig` from `base_parameters['vision_config']`."""
    spawn = data.get("robot_spawn_pose", [0.0, 0.0, 0.0])
    return VisionStackConfig(
        world_xml_path=Path(data["world_xml_path"]) if data.get("world_xml_path") is not None else None,
        vision_config_path=Path(data["vision_config_path"]) if data.get("vision_config_path") is not None else None,
        ipm_config_path=Path(data["ipm_config_path"]) if data.get("ipm_config_path") is not None else None,
        extrinsic_config_path=(
            Path(data["extrinsic_config_path"]) if data.get("extrinsic_config_path") is not None else None
        ),
        odometry_config_path=(
            Path(data["odometry_config_path"]) if data.get("odometry_config_path") is not None else None
        ),
        ball_diameter=None if data.get("ball_diameter") is None else float(data["ball_diameter"]),
        ball_conf_threshold=None if data.get("ball_conf_threshold") is None else float(data["ball_conf_threshold"]),
        camera_period_steps=int(data.get("camera_period_steps", 3)),
        pre_kick_frames=int(data.get("pre_kick_frames", 5)),
        head_mode=cast(HeadModeName, str(data.get("head_mode", "track_ball"))),
        head_yaw_rad=float(data.get("head_yaw_rad", 0.0)),
        head_pitch_rad=float(data.get("head_pitch_rad", 0.85)),
        head_max_speed_rad_s=float(data.get("head_max_speed_rad_s", 3.0)),
        abort_on_ball_loss=bool(data.get("abort_on_ball_loss", True)),
        robot_spawn_pose=(float(spawn[0]), float(spawn[1]), float(spawn[2])),
    )


def kick_vision_base_parameters(
    kick_config: KickPolicyConfig,
    robot_xml_path: Path,
    world_xml_path: Path,
    vision_config: VisionStackConfig,
    stance: StanceSpec,
    settle_walk_config: WalkPolicyConfig | None,
    fall_criteria: FallCriteria,
    noise_config: NoiseConfig,
    sweep_config: KickSweepConfig,
) -> dict[str, Any]:
    """Build the canonical base_parameters dictionary for a full-system kick evaluation run."""
    params = kick_base_parameters(
        kick_config=kick_config,
        robot_xml_path=robot_xml_path,
        stance=stance,
        settle_walk_config=settle_walk_config,
        fall_criteria=fall_criteria,
        noise_config=noise_config,
        sweep_config=sweep_config,
    )
    params["vision_config"] = vision_stack_config_to_dict(vision_config, world_xml_path=world_xml_path)
    return params


def vision_kick_summary_to_dict(s: VisionKickScenarioSummary) -> dict[str, Any]:
    return {
        "scenario": kick_scenario_to_dict(s.scenario),
        "num_trials": int(s.num_trials),
        "survived": bool(s.survived),
        "survival_rate": float(s.survival_rate),
        "contact_rate": float(s.contact_rate),
        "kick_succeeded": bool(s.kick_succeeded),
        "kick_success_rate": float(s.kick_success_rate),
        "mean_time_to_contact": None if s.mean_time_to_contact is None else float(s.mean_time_to_contact),
        "mean_peak_ball_speed": float(s.mean_peak_ball_speed),
        "std_peak_ball_speed": float(s.std_peak_ball_speed),
        "mean_peak_ball_speed_3d": float(s.mean_peak_ball_speed_3d),
        "mean_speed_error": None if s.mean_speed_error is None else float(s.mean_speed_error),
        "mean_launch_angle_deg": None if s.mean_launch_angle_deg is None else float(s.mean_launch_angle_deg),
        "mean_angle_error_deg": None if s.mean_angle_error_deg is None else float(s.mean_angle_error_deg),
        "mean_abs_angle_error_deg": (None if s.mean_abs_angle_error_deg is None else float(s.mean_abs_angle_error_deg)),
        "mean_ball_displacement": float(s.mean_ball_displacement),
        "mean_max_ball_height": float(s.mean_max_ball_height),
        "max_tilt_deg": float(s.max_tilt_deg),
        "min_base_z": float(s.min_base_z),
        "fall_reasons": list(s.fall_reasons),
        "min_time_to_fall": None if s.min_time_to_fall is None else float(s.min_time_to_fall),
        "acquisition_rate": float(s.acquisition_rate),
        "ball_loss_rate": float(s.ball_loss_rate),
        "abort_reasons": list(s.abort_reasons),
        "mean_vision_detection_rate": float(s.mean_vision_detection_rate),
        "mean_ipm_projection_rate": float(s.mean_ipm_projection_rate),
        "total_vision_frames": int(s.total_vision_frames),
        "mean_pre_kick_error_m": None if s.mean_pre_kick_error_m is None else float(s.mean_pre_kick_error_m),
        "mean_ipm_error_m": None if s.mean_ipm_error_m is None else float(s.mean_ipm_error_m),
        "max_ipm_error_m": None if s.max_ipm_error_m is None else float(s.max_ipm_error_m),
        "mean_ipm_bias_x_m": None if s.mean_ipm_bias_x_m is None else float(s.mean_ipm_bias_x_m),
        "mean_ipm_bias_y_m": None if s.mean_ipm_bias_y_m is None else float(s.mean_ipm_bias_y_m),
        "mean_filter_error_m": None if s.mean_filter_error_m is None else float(s.mean_filter_error_m),
        "max_filter_error_m": None if s.max_filter_error_m is None else float(s.max_filter_error_m),
        "mean_ball_rest_pos_rel": (
            None if s.mean_ball_rest_pos_rel is None else [float(v) for v in s.mean_ball_rest_pos_rel]
        ),
        "std_ball_rest_pos_m": float(s.std_ball_rest_pos_m),
        "mean_ball_rest_displacement": float(s.mean_ball_rest_displacement),
        "std_ball_rest_displacement": float(s.std_ball_rest_displacement),
    }


def vision_kick_summary_from_dict(data: dict[str, Any]) -> VisionKickScenarioSummary:
    raw_rest = data.get("mean_ball_rest_pos_rel")
    return VisionKickScenarioSummary(
        scenario=kick_scenario_from_dict(data["scenario"]),
        num_trials=int(data["num_trials"]),
        survived=bool(data["survived"]),
        survival_rate=float(data["survival_rate"]),
        contact_rate=float(data["contact_rate"]),
        kick_succeeded=bool(data["kick_succeeded"]),
        kick_success_rate=float(data["kick_success_rate"]),
        mean_time_to_contact=None if data.get("mean_time_to_contact") is None else float(data["mean_time_to_contact"]),
        mean_peak_ball_speed=float(data["mean_peak_ball_speed"]),
        std_peak_ball_speed=float(data["std_peak_ball_speed"]),
        mean_peak_ball_speed_3d=float(data["mean_peak_ball_speed_3d"]),
        mean_speed_error=None if data.get("mean_speed_error") is None else float(data["mean_speed_error"]),
        mean_launch_angle_deg=(
            None if data.get("mean_launch_angle_deg") is None else float(data["mean_launch_angle_deg"])
        ),
        mean_angle_error_deg=(
            None if data.get("mean_angle_error_deg") is None else float(data["mean_angle_error_deg"])
        ),
        mean_abs_angle_error_deg=(
            None if data.get("mean_abs_angle_error_deg") is None else float(data["mean_abs_angle_error_deg"])
        ),
        mean_ball_displacement=float(data["mean_ball_displacement"]),
        mean_max_ball_height=float(data["mean_max_ball_height"]),
        max_tilt_deg=float(data["max_tilt_deg"]),
        min_base_z=float(data["min_base_z"]),
        fall_reasons=tuple(str(r) for r in data.get("fall_reasons", [])),
        min_time_to_fall=None if data.get("min_time_to_fall") is None else float(data["min_time_to_fall"]),
        acquisition_rate=float(data["acquisition_rate"]),
        ball_loss_rate=float(data["ball_loss_rate"]),
        abort_reasons=tuple(str(r) for r in data.get("abort_reasons", [])),
        mean_vision_detection_rate=float(data["mean_vision_detection_rate"]),
        mean_ipm_projection_rate=float(data["mean_ipm_projection_rate"]),
        total_vision_frames=int(data["total_vision_frames"]),
        mean_pre_kick_error_m=(
            None if data.get("mean_pre_kick_error_m") is None else float(data["mean_pre_kick_error_m"])
        ),
        mean_ipm_error_m=None if data.get("mean_ipm_error_m") is None else float(data["mean_ipm_error_m"]),
        max_ipm_error_m=None if data.get("max_ipm_error_m") is None else float(data["max_ipm_error_m"]),
        mean_ipm_bias_x_m=None if data.get("mean_ipm_bias_x_m") is None else float(data["mean_ipm_bias_x_m"]),
        mean_ipm_bias_y_m=None if data.get("mean_ipm_bias_y_m") is None else float(data["mean_ipm_bias_y_m"]),
        mean_filter_error_m=None if data.get("mean_filter_error_m") is None else float(data["mean_filter_error_m"]),
        max_filter_error_m=None if data.get("max_filter_error_m") is None else float(data["max_filter_error_m"]),
        mean_ball_rest_pos_rel=None if raw_rest is None else (float(raw_rest[0]), float(raw_rest[1])),
        std_ball_rest_pos_m=float(data.get("std_ball_rest_pos_m", 0.0)),
        mean_ball_rest_displacement=float(data.get("mean_ball_rest_displacement", data["mean_ball_displacement"])),
        std_ball_rest_displacement=float(data.get("std_ball_rest_displacement", 0.0)),
    )


def _rebind_vision_kick_summary(
    summary: VisionKickScenarioSummary,
    scenario: KickScenario,
) -> VisionKickScenarioSummary:
    if summary.scenario == scenario:
        return summary
    return VisionKickScenarioSummary(
        scenario=scenario,
        num_trials=summary.num_trials,
        survived=summary.survived,
        survival_rate=summary.survival_rate,
        contact_rate=summary.contact_rate,
        kick_succeeded=summary.kick_succeeded,
        kick_success_rate=summary.kick_success_rate,
        mean_time_to_contact=summary.mean_time_to_contact,
        mean_peak_ball_speed=summary.mean_peak_ball_speed,
        std_peak_ball_speed=summary.std_peak_ball_speed,
        mean_peak_ball_speed_3d=summary.mean_peak_ball_speed_3d,
        mean_speed_error=summary.mean_speed_error,
        mean_launch_angle_deg=summary.mean_launch_angle_deg,
        mean_angle_error_deg=summary.mean_angle_error_deg,
        mean_abs_angle_error_deg=summary.mean_abs_angle_error_deg,
        mean_ball_displacement=summary.mean_ball_displacement,
        mean_max_ball_height=summary.mean_max_ball_height,
        max_tilt_deg=summary.max_tilt_deg,
        min_base_z=summary.min_base_z,
        fall_reasons=summary.fall_reasons,
        min_time_to_fall=summary.min_time_to_fall,
        acquisition_rate=summary.acquisition_rate,
        ball_loss_rate=summary.ball_loss_rate,
        abort_reasons=summary.abort_reasons,
        mean_vision_detection_rate=summary.mean_vision_detection_rate,
        mean_ipm_projection_rate=summary.mean_ipm_projection_rate,
        total_vision_frames=summary.total_vision_frames,
        mean_pre_kick_error_m=summary.mean_pre_kick_error_m,
        mean_ipm_error_m=summary.mean_ipm_error_m,
        max_ipm_error_m=summary.max_ipm_error_m,
        mean_ipm_bias_x_m=summary.mean_ipm_bias_x_m,
        mean_ipm_bias_y_m=summary.mean_ipm_bias_y_m,
        mean_filter_error_m=summary.mean_filter_error_m,
        max_filter_error_m=summary.max_filter_error_m,
        mean_ball_rest_pos_rel=summary.mean_ball_rest_pos_rel,
        std_ball_rest_pos_m=summary.std_ball_rest_pos_m,
        mean_ball_rest_displacement=summary.mean_ball_rest_displacement,
        std_ball_rest_displacement=summary.std_ball_rest_displacement,
    )


class KickVisionStatusStore:
    """Manages atomic status.json lifecycle, compatibility checks, and incremental updates for full-system kick runs."""

    def __init__(
        self,
        output_dir: Path,
        base_parameters: dict[str, Any],
        requested_scenarios: list[KickScenario],
    ) -> None:
        self.output_dir = output_dir.expanduser().resolve()
        self.status_path = self.output_dir / STATUS_FILENAME
        self.base_parameters = base_parameters
        self.created_at = _utc_now_iso()
        self.settled_base_z: float | None = None
        self.settled_tilt_deg: float | None = None
        self.settle_walk_model: str | None = None
        self.elapsed_wall_sec: float = 0.0

        self.scenarios: list[KickScenario] = []
        self.completed: dict[str, VisionKickScenarioSummary] = {}

        if self.status_path.is_file():
            existing = load_status_file(self.output_dir)
            if existing["kind"] != "kick_vision":
                raise ConflictingStatusError(
                    f"Target folder {self.output_dir} contains a '{existing['kind']}' status.json; "
                    f"refusing to target it with a 'kick_vision' evaluation."
                )
            diffs = diff_base_parameters(existing["base_parameters"], base_parameters)
            if diffs:
                details = "\n  - ".join(diffs)
                raise ConflictingStatusError(
                    f"Target folder {self.output_dir} has a conflicting status.json:\n  - {details}"
                )
            self.created_at = str(existing.get("created_at", self.created_at))
            self.elapsed_wall_sec = float(existing.get("elapsed_wall_sec", 0.0))
            snap_info = existing.get("stance_snapshot_summary")
            if isinstance(snap_info, dict):
                if snap_info.get("settled_base_z") is not None:
                    self.settled_base_z = float(snap_info["settled_base_z"])
                if snap_info.get("settled_tilt_deg") is not None:
                    self.settled_tilt_deg = float(snap_info["settled_tilt_deg"])
                if snap_info.get("settle_walk_model") is not None:
                    self.settle_walk_model = str(snap_info["settle_walk_model"])

            for raw_sc in existing["requested_scenarios"]:
                self.scenarios.append(kick_scenario_from_dict(raw_sc))
            for key, raw_res in existing["completed"].items():
                self.completed[str(key)] = vision_kick_summary_from_dict(raw_res)

        self._merge_scenarios(requested_scenarios)
        self.write(state="running")

    def _merge_scenarios(self, incoming: list[KickScenario]) -> None:
        seen = {kick_scenario_key(sc) for sc in self.scenarios}
        for sc in incoming:
            skey = kick_scenario_key(sc)
            if skey not in seen:
                self.scenarios.append(sc)
                seen.add(skey)

    @property
    def pending_unique_scenarios(self) -> list[KickScenario]:
        pending: list[KickScenario] = []
        seen_phys: set[str] = set()
        for sc in self.scenarios:
            pkey = kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength)
            if pkey in self.completed or pkey in seen_phys:
                continue
            pending.append(sc)
            seen_phys.add(pkey)
        return pending

    @property
    def ordered_completed_summaries(self) -> list[VisionKickScenarioSummary]:
        out: list[VisionKickScenarioSummary] = []
        for sc in self.scenarios:
            pkey = kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength)
            if pkey in self.completed:
                out.append(_rebind_vision_kick_summary(self.completed[pkey], sc))
        return out

    def record_stance_summary(
        self, settled_base_z: float, settled_tilt_deg: float, settle_walk_model: str | None
    ) -> None:
        self.settled_base_z = float(settled_base_z)
        self.settled_tilt_deg = float(settled_tilt_deg)
        self.settle_walk_model = settle_walk_model
        self.write(state="running")

    def record_scenario_summary(self, summary: VisionKickScenarioSummary, elapsed_wall_sec: float) -> None:
        sc = summary.scenario
        pkey = kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength)
        self.completed[pkey] = summary
        self.elapsed_wall_sec = float(elapsed_wall_sec)
        self.write(state="running")

    def mark_completed(self, elapsed_wall_sec: float) -> None:
        self.elapsed_wall_sec = float(elapsed_wall_sec)
        self.write(state="completed")

    def write(self, *, state: Literal["running", "completed"]) -> Path:
        unique_total = len(
            {kick_physics_key(sc.ball_pos_rel, sc.kick_angle_deg, sc.kick_strength) for sc in self.scenarios}
        )
        payload: dict[str, Any] = {
            "schema_version": STATUS_SCHEMA_VERSION,
            "kind": "kick_vision",
            "state": state,
            "created_at": self.created_at,
            "updated_at": _utc_now_iso(),
            "base_parameters": self.base_parameters,
            "stance_snapshot_summary": {
                "settled_base_z": self.settled_base_z,
                "settled_tilt_deg": self.settled_tilt_deg,
                "settle_walk_model": self.settle_walk_model,
            },
            "requested_scenarios": [kick_scenario_to_dict(sc) for sc in self.scenarios],
            "completed_unique_count": len(self.completed),
            "total_unique_count": unique_total,
            "total_scenarios_count": len(self.scenarios),
            "elapsed_wall_sec": self.elapsed_wall_sec,
            "completed": {k: vision_kick_summary_to_dict(v) for k, v in self.completed.items()},
        }
        return atomic_write_json(self.status_path, payload)
