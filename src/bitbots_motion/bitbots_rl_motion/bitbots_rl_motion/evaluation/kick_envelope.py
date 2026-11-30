"""Empirical kick envelope model and inverse mapping `(target_xy, ball_xy) -> (kick_strength, kick_angle_deg)`.

This module has no ROS 2 or MuJoCo runtime dependencies so downstream packages (e.g. behavior) can
load a saved `kick_envelope.json` directly and query whether a desired ball resting location is
reachable from a given relative ball position, and which `(kick_strength, kick_angle_deg)` command
achieves it.

Coordinate convention:
  - Both `ball_xy` (starting relative ball location) and `target_xy` (desired ball resting location)
    are 2D `(x, y)` coordinates in meters expressed in the robot's heading frame at kick initiation
    (`+x` forward, `+y` left).
  - `kick_angle_deg` is in degrees in `(-180, 180]` in the robot's heading frame (`0` forward, `+90` left).
  - `kick_strength` is the commanded ball speed in m/s passed to the RL kick action.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

KICK_ENVELOPE_FILENAME = "kick_envelope.json"
KICK_ENVELOPE_SCHEMA_VERSION = 1

_EPS = 1e-9


def _wrap_deg(angle_deg: float) -> float:
    rad = math.radians(angle_deg)
    wrapped = math.degrees(math.atan2(math.sin(rad), math.cos(rad)))
    # Map -180.0 to +180.0 for canonical representation in (-180, 180].
    if math.isclose(wrapped, -180.0, abs_tol=1e-9):
        return 180.0
    return wrapped


def _canon(val: float) -> float:
    return round(float(val), 6)


@dataclass(frozen=True)
class KickValidityCriteria:
    """Criteria deciding whether an evaluated kick scenario belongs to the valid kick envelope.

    Landing scatter is checked against a distance-scaled bound:
    `landing_std_m <= max_landing_std_atol + max_landing_std_rtol * rest_displacement`
    whenever `max_landing_std_atol` is not None.
    """

    min_survival_rate: float = 1.0
    min_kick_success_rate: float = 1.0
    min_acquisition_rate: float = 1.0
    max_landing_std_atol: float | None = 0.35
    max_landing_std_rtol: float = 0.10
    max_angle_error_deg: float | None = None

    def __post_init__(self) -> None:
        if not (0.0 < self.min_survival_rate <= 1.0):
            raise ValueError(f"min_survival_rate must be in (0, 1], got {self.min_survival_rate}.")
        if not (0.0 < self.min_kick_success_rate <= 1.0):
            raise ValueError(f"min_kick_success_rate must be in (0, 1], got {self.min_kick_success_rate}.")
        if not (0.0 < self.min_acquisition_rate <= 1.0):
            raise ValueError(f"min_acquisition_rate must be in (0, 1], got {self.min_acquisition_rate}.")
        if self.max_landing_std_atol is not None and self.max_landing_std_atol < 0.0:
            raise ValueError(f"max_landing_std_atol must be >= 0 or None, got {self.max_landing_std_atol}.")
        if self.max_landing_std_rtol < 0.0:
            raise ValueError(f"max_landing_std_rtol must be >= 0, got {self.max_landing_std_rtol}.")
        if self.max_angle_error_deg is not None and self.max_angle_error_deg < 0.0:
            raise ValueError(f"max_angle_error_deg must be >= 0 or None, got {self.max_angle_error_deg}.")

    def max_allowed_landing_std(self, rest_displacement: float) -> float | None:
        """Return maximum allowed 2D landing scatter (m) for a kick of `rest_displacement` meters."""
        if self.max_landing_std_atol is None:
            return None
        return self.max_landing_std_atol + self.max_landing_std_rtol * max(0.0, float(rest_displacement))

    def is_valid_point(
        self,
        *,
        survival_rate: float,
        kick_success_rate: float,
        rest_pos_rel: tuple[float, float] | None,
        rest_displacement: float | None = None,
        landing_std_m: float = 0.0,
        acquisition_rate: float | None = None,
        abs_angle_error_deg: float | None = None,
    ) -> bool:
        """Return True iff a measured scenario satisfies all kick validity criteria."""
        if rest_pos_rel is None or not (math.isfinite(rest_pos_rel[0]) and math.isfinite(rest_pos_rel[1])):
            return False
        if survival_rate + _EPS < self.min_survival_rate:
            return False
        if kick_success_rate + _EPS < self.min_kick_success_rate:
            return False
        if acquisition_rate is not None and acquisition_rate + _EPS < self.min_acquisition_rate:
            return False
        dist = 0.0 if rest_displacement is None else float(rest_displacement)
        allowed_std = self.max_allowed_landing_std(dist)
        if allowed_std is not None and landing_std_m > allowed_std + _EPS:
            return False
        if (
            self.max_angle_error_deg is not None
            and abs_angle_error_deg is not None
            and abs_angle_error_deg > self.max_angle_error_deg + _EPS
        ):
            return False
        return True

    def to_dict(self) -> dict[str, Any]:
        return {
            "min_survival_rate": float(self.min_survival_rate),
            "min_kick_success_rate": float(self.min_kick_success_rate),
            "min_acquisition_rate": float(self.min_acquisition_rate),
            "max_landing_std_atol": None if self.max_landing_std_atol is None else float(self.max_landing_std_atol),
            "max_landing_std_rtol": float(self.max_landing_std_rtol),
            "max_angle_error_deg": None if self.max_angle_error_deg is None else float(self.max_angle_error_deg),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> KickValidityCriteria:
        if "max_landing_std_atol" in data or "max_landing_std_rtol" in data:
            atol = None if data.get("max_landing_std_atol") is None else float(data["max_landing_std_atol"])
            rtol = float(data.get("max_landing_std_rtol", 0.10))
        elif "max_landing_std_m" in data:
            # Backward compatibility for envelope JSON files saved before distance-scaled scatter.
            atol = None if data.get("max_landing_std_m") is None else float(data["max_landing_std_m"])
            rtol = 0.0
        else:
            atol = 0.35
            rtol = 0.10
        return cls(
            min_survival_rate=float(data.get("min_survival_rate", 1.0)),
            min_kick_success_rate=float(data.get("min_kick_success_rate", 1.0)),
            min_acquisition_rate=float(data.get("min_acquisition_rate", 1.0)),
            max_landing_std_atol=atol,
            max_landing_std_rtol=rtol,
            max_angle_error_deg=(
                None if data.get("max_angle_error_deg") is None else float(data["max_angle_error_deg"])
            ),
        )


@dataclass(frozen=True)
class KickGridPoint:
    """Measured kick outcome for a single `(kick_angle_deg, kick_strength)` at one ball starting pose."""

    kick_angle_deg: float
    kick_strength: float
    valid: bool
    rest_pos_rel: tuple[float, float] | None
    rest_displacement: float | None
    landing_std_m: float
    survival_rate: float
    kick_success_rate: float
    acquisition_rate: float | None
    peak_ball_speed: float
    launch_angle_deg: float | None

    def to_dict(self) -> dict[str, Any]:
        return {
            "kick_angle_deg": float(self.kick_angle_deg),
            "kick_strength": float(self.kick_strength),
            "valid": bool(self.valid),
            "rest_pos_rel": None if self.rest_pos_rel is None else [float(v) for v in self.rest_pos_rel],
            "rest_displacement": None if self.rest_displacement is None else float(self.rest_displacement),
            "landing_std_m": float(self.landing_std_m),
            "survival_rate": float(self.survival_rate),
            "kick_success_rate": float(self.kick_success_rate),
            "acquisition_rate": None if self.acquisition_rate is None else float(self.acquisition_rate),
            "peak_ball_speed": float(self.peak_ball_speed),
            "launch_angle_deg": None if self.launch_angle_deg is None else float(self.launch_angle_deg),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> KickGridPoint:
        rp = data.get("rest_pos_rel")
        return cls(
            kick_angle_deg=float(data["kick_angle_deg"]),
            kick_strength=float(data["kick_strength"]),
            valid=bool(data["valid"]),
            rest_pos_rel=None if rp is None else (float(rp[0]), float(rp[1])),
            rest_displacement=None if data.get("rest_displacement") is None else float(data["rest_displacement"]),
            landing_std_m=float(data.get("landing_std_m", 0.0)),
            survival_rate=float(data.get("survival_rate", 1.0)),
            kick_success_rate=float(data.get("kick_success_rate", 1.0)),
            acquisition_rate=None if data.get("acquisition_rate") is None else float(data["acquisition_rate"]),
            peak_ball_speed=float(data.get("peak_ball_speed", 0.0)),
            launch_angle_deg=None if data.get("launch_angle_deg") is None else float(data["launch_angle_deg"]),
        )


@dataclass(frozen=True)
class BallPositionSlice:
    """All measured `(angle, strength)` kick outcomes at one relative ball starting position `(ball_x, ball_y)`."""

    ball_pos_rel: tuple[float, float]
    points: tuple[KickGridPoint, ...]

    @property
    def valid_count(self) -> int:
        return sum(1 for p in self.points if p.valid)

    def to_dict(self) -> dict[str, Any]:
        return {
            "ball_pos_rel": [float(self.ball_pos_rel[0]), float(self.ball_pos_rel[1])],
            "points": [p.to_dict() for p in self.points],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> BallPositionSlice:
        bp = data["ball_pos_rel"]
        return cls(
            ball_pos_rel=(float(bp[0]), float(bp[1])),
            points=tuple(KickGridPoint.from_dict(p) for p in data["points"]),
        )


@dataclass(frozen=True)
class KickMappingResult:
    """Structured result of querying `KickEnvelope` for `(target_xy, ball_xy)`."""

    in_envelope: bool
    ball_in_workspace: bool
    clamped: bool
    clamp_reason: str | None
    kick_strength: float | None
    kick_angle_deg: float | None
    predicted_rest_xy: tuple[float, float] | None
    target_error_m: float | None
    expected_landing_std_m: float | None
    expected_survival_rate: float | None


@dataclass(frozen=True)
class _ReachableMesh:
    """Blended 2D triangle mesh mapping command `(angle_deg, strength)` <-> target `(rest_x, rest_y)`."""

    # Shape (M, 3, 2) triangle vertex resting positions in robot frame
    tri_xy: np.ndarray
    # Shape (M, 3) vertex kick strengths
    tri_strength: np.ndarray
    # Shape (M, 3) vertex locally unwrapped kick angles (deg)
    tri_angle: np.ndarray
    # Shape (M, 3) vertex landing std (m)
    tri_std: np.ndarray
    # Shape (M, 3) vertex survival rate
    tri_surv: np.ndarray
    # Shape (E, 2, 2) boundary segment endpoints in robot frame
    edge_xy: np.ndarray
    # Shape (E, 2) boundary segment endpoint strengths
    edge_strength: np.ndarray
    # Shape (E, 2) boundary segment locally unwrapped angles (deg)
    edge_angle: np.ndarray
    # Shape (E, 2) boundary segment endpoint stds
    edge_std: np.ndarray
    # Shape (E, 2) boundary segment endpoint survivals
    edge_surv: np.ndarray


def _extract_scenario_record(item: Any) -> dict[str, Any]:
    """Normalize a `KickScenarioSummary`, `VisionKickScenarioSummary`, or `results.json` dict."""
    if isinstance(item, Mapping):
        bp = item["ball_pos_rel"]
        raw_rest = item.get("mean_ball_rest_pos_rel")
        rest_pos: tuple[float, float] | None
        if raw_rest is not None:
            rest_pos = (float(raw_rest[0]), float(raw_rest[1]))
        else:
            # Fallback for older results.json files recorded before roll-to-rest existed: reconstruct from launch angle
            # and displacement only if both are available.
            ang = item.get("mean_launch_angle_deg")
            disp = item.get("mean_ball_displacement")
            if ang is not None and disp is not None:
                rad = math.radians(float(ang))
                rest_pos = (float(bp[0]) + float(disp) * math.cos(rad), float(bp[1]) + float(disp) * math.sin(rad))
            else:
                rest_pos = None
        return {
            "ball_pos_rel": (float(bp[0]), float(bp[1])),
            "kick_angle_deg": _wrap_deg(float(item["kick_angle_deg"])),
            "kick_strength": float(item["kick_strength"]),
            "survival_rate": float(item["survival_rate"]),
            "kick_success_rate": float(item["kick_success_rate"]),
            "acquisition_rate": None if item.get("acquisition_rate") is None else float(item["acquisition_rate"]),
            "rest_pos_rel": rest_pos,
            "rest_displacement": (
                None
                if rest_pos is None
                else float(
                    item.get(
                        "mean_ball_rest_displacement",
                        math.hypot(rest_pos[0] - float(bp[0]), rest_pos[1] - float(bp[1])),
                    )
                )
            ),
            "landing_std_m": float(item.get("std_ball_rest_pos_m", 0.0)),
            "peak_ball_speed": float(item.get("mean_peak_ball_speed", 0.0)),
            "launch_angle_deg": (
                None if item.get("mean_launch_angle_deg") is None else float(item["mean_launch_angle_deg"])
            ),
            "abs_angle_error_deg": (
                None if item.get("mean_abs_angle_error_deg") is None else float(item["mean_abs_angle_error_deg"])
            ),
        }

    sc = item.scenario
    bp_t = (float(sc.ball_pos_rel[0]), float(sc.ball_pos_rel[1]))
    rest_pos = item.mean_ball_rest_pos_rel
    if rest_pos is None and item.mean_launch_angle_deg is not None:
        rad = math.radians(float(item.mean_launch_angle_deg))
        d = float(item.mean_ball_displacement)
        rest_pos = (bp_t[0] + d * math.cos(rad), bp_t[1] + d * math.sin(rad))
    acq = getattr(item, "acquisition_rate", None)
    return {
        "ball_pos_rel": bp_t,
        "kick_angle_deg": _wrap_deg(float(sc.kick_angle_deg)),
        "kick_strength": float(sc.kick_strength),
        "survival_rate": float(item.survival_rate),
        "kick_success_rate": float(item.kick_success_rate),
        "acquisition_rate": None if acq is None else float(acq),
        "rest_pos_rel": rest_pos,
        "rest_displacement": (
            None
            if rest_pos is None
            else float(
                getattr(
                    item,
                    "mean_ball_rest_displacement",
                    math.hypot(rest_pos[0] - bp_t[0], rest_pos[1] - bp_t[1]),
                )
            )
        ),
        "landing_std_m": float(getattr(item, "std_ball_rest_pos_m", 0.0)),
        "peak_ball_speed": float(item.mean_peak_ball_speed),
        "launch_angle_deg": None if item.mean_launch_angle_deg is None else float(item.mean_launch_angle_deg),
        "abs_angle_error_deg": (
            None if item.mean_abs_angle_error_deg is None else float(item.mean_abs_angle_error_deg)
        ),
    }


def _point_in_triangle_barycentric(
    px: float,
    py: float,
    v0: np.ndarray,
    v1: np.ndarray,
    v2: np.ndarray,
) -> tuple[float, float, float] | None:
    """Return barycentric weights `(w0, w1, w2)` if `(px, py)` lies inside triangle `(v0, v1, v2)`."""
    x0, y0 = float(v0[0]), float(v0[1])
    x1, y1 = float(v1[0]), float(v1[1])
    x2, y2 = float(v2[0]), float(v2[1])
    det = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
    if abs(det) < 1e-12:
        return None
    w0 = ((y1 - y2) * (px - x2) + (x2 - x1) * (py - y2)) / det
    w1 = ((y2 - y0) * (px - x2) + (x0 - x2) * (py - y2)) / det
    w2 = 1.0 - w0 - w1
    if w0 >= -1e-7 and w1 >= -1e-7 and w2 >= -1e-7:
        w0 = max(0.0, w0)
        w1 = max(0.0, w1)
        w2 = max(0.0, w2)
        s = w0 + w1 + w2
        return w0 / s, w1 / s, w2 / s
    return None


def _ray_segment_intersection(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> tuple[float, float] | None:
    """Intersect ray `O + t*D` (`t >= 0`) with segment `A + s*(B - A)` (`s in [0, 1]`). Returns `(t, s)` or None."""
    sx = bx - ax
    sy = by - ay
    denom = dx * sy - dy * sx
    if abs(denom) < 1e-12:
        return None
    qpx = ax - ox
    qpy = ay - oy
    t = (qpx * sy - qpy * sx) / denom
    s = (qpx * dy - qpy * dx) / denom
    if t >= -1e-7 and -1e-7 <= s <= 1.0 + 1e-7:
        return max(0.0, t), float(np.clip(s, 0.0, 1.0))
    return None


class KickEnvelope:
    """Valid kick envelope and continuous inverse mapper `(target_xy, ball_xy) -> (kick_strength, kick_angle_deg)`."""

    def __init__(
        self,
        *,
        criteria: KickValidityCriteria,
        ball_xs: Sequence[float],
        ball_ys: Sequence[float],
        angles_deg: Sequence[float],
        strengths: Sequence[float],
        slices: Sequence[BallPositionSlice],
        metadata: Mapping[str, Any] | None = None,
    ) -> None:
        self.criteria = criteria
        self.ball_xs = tuple(sorted({_canon(v) for v in ball_xs}))
        self.ball_ys = tuple(sorted({_canon(v) for v in ball_ys}))
        self.angles_deg = tuple(sorted({_canon(_wrap_deg(v)) for v in angles_deg}))
        self.strengths = tuple(sorted({_canon(v) for v in strengths}))
        self.slices = tuple(slices)
        self.metadata = dict(metadata) if metadata is not None else {}

        self._angle_idx = {a: i for i, a in enumerate(self.angles_deg)}
        self._strength_idx = {s: j for j, s in enumerate(self.strengths)}

        # Determine whether the angle grid covers a full 360 deg ring (so we wrap across +/-180 deg seamlessly).
        if len(self.angles_deg) >= 3:
            diffs = np.diff(np.asarray(self.angles_deg, dtype=np.float64))
            median_step = float(np.median(diffs))
            wrap_gap = (self.angles_deg[0] + 360.0) - self.angles_deg[-1]
            self._is_cyclic_angles = wrap_gap <= 1.5 * median_step + 1e-6
        else:
            self._is_cyclic_angles = False

        # Index per-(bx, by) slice as dense (n_ang, n_str) arrays of resting displacement (dx, dy) & validity.
        n_ang = len(self.angles_deg)
        n_str = len(self.strengths)
        self._slice_map: dict[tuple[float, float], BallPositionSlice] = {}
        self._slice_valid: dict[tuple[float, float], np.ndarray] = {}
        self._slice_disp: dict[tuple[float, float], np.ndarray] = {}
        self._slice_std: dict[tuple[float, float], np.ndarray] = {}
        self._slice_surv: dict[tuple[float, float], np.ndarray] = {}

        for sl in self.slices:
            key = (_canon(sl.ball_pos_rel[0]), _canon(sl.ball_pos_rel[1]))
            self._slice_map[key] = sl
            valid_arr = np.zeros((n_ang, n_str), dtype=bool)
            disp_arr = np.full((n_ang, n_str, 2), np.nan, dtype=np.float64)
            std_arr = np.zeros((n_ang, n_str), dtype=np.float64)
            surv_arr = np.zeros((n_ang, n_str), dtype=np.float64)
            for pt in sl.points:
                ai = self._angle_idx.get(_canon(_wrap_deg(pt.kick_angle_deg)))
                si = self._strength_idx.get(_canon(pt.kick_strength))
                if ai is None or si is None:
                    continue
                if pt.valid and pt.rest_pos_rel is not None:
                    valid_arr[ai, si] = True
                    disp_arr[ai, si, 0] = pt.rest_pos_rel[0] - sl.ball_pos_rel[0]
                    disp_arr[ai, si, 1] = pt.rest_pos_rel[1] - sl.ball_pos_rel[1]
                    std_arr[ai, si] = pt.landing_std_m
                    surv_arr[ai, si] = pt.survival_rate
            self._slice_valid[key] = valid_arr
            self._slice_disp[key] = disp_arr
            self._slice_std[key] = std_arr
            self._slice_surv[key] = surv_arr

        # Cache meshes for exact grid nodes so repeated queries and plots are instant.
        self._mesh_cache: dict[tuple[float, float], _ReachableMesh | None] = {}

    @property
    def num_valid_scenarios(self) -> int:
        return sum(sl.valid_count for sl in self.slices)

    @property
    def num_total_scenarios(self) -> int:
        return sum(len(sl.points) for sl in self.slices)

    @property
    def valid_ball_positions(self) -> tuple[tuple[float, float], ...]:
        return tuple(sl.ball_pos_rel for sl in self.slices if sl.valid_count > 0)

    def _has_valid_slice(self, key: tuple[float, float]) -> bool:
        arr = self._slice_valid.get(key)
        return arr is not None and bool(np.any(arr))

    def _ball_interpolation_weights(
        self, ball_xy: tuple[float, float]
    ) -> list[tuple[tuple[float, float], float]] | None:
        """Return spatial interpolation `[(grid_key, weight), ...]` for `ball_xy`, or None if outside workspace."""
        bx, by = float(ball_xy[0]), float(ball_xy[1])
        if not (math.isfinite(bx) and math.isfinite(by)):
            return None
        if not self.ball_xs or not self.ball_ys:
            return None

        # Singleton or 1D ball-position grids
        if len(self.ball_xs) == 1 and len(self.ball_ys) == 1:
            k = (self.ball_xs[0], self.ball_ys[0])
            if math.hypot(bx - k[0], by - k[1]) <= 1e-3 and self._has_valid_slice(k):
                return [(k, 1.0)]
            return None

        if len(self.ball_xs) == 1:
            x0 = self.ball_xs[0]
            if abs(bx - x0) > 1e-3 or by < self.ball_ys[0] - 1e-9 or by > self.ball_ys[-1] + 1e-9:
                return None
            iy = int(np.searchsorted(self.ball_ys, by, side="right")) - 1
            iy = max(0, min(iy, len(self.ball_ys) - 2))
            y0, y1 = self.ball_ys[iy], self.ball_ys[iy + 1]
            v = float(np.clip((by - y0) / (y1 - y0), 0.0, 1.0)) if y1 > y0 else 0.0
            k0, k1 = (x0, y0), (x0, y1)
            if self._has_valid_slice(k0) and self._has_valid_slice(k1):
                return [(k0, 1.0 - v), (k1, v)]
            if v <= 1e-6 and self._has_valid_slice(k0):
                return [(k0, 1.0)]
            if v >= 1.0 - 1e-6 and self._has_valid_slice(k1):
                return [(k1, 1.0)]
            return None

        if len(self.ball_ys) == 1:
            y0 = self.ball_ys[0]
            if abs(by - y0) > 1e-3 or bx < self.ball_xs[0] - 1e-9 or bx > self.ball_xs[-1] + 1e-9:
                return None
            ix = int(np.searchsorted(self.ball_xs, bx, side="right")) - 1
            ix = max(0, min(ix, len(self.ball_xs) - 2))
            x0, x1 = self.ball_xs[ix], self.ball_xs[ix + 1]
            u = float(np.clip((bx - x0) / (x1 - x0), 0.0, 1.0)) if x1 > x0 else 0.0
            k0, k1 = (x0, y0), (x1, y0)
            if self._has_valid_slice(k0) and self._has_valid_slice(k1):
                return [(k0, 1.0 - u), (k1, u)]
            if u <= 1e-6 and self._has_valid_slice(k0):
                return [(k0, 1.0)]
            if u >= 1.0 - 1e-6 and self._has_valid_slice(k1):
                return [(k1, 1.0)]
            return None

        # General 2D grid
        if (
            bx < self.ball_xs[0] - 1e-9
            or bx > self.ball_xs[-1] + 1e-9
            or by < self.ball_ys[0] - 1e-9
            or by > self.ball_ys[-1] + 1e-9
        ):
            return None

        # Exact grid node fast path
        ck = (_canon(bx), _canon(by))
        if ck in self._slice_valid and abs(bx - ck[0]) <= 1e-7 and abs(by - ck[1]) <= 1e-7:
            return [(ck, 1.0)] if self._has_valid_slice(ck) else None

        ix = int(np.searchsorted(self.ball_xs, bx, side="right")) - 1
        ix = max(0, min(ix, len(self.ball_xs) - 2))
        iy = int(np.searchsorted(self.ball_ys, by, side="right")) - 1
        iy = max(0, min(iy, len(self.ball_ys) - 2))

        x0, x1 = self.ball_xs[ix], self.ball_xs[ix + 1]
        y0, y1 = self.ball_ys[iy], self.ball_ys[iy + 1]
        u = float(np.clip((bx - x0) / (x1 - x0), 0.0, 1.0))
        v = float(np.clip((by - y0) / (y1 - y0), 0.0, 1.0))

        corners = [
            ((x0, y0), (1.0 - u) * (1.0 - v), (0.0, 0.0)),
            ((x1, y0), u * (1.0 - v), (1.0, 0.0)),
            ((x1, y1), u * v, (1.0, 1.0)),
            ((x0, y1), (1.0 - u) * v, (0.0, 1.0)),
        ]
        valid_corners = [(k, w, uv) for (k, w, uv) in corners if self._has_valid_slice(k)]

        if len(valid_corners) == 4:
            return [(k, w) for (k, w, _) in valid_corners if w > 1e-9]

        if len(valid_corners) == 3:
            bary = _point_in_triangle_barycentric(
                u,
                v,
                np.array(valid_corners[0][2]),
                np.array(valid_corners[1][2]),
                np.array(valid_corners[2][2]),
            )
            if bary is not None:
                return [(valid_corners[i][0], bary[i]) for i in range(3) if bary[i] > 1e-9]
            return None

        if len(valid_corners) == 2:
            # Allow points lying strictly on the shared valid edge.
            p0 = np.array(valid_corners[0][2], dtype=np.float64)
            p1 = np.array(valid_corners[1][2], dtype=np.float64)
            seg = p1 - p0
            seg_len2 = float(np.dot(seg, seg))
            if seg_len2 > 1e-12:
                t = float(np.dot(np.array([u, v]) - p0, seg)) / seg_len2
                proj = p0 + t * seg
                if -1e-6 <= t <= 1.0 + 1e-6 and float(np.linalg.norm(np.array([u, v]) - proj)) <= 1e-6:
                    tc = float(np.clip(t, 0.0, 1.0))
                    return [(valid_corners[0][0], 1.0 - tc), (valid_corners[1][0], tc)]
            return None

        return None

    def _blended_grid_at(
        self,
        ball_xy: tuple[float, float],
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray] | None:
        """Compute blended `(valid, rest_xy, std, surv)` arrays of shape `(n_ang, n_str)` at `ball_xy`."""
        weights = self._ball_interpolation_weights(ball_xy)
        if not weights:
            return None
        n_ang = len(self.angles_deg)
        n_str = len(self.strengths)
        valid = np.ones((n_ang, n_str), dtype=bool)
        disp = np.zeros((n_ang, n_str, 2), dtype=np.float64)
        std = np.zeros((n_ang, n_str), dtype=np.float64)
        surv = np.ones((n_ang, n_str), dtype=np.float64)

        for key, w in weights:
            valid &= self._slice_valid[key]
            # Avoid NaN propagation on invalid entries.
            d_k = np.where(self._slice_valid[key][..., None], self._slice_disp[key], 0.0)
            disp += w * d_k
            std += w * self._slice_std[key]
            surv = np.minimum(surv, self._slice_surv[key])

        if not np.any(valid):
            return None

        rest_xy = disp.copy()
        rest_xy[..., 0] += float(ball_xy[0])
        rest_xy[..., 1] += float(ball_xy[1])
        rest_xy[~valid] = np.nan
        return valid, rest_xy, std, surv

    def _build_mesh_at(self, ball_xy: tuple[float, float]) -> _ReachableMesh | None:
        ck = (_canon(ball_xy[0]), _canon(ball_xy[1]))
        is_exact_node = ck in self._slice_valid and abs(ball_xy[0] - ck[0]) <= 1e-7 and abs(ball_xy[1] - ck[1]) <= 1e-7
        if is_exact_node and ck in self._mesh_cache:
            return self._mesh_cache[ck]

        blended = self._blended_grid_at(ball_xy)
        if blended is None:
            if is_exact_node:
                self._mesh_cache[ck] = None
            return None

        valid, rest_xy, std, surv = blended
        n_ang = len(self.angles_deg)
        n_str = len(self.strengths)
        if n_ang < 2 or n_str < 2:
            if is_exact_node:
                self._mesh_cache[ck] = None
            return None

        tri_xy_list: list[np.ndarray] = []
        tri_s_list: list[tuple[float, float, float]] = []
        tri_a_list: list[tuple[float, float, float]] = []
        tri_std_list: list[tuple[float, float, float]] = []
        tri_surv_list: list[tuple[float, float, float]] = []

        # Track directed outer edges by grid-vertex pair to identify exact mesh boundary edges
        # (internal edges shared by two adjacent valid cells appear twice and cancel out).
        edge_counts: dict[tuple[tuple[int, int], tuple[int, int]], int] = {}
        edge_data: dict[
            tuple[tuple[int, int], tuple[int, int]],
            tuple[np.ndarray, tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float]],
        ] = {}

        n_ang_cells = n_ang if self._is_cyclic_angles else (n_ang - 1)
        for i in range(n_ang_cells):
            i_next = (i + 1) % n_ang
            a0 = self.angles_deg[i]
            da = _wrap_deg(self.angles_deg[i_next] - a0)
            if da <= 0.0:
                da += 360.0
            a1 = a0 + da

            for j in range(n_str - 1):
                j_next = j + 1
                s0, s1 = self.strengths[j], self.strengths[j_next]
                verts = [
                    ((i, j), valid[i, j], rest_xy[i, j], s0, a0, std[i, j], surv[i, j]),
                    ((i_next, j), valid[i_next, j], rest_xy[i_next, j], s0, a1, std[i_next, j], surv[i_next, j]),
                    (
                        (i_next, j_next),
                        valid[i_next, j_next],
                        rest_xy[i_next, j_next],
                        s1,
                        a1,
                        std[i_next, j_next],
                        surv[i_next, j_next],
                    ),
                    ((i, j_next), valid[i, j_next], rest_xy[i, j_next], s1, a0, std[i, j_next], surv[i, j_next]),
                ]
                valid_verts = [v for v in verts if bool(v[1])]
                if len(valid_verts) == 4:
                    # Symmetric 4-triangle split around the quad centroid avoids diagonal-choice bias.
                    c_xy = 0.25 * (verts[0][2] + verts[1][2] + verts[2][2] + verts[3][2])
                    c_s = 0.5 * (s0 + s1)
                    c_a = 0.5 * (a0 + a1)
                    c_std = 0.25 * (verts[0][5] + verts[1][5] + verts[2][5] + verts[3][5])
                    c_surv = float(min(verts[0][6], verts[1][6], verts[2][6], verts[3][6]))

                    for k in range(4):
                        va = verts[k]
                        vb = verts[(k + 1) % 4]
                        tri_xy_list.append(np.stack([va[2], vb[2], c_xy], axis=0))
                        tri_s_list.append((va[3], vb[3], c_s))
                        tri_a_list.append((va[4], vb[4], c_a))
                        tri_std_list.append((float(va[5]), float(vb[5]), float(c_std)))
                        tri_surv_list.append((float(va[6]), float(vb[6]), c_surv))
                        ekey = (va[0], vb[0]) if va[0] <= vb[0] else (vb[0], va[0])
                        edge_counts[ekey] = edge_counts.get(ekey, 0) + 1
                        if ekey not in edge_data:
                            edge_data[ekey] = (
                                np.stack([va[2], vb[2]], axis=0),
                                (va[3], vb[3]),
                                (va[4], vb[4]),
                                (float(va[5]), float(vb[5])),
                                (float(va[6]), float(vb[6])),
                            )
                elif len(valid_verts) == 3:
                    v0, v1, v2 = valid_verts
                    tri_xy_list.append(np.stack([v0[2], v1[2], v2[2]], axis=0))
                    tri_s_list.append((v0[3], v1[3], v2[3]))
                    tri_a_list.append((v0[4], v1[4], v2[4]))
                    tri_std_list.append((float(v0[5]), float(v1[5]), float(v2[5])))
                    tri_surv_list.append((float(v0[6]), float(v1[6]), float(v2[6])))
                    for va, vb in ((v0, v1), (v1, v2), (v2, v0)):
                        ekey = (va[0], vb[0]) if va[0] <= vb[0] else (vb[0], va[0])
                        edge_counts[ekey] = edge_counts.get(ekey, 0) + 1
                        if ekey not in edge_data:
                            edge_data[ekey] = (
                                np.stack([va[2], vb[2]], axis=0),
                                (va[3], vb[3]),
                                (va[4], vb[4]),
                                (float(va[5]), float(vb[5])),
                                (float(va[6]), float(vb[6])),
                            )

        if not tri_xy_list:
            if is_exact_node:
                self._mesh_cache[ck] = None
            return None

        boundary_keys = [ekey for ekey, cnt in edge_counts.items() if cnt == 1]
        if not boundary_keys:
            # Degenerate closed-surface case: include all outer edges so ray queries still work.
            boundary_keys = list(edge_data.keys())

        mesh = _ReachableMesh(
            tri_xy=np.asarray(tri_xy_list, dtype=np.float64),
            tri_strength=np.asarray(tri_s_list, dtype=np.float64),
            tri_angle=np.asarray(tri_a_list, dtype=np.float64),
            tri_std=np.asarray(tri_std_list, dtype=np.float64),
            tri_surv=np.asarray(tri_surv_list, dtype=np.float64),
            edge_xy=np.asarray([edge_data[k][0] for k in boundary_keys], dtype=np.float64),
            edge_strength=np.asarray([edge_data[k][1] for k in boundary_keys], dtype=np.float64),
            edge_angle=np.asarray([edge_data[k][2] for k in boundary_keys], dtype=np.float64),
            edge_std=np.asarray([edge_data[k][3] for k in boundary_keys], dtype=np.float64),
            edge_surv=np.asarray([edge_data[k][4] for k in boundary_keys], dtype=np.float64),
        )
        if is_exact_node:
            self._mesh_cache[ck] = mesh
        return mesh

    def is_ball_kickable(self, ball_xy: tuple[float, float]) -> bool:
        """Return True iff `ball_xy` lies inside the valid ball workspace with at least one reachable kick."""
        return self._build_mesh_at(ball_xy) is not None

    def reachable_triangles(self, ball_xy: tuple[float, float]) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
        """Return `(tri_xy, tri_strength, tri_angle)` for visualization/inspection, or None if not kickable."""
        mesh = self._build_mesh_at(ball_xy)
        if mesh is None:
            return None
        return mesh.tri_xy.copy(), mesh.tri_strength.copy(), mesh.tri_angle.copy()

    def reachable_area_m2(self, ball_xy: tuple[float, float]) -> float:
        """Approximate area (m^2) of the valid reachable landing mesh from `ball_xy`."""
        mesh = self._build_mesh_at(ball_xy)
        if mesh is None:
            return 0.0
        v0 = mesh.tri_xy[:, 0, :]
        v1 = mesh.tri_xy[:, 1, :]
        v2 = mesh.tri_xy[:, 2, :]
        cross = (v1[:, 0] - v0[:, 0]) * (v2[:, 1] - v0[:, 1]) - (v1[:, 1] - v0[:, 1]) * (v2[:, 0] - v0[:, 0])
        return float(0.5 * np.sum(np.abs(cross)))

    def reachable_range(self, ball_xy: tuple[float, float], direction_deg: float) -> tuple[float, float] | None:
        """Return `(min_distance_m, max_distance_m)` reachable along `direction_deg` from `ball_xy`."""
        mesh = self._build_mesh_at(ball_xy)
        if mesh is None:
            return None
        rad = math.radians(direction_deg)
        dx, dy = math.cos(rad), math.sin(rad)
        ox, oy = float(ball_xy[0]), float(ball_xy[1])
        hits: list[float] = []
        for idx in range(len(mesh.edge_xy)):
            e = mesh.edge_xy[idx]
            hit = _ray_segment_intersection(
                ox, oy, dx, dy, float(e[0, 0]), float(e[0, 1]), float(e[1, 0]), float(e[1, 1])
            )
            if hit is not None:
                hits.append(hit[0])
        if not hits:
            return None
        return float(min(hits)), float(max(hits))

    def forward(
        self,
        ball_xy: tuple[float, float],
        kick_strength: float,
        kick_angle_deg: float,
    ) -> tuple[float, float] | None:
        """Forward-predict the ball resting `(x, y)` in robot frame for a given command, or None if invalid."""
        blended = self._blended_grid_at(ball_xy)
        if blended is None or len(self.angles_deg) < 2 or len(self.strengths) < 2:
            return None
        valid, rest_xy, _, _ = blended

        s = float(kick_strength)
        if s < self.strengths[0] - 1e-6 or s > self.strengths[-1] + 1e-6:
            return None
        j = int(np.searchsorted(self.strengths, s, side="right")) - 1
        j = max(0, min(j, len(self.strengths) - 2))
        s0, s1 = self.strengths[j], self.strengths[j + 1]
        vs = float(np.clip((s - s0) / (s1 - s0), 0.0, 1.0)) if s1 > s0 else 0.0

        ang = _wrap_deg(float(kick_angle_deg))
        n_ang = len(self.angles_deg)
        if self._is_cyclic_angles:
            # Find enclosing cyclic interval [a_i, a_{i_next}]
            i = int(np.searchsorted(self.angles_deg, ang, side="right")) - 1
            if i < 0:
                i = n_ang - 1
            i_next = (i + 1) % n_ang
            a0 = self.angles_deg[i]
            span = _wrap_deg(self.angles_deg[i_next] - a0)
            if span <= 0.0:
                span += 360.0
            offset = _wrap_deg(ang - a0)
            if offset < -1e-6:
                offset += 360.0
            ua = float(np.clip(offset / span, 0.0, 1.0))
        else:
            if ang < self.angles_deg[0] - 1e-6 or ang > self.angles_deg[-1] + 1e-6:
                return None
            i = int(np.searchsorted(self.angles_deg, ang, side="right")) - 1
            i = max(0, min(i, n_ang - 2))
            i_next = i + 1
            a0, a1 = self.angles_deg[i], self.angles_deg[i_next]
            ua = float(np.clip((ang - a0) / (a1 - a0), 0.0, 1.0)) if a1 > a0 else 0.0

        if not (valid[i, j] and valid[i_next, j] and valid[i_next, j + 1] and valid[i, j + 1]):
            return None

        p = (
            (1.0 - ua) * (1.0 - vs) * rest_xy[i, j]
            + ua * (1.0 - vs) * rest_xy[i_next, j]
            + ua * vs * rest_xy[i_next, j + 1]
            + (1.0 - ua) * vs * rest_xy[i, j + 1]
        )
        return float(p[0]), float(p[1])

    def query(
        self,
        target_xy: tuple[float, float],
        ball_xy: tuple[float, float],
        *,
        clamp: bool = False,
    ) -> KickMappingResult:
        """Map `(target_xy, ball_xy)` to `(kick_strength, kick_angle_deg)` with full reachability diagnostics."""
        tx, ty = float(target_xy[0]), float(target_xy[1])
        bx, by = float(ball_xy[0]), float(ball_xy[1])
        if not all(math.isfinite(v) for v in (tx, ty, bx, by)):
            return KickMappingResult(
                in_envelope=False,
                ball_in_workspace=False,
                clamped=False,
                clamp_reason="ball_out_of_workspace",
                kick_strength=None,
                kick_angle_deg=None,
                predicted_rest_xy=None,
                target_error_m=None,
                expected_landing_std_m=None,
                expected_survival_rate=None,
            )

        mesh = self._build_mesh_at((bx, by))
        if mesh is None:
            return KickMappingResult(
                in_envelope=False,
                ball_in_workspace=False,
                clamped=False,
                clamp_reason="ball_out_of_workspace",
                kick_strength=None,
                kick_angle_deg=None,
                predicted_rest_xy=None,
                target_error_m=None,
                expected_landing_std_m=None,
                expected_survival_rate=None,
            )

        # Vectorized barycentric containment test across all valid mesh triangles.
        v0 = mesh.tri_xy[:, 0, :]
        v1 = mesh.tri_xy[:, 1, :]
        v2 = mesh.tri_xy[:, 2, :]
        det = (v1[:, 1] - v2[:, 1]) * (v0[:, 0] - v2[:, 0]) + (v2[:, 0] - v1[:, 0]) * (v0[:, 1] - v2[:, 1])
        non_deg = np.abs(det) > 1e-12
        safe_det = np.where(non_deg, det, 1.0)
        w0 = ((v1[:, 1] - v2[:, 1]) * (tx - v2[:, 0]) + (v2[:, 0] - v1[:, 0]) * (ty - v2[:, 1])) / safe_det
        w1 = ((v2[:, 1] - v0[:, 1]) * (tx - v2[:, 0]) + (v0[:, 0] - v2[:, 0]) * (ty - v2[:, 1])) / safe_det
        w2 = 1.0 - w0 - w1

        inside = non_deg & (w0 >= -1e-7) & (w1 >= -1e-7) & (w2 >= -1e-7)
        if np.any(inside):
            cand_indices = np.flatnonzero(inside)
            # Pick the containing triangle with lowest expected landing scatter (tie-break by largest area).
            best_idx = int(cand_indices[0])
            best_key = (float("inf"), float("inf"))
            best_weights = (1.0, 0.0, 0.0)
            for ci in cand_indices:
                idx = int(ci)
                cw0 = max(0.0, float(w0[idx]))
                cw1 = max(0.0, float(w1[idx]))
                cw2 = max(0.0, float(w2[idx]))
                ws = cw0 + cw1 + cw2
                cw0, cw1, cw2 = cw0 / ws, cw1 / ws, cw2 / ws
                est_std = float(cw0 * mesh.tri_std[idx, 0] + cw1 * mesh.tri_std[idx, 1] + cw2 * mesh.tri_std[idx, 2])
                key = (round(est_std, 6), -abs(float(det[idx])))
                if key < best_key:
                    best_key = key
                    best_idx = idx
                    best_weights = (cw0, cw1, cw2)

            bw0, bw1, bw2 = best_weights
            k_str = float(
                bw0 * mesh.tri_strength[best_idx, 0]
                + bw1 * mesh.tri_strength[best_idx, 1]
                + bw2 * mesh.tri_strength[best_idx, 2]
            )
            k_ang = _wrap_deg(
                float(
                    bw0 * mesh.tri_angle[best_idx, 0]
                    + bw1 * mesh.tri_angle[best_idx, 1]
                    + bw2 * mesh.tri_angle[best_idx, 2]
                )
            )
            est_std = float(
                bw0 * mesh.tri_std[best_idx, 0] + bw1 * mesh.tri_std[best_idx, 1] + bw2 * mesh.tri_std[best_idx, 2]
            )
            est_surv = float(
                bw0 * mesh.tri_surv[best_idx, 0] + bw1 * mesh.tri_surv[best_idx, 1] + bw2 * mesh.tri_surv[best_idx, 2]
            )
            return KickMappingResult(
                in_envelope=True,
                ball_in_workspace=True,
                clamped=False,
                clamp_reason=None,
                kick_strength=k_str,
                kick_angle_deg=k_ang,
                predicted_rest_xy=(tx, ty),
                target_error_m=0.0,
                expected_landing_std_m=est_std,
                expected_survival_rate=est_surv,
            )

        # Target is outside the reachable mesh at `ball_xy`.
        # First check ray along target direction from `ball_xy` to diagnose too_far / too_close / unreachable_direction.
        ray_dx = tx - bx
        ray_dy = ty - by
        ray_dist = math.hypot(ray_dx, ray_dy)

        best_ray_hit: tuple[float, int, float] | None = None  # (abs(t - ray_dist), edge_idx, s)
        best_ray_t = 0.0
        if ray_dist > 1e-9:
            ux, uy = ray_dx / ray_dist, ray_dy / ray_dist
            for eidx in range(len(mesh.edge_xy)):
                e = mesh.edge_xy[eidx]
                hit = _ray_segment_intersection(
                    bx, by, ux, uy, float(e[0, 0]), float(e[0, 1]), float(e[1, 0]), float(e[1, 1])
                )
                if hit is not None:
                    t_val, s_val = hit
                    err = abs(t_val - ray_dist)
                    if best_ray_hit is None or err < best_ray_hit[0]:
                        best_ray_hit = (err, eidx, s_val)
                        best_ray_t = t_val

        if best_ray_hit is not None:
            reason = "target_too_far" if ray_dist > best_ray_t else "target_too_close"
        else:
            reason = "target_direction_unreachable"

        if not clamp:
            return KickMappingResult(
                in_envelope=False,
                ball_in_workspace=True,
                clamped=False,
                clamp_reason=reason,
                kick_strength=None,
                kick_angle_deg=None,
                predicted_rest_xy=None,
                target_error_m=None,
                expected_landing_std_m=None,
                expected_survival_rate=None,
            )

        # Clamping: priority 1 preserves target direction (ray hit); priority 2 picks closest Euclidean boundary point.
        if best_ray_hit is not None:
            _, chosen_eidx, chosen_s = best_ray_hit
        else:
            chosen_eidx = 0
            chosen_s = 0.0
            best_d2 = float("inf")
            for eidx in range(len(mesh.edge_xy)):
                a = mesh.edge_xy[eidx, 0]
                b = mesh.edge_xy[eidx, 1]
                abx, aby = float(b[0] - a[0]), float(b[1] - a[1])
                ab2 = abx * abx + aby * aby
                s_val = (
                    float(np.clip(((tx - float(a[0])) * abx + (ty - float(a[1])) * aby) / ab2, 0.0, 1.0))
                    if ab2 > 1e-12
                    else 0.0
                )
                px = float(a[0]) + s_val * abx
                py = float(a[1]) + s_val * aby
                d2 = (tx - px) ** 2 + (ty - py) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    chosen_eidx = eidx
                    chosen_s = s_val

        e_xy = mesh.edge_xy[chosen_eidx]
        pred_x = float((1.0 - chosen_s) * e_xy[0, 0] + chosen_s * e_xy[1, 0])
        pred_y = float((1.0 - chosen_s) * e_xy[0, 1] + chosen_s * e_xy[1, 1])
        k_str = float(
            (1.0 - chosen_s) * mesh.edge_strength[chosen_eidx, 0] + chosen_s * mesh.edge_strength[chosen_eidx, 1]
        )
        k_ang = _wrap_deg(
            float((1.0 - chosen_s) * mesh.edge_angle[chosen_eidx, 0] + chosen_s * mesh.edge_angle[chosen_eidx, 1])
        )
        est_std = float((1.0 - chosen_s) * mesh.edge_std[chosen_eidx, 0] + chosen_s * mesh.edge_std[chosen_eidx, 1])
        est_surv = float((1.0 - chosen_s) * mesh.edge_surv[chosen_eidx, 0] + chosen_s * mesh.edge_surv[chosen_eidx, 1])
        return KickMappingResult(
            in_envelope=False,
            ball_in_workspace=True,
            clamped=True,
            clamp_reason=reason,
            kick_strength=k_str,
            kick_angle_deg=k_ang,
            predicted_rest_xy=(pred_x, pred_y),
            target_error_m=float(math.hypot(tx - pred_x, ty - pred_y)),
            expected_landing_std_m=est_std,
            expected_survival_rate=est_surv,
        )

    def map_kick(
        self,
        target_xy: tuple[float, float],
        ball_xy: tuple[float, float],
        *,
        clamp: bool = False,
    ) -> tuple[float, float] | None:
        """Map `(target_xy, ball_xy) -> (kick_strength, kick_angle_deg)`, or None if unreachable."""
        res = self.query(target_xy, ball_xy, clamp=clamp)
        if res.kick_strength is None or res.kick_angle_deg is None:
            return None
        return res.kick_strength, res.kick_angle_deg

    def for_ball(
        self,
        ball_xy: tuple[float, float],
        *,
        clamp: bool = False,
    ) -> Callable[[tuple[float, float]], tuple[float, float] | None]:
        """Curried lookup: `ball_xy -> (target_xy -> (kick_strength, kick_angle_deg) | None)`."""
        b_fixed = (float(ball_xy[0]), float(ball_xy[1]))

        def _map_for_target(target_xy: tuple[float, float]) -> tuple[float, float] | None:
            return self.map_kick(target_xy, b_fixed, clamp=clamp)

        return _map_for_target

    def evaluate_roundtrip_accuracy(self) -> dict[str, float | int | None]:
        """Measure inverse->forward roundtrip accuracy across all valid measured grid points."""
        str_errs: list[float] = []
        ang_errs: list[float] = []
        pos_errs: list[float] = []
        in_env_count = 0
        total_valid = 0

        for sl in self.slices:
            for pt in sl.points:
                if not pt.valid or pt.rest_pos_rel is None:
                    continue
                total_valid += 1
                res = self.query(pt.rest_pos_rel, sl.ball_pos_rel, clamp=False)
                if res.in_envelope and res.kick_strength is not None and res.kick_angle_deg is not None:
                    in_env_count += 1
                    str_errs.append(abs(res.kick_strength - pt.kick_strength))
                    ang_errs.append(abs(_wrap_deg(res.kick_angle_deg - pt.kick_angle_deg)))
                    fwd = self.forward(sl.ball_pos_rel, res.kick_strength, res.kick_angle_deg)
                    if fwd is not None:
                        pos_errs.append(math.hypot(fwd[0] - pt.rest_pos_rel[0], fwd[1] - pt.rest_pos_rel[1]))

        return {
            "total_valid_points": total_valid,
            "recovered_points": in_env_count,
            "recovery_rate": (in_env_count / total_valid) if total_valid > 0 else 0.0,
            "mean_strength_error": float(np.mean(str_errs)) if str_errs else None,
            "mean_angle_error_deg": float(np.mean(ang_errs)) if ang_errs else None,
            "mean_position_error_m": float(np.mean(pos_errs)) if pos_errs else None,
            "max_position_error_m": float(np.max(pos_errs)) if pos_errs else None,
        }

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": KICK_ENVELOPE_SCHEMA_VERSION,
            "criteria": self.criteria.to_dict(),
            "ball_xs": list(self.ball_xs),
            "ball_ys": list(self.ball_ys),
            "angles_deg": list(self.angles_deg),
            "strengths": list(self.strengths),
            "is_cyclic_angles": self._is_cyclic_angles,
            "metadata": self.metadata,
            "slices": [sl.to_dict() for sl in self.slices],
        }

    def save(self, output_path: Path) -> Path:
        """Atomically write `KickEnvelope` JSON to `output_path`."""
        from bitbots_rl_motion.evaluation.state import atomic_write_json

        return atomic_write_json(output_path, self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> KickEnvelope:
        version = data.get("schema_version")
        if version != KICK_ENVELOPE_SCHEMA_VERSION:
            raise ValueError(
                f"Unsupported kick_envelope schema_version {version!r} (expected {KICK_ENVELOPE_SCHEMA_VERSION})."
            )
        return cls(
            criteria=KickValidityCriteria.from_dict(data["criteria"]),
            ball_xs=[float(v) for v in data["ball_xs"]],
            ball_ys=[float(v) for v in data["ball_ys"]],
            angles_deg=[float(v) for v in data["angles_deg"]],
            strengths=[float(v) for v in data["strengths"]],
            slices=[BallPositionSlice.from_dict(s) for s in data["slices"]],
            metadata=data.get("metadata", {}),
        )

    @classmethod
    def load(cls, path: Path) -> KickEnvelope:
        """Load a `KickEnvelope` from a `kick_envelope.json` file."""
        raw = json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
        if not isinstance(raw, Mapping):
            raise ValueError(f"Kick envelope file {path} must contain a JSON object.")
        return cls.from_dict(raw)

    @classmethod
    def from_scenarios(
        cls,
        scenarios: Sequence[Any],
        *,
        criteria: KickValidityCriteria | None = None,
        metadata: Mapping[str, Any] | None = None,
    ) -> KickEnvelope:
        """Build a `KickEnvelope` from evaluated kick scenario summaries or `results.json` scenario dicts."""
        crit = criteria or KickValidityCriteria()
        by_ball: dict[tuple[float, float], dict[tuple[float, float], KickGridPoint]] = {}
        ball_xs: set[float] = set()
        ball_ys: set[float] = set()
        angles: set[float] = set()
        strengths: set[float] = set()

        for item in scenarios:
            rec = _extract_scenario_record(item)
            bx = _canon(rec["ball_pos_rel"][0])
            by = _canon(rec["ball_pos_rel"][1])
            ang = _canon(rec["kick_angle_deg"])
            st = _canon(rec["kick_strength"])

            ball_xs.add(bx)
            ball_ys.add(by)
            angles.add(ang)
            strengths.add(st)

            valid = crit.is_valid_point(
                survival_rate=rec["survival_rate"],
                kick_success_rate=rec["kick_success_rate"],
                rest_pos_rel=rec["rest_pos_rel"],
                rest_displacement=rec["rest_displacement"],
                landing_std_m=rec["landing_std_m"],
                acquisition_rate=rec["acquisition_rate"],
                abs_angle_error_deg=rec["abs_angle_error_deg"],
            )
            pt = KickGridPoint(
                kick_angle_deg=ang,
                kick_strength=st,
                valid=valid,
                rest_pos_rel=rec["rest_pos_rel"],
                rest_displacement=rec["rest_displacement"],
                landing_std_m=rec["landing_std_m"],
                survival_rate=rec["survival_rate"],
                kick_success_rate=rec["kick_success_rate"],
                acquisition_rate=rec["acquisition_rate"],
                peak_ball_speed=rec["peak_ball_speed"],
                launch_angle_deg=rec["launch_angle_deg"],
            )
            by_ball.setdefault((bx, by), {})[(ang, st)] = pt

        slices = [
            BallPositionSlice(
                ball_pos_rel=bkey,
                points=tuple(pts[ck] for ck in sorted(pts.keys())),
            )
            for bkey, pts in sorted(by_ball.items())
        ]
        return cls(
            criteria=crit,
            ball_xs=sorted(ball_xs),
            ball_ys=sorted(ball_ys),
            angles_deg=sorted(angles),
            strengths=sorted(strengths),
            slices=slices,
            metadata=metadata,
        )

    @classmethod
    def from_benchmark_result(
        cls,
        result: Any,
        *,
        criteria: KickValidityCriteria | None = None,
    ) -> KickEnvelope:
        """Build a `KickEnvelope` from either a `KickBenchmarkResult` or `VisionKickBenchmarkResult`."""
        is_vision = hasattr(result, "vision_config")
        meta: dict[str, Any] = {
            "kind": "kick_vision" if is_vision else "kick",
            "policy_type": result.kick_config.policy_type,
            "model_path": str(result.kick_config.model_path),
            "config_path": str(result.kick_config.config_path),
            "stance": result.stance.name,
            "trials_per_scenario": result.sweep_config.trials_per_scenario,
        }
        if is_vision:
            meta["head_mode"] = result.vision_config.head_mode
        return cls.from_scenarios(result.scenarios, criteria=criteria, metadata=meta)

    @classmethod
    def from_results_json(
        cls,
        results_json_path: Path,
        *,
        criteria: KickValidityCriteria | None = None,
    ) -> KickEnvelope:
        """Reconstruct a `KickEnvelope` from a saved `results.json` (from `measure_kick_range` or `measure_kick_system`)."""
        raw = json.loads(Path(results_json_path).expanduser().read_text(encoding="utf-8"))
        if not isinstance(raw, Mapping) or "scenarios" not in raw:
            raise ValueError(f"Invalid kick results JSON: {results_json_path}")
        meta = dict(raw.get("metadata", {}))
        if "vision_config" in raw:
            meta["head_mode"] = raw["vision_config"].get("head_mode")
        return cls.from_scenarios(raw["scenarios"], criteria=criteria, metadata=meta)
