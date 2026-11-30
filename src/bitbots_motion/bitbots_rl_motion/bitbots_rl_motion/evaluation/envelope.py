"""Valid walk velocity envelope representation and priority-based clamping for joystick/teleop control.

This module intentionally has no ROS or MuJoCo dependencies so downstream nodes such as
`bitbots_teleop` can load a measured `walk_envelope.json` directly and clamp `(theta, x, y)`
commands at high control rates.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

ENVELOPE_FILENAME = "walk_envelope.json"
ENVELOPE_SCHEMA_VERSION = 1


@dataclass(frozen=True)
class ValidityCriteria:
    """Criteria defining when a commanded cmd_vel is valid (no fall + actual tracks commanded).

    A sample is valid iff:
      1. `survival_rate >= min_survival_rate` (default 1.0: every trial stayed upright),
      2. `actual_vel` is available,
      3. `hypot(act_vx - cmd_vx, act_vy - cmd_vy) <= linear_atol + linear_rtol * hypot(cmd_vx, cmd_vy)`,
      4. `abs(act_vtheta - cmd_vtheta) <= angular_atol + angular_rtol * abs(cmd_vtheta)`.
    """

    linear_atol: float = 0.20
    linear_rtol: float = 0.20
    angular_atol: float = 0.25
    angular_rtol: float = 0.20
    min_survival_rate: float = 1.0

    def __post_init__(self) -> None:
        if self.linear_atol < 0.0 or self.linear_rtol < 0.0:
            raise ValueError("Linear validity tolerances must be >= 0.")
        if self.angular_atol < 0.0 or self.angular_rtol < 0.0:
            raise ValueError("Angular validity tolerances must be >= 0.")
        if not (0.0 < self.min_survival_rate <= 1.0):
            raise ValueError(f"min_survival_rate must be in (0, 1], got {self.min_survival_rate}.")

    @staticmethod
    def linear_error(
        cmd_vel: tuple[float, float, float],
        actual_vel: tuple[float, float, float],
    ) -> float:
        return math.hypot(actual_vel[0] - cmd_vel[0], actual_vel[1] - cmd_vel[1])

    @staticmethod
    def angular_error(
        cmd_vel: tuple[float, float, float],
        actual_vel: tuple[float, float, float],
    ) -> float:
        return abs(actual_vel[2] - cmd_vel[2])

    def linear_tolerance(self, cmd_vel: tuple[float, float, float]) -> float:
        return self.linear_atol + self.linear_rtol * math.hypot(cmd_vel[0], cmd_vel[1])

    def angular_tolerance(self, cmd_vel: tuple[float, float, float]) -> float:
        return self.angular_atol + self.angular_rtol * abs(cmd_vel[2])

    def is_valid(
        self,
        cmd_vel: tuple[float, float, float],
        actual_vel: tuple[float, float, float] | None,
        survival_rate: float,
    ) -> bool:
        if survival_rate + 1e-12 < self.min_survival_rate:
            return False
        if actual_vel is None:
            return False
        lin_err = self.linear_error(cmd_vel, actual_vel)
        ang_err = self.angular_error(cmd_vel, actual_vel)
        return lin_err <= self.linear_tolerance(cmd_vel) and ang_err <= self.angular_tolerance(cmd_vel)

    def to_dict(self) -> dict[str, float]:
        return {
            "linear_atol": float(self.linear_atol),
            "linear_rtol": float(self.linear_rtol),
            "angular_atol": float(self.angular_atol),
            "angular_rtol": float(self.angular_rtol),
            "min_survival_rate": float(self.min_survival_rate),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> ValidityCriteria:
        return cls(
            linear_atol=float(data["linear_atol"]),
            linear_rtol=float(data["linear_rtol"]),
            angular_atol=float(data["angular_atol"]),
            angular_rtol=float(data["angular_rtol"]),
            min_survival_rate=float(data["min_survival_rate"]),
        )


@dataclass(frozen=True)
class ThetaSlice:
    """Valid translational (vx, vy) polar boundary measured at a fixed yaw rate `theta` (rad/s)."""

    theta: float
    origin_valid: bool
    angles_rad: tuple[float, ...]
    radii: tuple[float, ...]

    def __post_init__(self) -> None:
        if len(self.angles_rad) != len(self.radii):
            raise ValueError("angles_rad and radii must have the same length.")
        if not self.angles_rad:
            raise ValueError("ThetaSlice must contain at least one angle/radius entry.")
        if any(r < 0.0 for r in self.radii):
            raise ValueError("ThetaSlice radii must be >= 0.")
        # Ensure angles are normalized into [0, 2*pi) and strictly sorted.
        pairs = sorted(((a % (2.0 * math.pi)), float(r)) for a, r in zip(self.angles_rad, self.radii))
        object.__setattr__(self, "angles_rad", tuple(p[0] for p in pairs))
        object.__setattr__(self, "radii", tuple(p[1] for p in pairs))

    def max_speed_at(self, angle_rad: float) -> float:
        """Interpolate valid linear speed at heading `angle_rad` in this theta slice."""
        if not self.origin_valid:
            return 0.0
        n = len(self.angles_rad)
        if n == 1:
            return self.radii[0]

        phi = angle_rad % (2.0 * math.pi)
        two_pi = 2.0 * math.pi

        # Locate bracketing measured angles with cyclic wraparound across 2*pi -> 0.
        for i in range(n):
            a0 = self.angles_rad[i]
            r0 = self.radii[i]
            if i + 1 < n:
                a1 = self.angles_rad[i + 1]
                r1 = self.radii[i + 1]
            else:
                a1 = self.angles_rad[0] + two_pi
                r1 = self.radii[0]

            phi_adj = phi + two_pi if phi < self.angles_rad[0] else phi
            if a0 <= phi_adj <= a1:
                span = a1 - a0
                if span <= 1e-12:
                    return min(r0, r1)
                t = (phi_adj - a0) / span
                return (1.0 - t) * r0 + t * r1

        return self.radii[0]

    def to_dict(self) -> dict[str, Any]:
        return {
            "theta": float(self.theta),
            "origin_valid": bool(self.origin_valid),
            "angles_deg": [math.degrees(a) for a in self.angles_rad],
            "radii": [float(r) for r in self.radii],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> ThetaSlice:
        angles = tuple(math.radians(float(a)) for a in data["angles_deg"])
        radii = tuple(float(r) for r in data["radii"])
        return cls(
            theta=float(data["theta"]),
            origin_valid=bool(data["origin_valid"]),
            angles_rad=angles,
            radii=radii,
        )


def _continuous_valid_magnitude(samples: list[dict[str, Any]], validity: ValidityCriteria) -> tuple[bool, float]:
    """Return `(origin_valid, max_valid_magnitude)` from sorted sample dicts of a ray."""
    ordered = sorted(samples, key=lambda s: float(s["magnitude"]))
    if not ordered:
        return False, 0.0

    origin_valid = False
    max_valid = 0.0
    for idx, sample in enumerate(ordered):
        cmd_raw = sample["cmd_vel"]
        cmd = (float(cmd_raw[0]), float(cmd_raw[1]), float(cmd_raw[2]))
        act_raw = sample.get("actual_vel")
        act = None if act_raw is None else (float(act_raw[0]), float(act_raw[1]), float(act_raw[2]))
        surv = float(sample.get("survival_rate", 1.0 if sample.get("survived") else 0.0))
        ok = validity.is_valid(cmd, act, surv)
        mag = float(sample["magnitude"])
        if idx == 0 and abs(mag) < 1e-9:
            origin_valid = ok
            if not ok:
                return False, 0.0
            max_valid = 0.0
        else:
            if not ok:
                break
            max_valid = mag
    return origin_valid, max_valid


class WalkEnvelope:
    """Valid 3D `(theta, x, y)` walk velocity envelope with rotation-first clamping.

    Provides `clamp(theta, x, y)` and curried `for_theta(theta)(x, y)` implementing
    `theta -> (x, y) -> (theta, x, y)`:
      1. Clamps `theta` to `[theta_min, theta_max]` (rotation has highest priority).
      2. Preserves the translational direction `atan2(y, x)` while clamping `hypot(x, y)`
         to the largest valid speed `max_linear_speed(clamped_theta, atan2(y, x))`.
    """

    def __init__(
        self,
        theta_min: float,
        theta_max: float,
        slices: tuple[ThetaSlice, ...] | list[ThetaSlice],
        validity_criteria: ValidityCriteria | None = None,
        metadata: dict[str, Any] | None = None,
    ) -> None:
        if theta_min > theta_max:
            raise ValueError(f"theta_min ({theta_min}) must be <= theta_max ({theta_max}).")
        if not slices:
            raise ValueError("WalkEnvelope requires at least one ThetaSlice.")
        self.theta_min = float(theta_min)
        self.theta_max = float(theta_max)
        self.slices: tuple[ThetaSlice, ...] = tuple(sorted(slices, key=lambda s: s.theta))
        self.validity_criteria = validity_criteria or ValidityCriteria()
        self.metadata: dict[str, Any] = dict(metadata or {})

    def clamp_theta(self, theta: float) -> float:
        """Clamp yaw velocity into `[theta_min, theta_max]`."""
        return float(min(max(float(theta), self.theta_min), self.theta_max))

    def max_linear_speed(self, theta: float, angle_rad: float) -> float:
        """Interpolate the valid translational speed bound at yaw rate `theta` and heading `angle_rad`."""
        theta_c = self.clamp_theta(theta)
        n = len(self.slices)
        if n == 1:
            return self.slices[0].max_speed_at(angle_rad)

        if theta_c <= self.slices[0].theta:
            return self.slices[0].max_speed_at(angle_rad)
        if theta_c >= self.slices[-1].theta:
            return self.slices[-1].max_speed_at(angle_rad)

        for i in range(n - 1):
            s0 = self.slices[i]
            s1 = self.slices[i + 1]
            if s0.theta <= theta_c <= s1.theta:
                span = s1.theta - s0.theta
                if span <= 1e-12:
                    return min(s0.max_speed_at(angle_rad), s1.max_speed_at(angle_rad))
                alpha = (theta_c - s0.theta) / span
                return (1.0 - alpha) * s0.max_speed_at(angle_rad) + alpha * s1.max_speed_at(angle_rad)

        return 0.0

    def clamp(
        self,
        theta: float,
        x: float,
        y: float,
        *,
        safety_margin: float = 1.0,
    ) -> tuple[float, float, float]:
        """Clamp `(theta, x, y)` into the valid envelope, prioritizing rotation then move direction."""
        if not (0.0 < safety_margin <= 1.0):
            raise ValueError(f"safety_margin must be in (0, 1], got {safety_margin}.")

        theta_c = self.clamp_theta(theta)
        # Scale rotation range by safety_margin while keeping 0 inside the range.
        theta_lo = self.theta_min * safety_margin
        theta_hi = self.theta_max * safety_margin
        theta_c = float(min(max(theta_c, theta_lo), theta_hi))

        speed = math.hypot(x, y)
        if speed <= 1e-12:
            return (theta_c, 0.0, 0.0)

        phi = math.atan2(y, x)
        r_max = self.max_linear_speed(theta_c, phi) * safety_margin
        if speed <= r_max:
            return (theta_c, float(x), float(y))
        scale = r_max / speed
        return (theta_c, float(x * scale), float(y * scale))

    def for_theta(
        self,
        theta: float,
        *,
        safety_margin: float = 1.0,
    ) -> Callable[[float, float], tuple[float, float, float]]:
        """Curried form `theta -> (x, y) -> (clamped_theta, clamped_x, clamped_y)`."""
        if not (0.0 < safety_margin <= 1.0):
            raise ValueError(f"safety_margin must be in (0, 1], got {safety_margin}.")

        theta_lo = self.theta_min * safety_margin
        theta_hi = self.theta_max * safety_margin
        theta_c = float(min(max(float(theta), theta_lo), theta_hi))

        def _clamp_xy(x: float, y: float) -> tuple[float, float, float]:
            speed = math.hypot(x, y)
            if speed <= 1e-12:
                return (theta_c, 0.0, 0.0)
            r_max = self.max_linear_speed(theta_c, math.atan2(y, x)) * safety_margin
            if speed <= r_max:
                return (theta_c, float(x), float(y))
            scale = r_max / speed
            return (theta_c, float(x * scale), float(y * scale))

        return _clamp_xy

    def map_joystick(
        self,
        joy_theta: float,
        joy_x: float,
        joy_y: float,
        *,
        safety_margin: float = 1.0,
    ) -> tuple[float, float, float]:
        """Map normalized joystick axes in `[-1, 1]` to valid physical `(theta, x, y)` velocities.

        `joy_theta` maps linearly across `[theta_min, theta_max]` (rotation prioritized).
        `(joy_x, joy_y)` is clamped to the unit disk and scaled to `r_max(theta, atan2(joy_y, joy_x))`.
        """
        if not (0.0 < safety_margin <= 1.0):
            raise ValueError(f"safety_margin must be in (0, 1], got {safety_margin}.")

        jt = max(-1.0, min(1.0, float(joy_theta)))
        theta = (jt * self.theta_max if jt >= 0.0 else (-jt) * self.theta_min) * safety_margin

        mag = math.hypot(joy_x, joy_y)
        if mag <= 1e-12:
            return (float(theta), 0.0, 0.0)
        frac = min(1.0, mag)
        phi = math.atan2(joy_y, joy_x)
        r = frac * self.max_linear_speed(theta, phi) * safety_margin
        return (float(theta), float(r * math.cos(phi)), float(r * math.sin(phi)))

    def is_within_envelope(self, theta: float, x: float, y: float, *, tol: float = 1e-9) -> bool:
        """Return True if `(theta, x, y)` lies inside the valid envelope."""
        if theta < self.theta_min - tol or theta > self.theta_max + tol:
            return False
        speed = math.hypot(x, y)
        if speed <= tol:
            return True
        return speed <= self.max_linear_speed(theta, math.atan2(y, x)) + tol

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": ENVELOPE_SCHEMA_VERSION,
            "theta_min": float(self.theta_min),
            "theta_max": float(self.theta_max),
            "validity_criteria": self.validity_criteria.to_dict(),
            "metadata": self.metadata,
            "slices": [s.to_dict() for s in self.slices],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> WalkEnvelope:
        version = data.get("schema_version")
        if version != ENVELOPE_SCHEMA_VERSION:
            raise ValueError(
                f"Unsupported walk envelope schema_version {version!r} (expected {ENVELOPE_SCHEMA_VERSION})."
            )
        return cls(
            theta_min=float(data["theta_min"]),
            theta_max=float(data["theta_max"]),
            slices=[ThetaSlice.from_dict(s) for s in data["slices"]],
            validity_criteria=ValidityCriteria.from_dict(data["validity_criteria"]),
            metadata=dict(data.get("metadata", {})),
        )

    def save(self, path: Path) -> Path:
        """Atomically save this WalkEnvelope to JSON."""
        from bitbots_rl_motion.evaluation.state import atomic_write_json

        return atomic_write_json(path, self.to_dict())

    @classmethod
    def load(cls, path: Path) -> WalkEnvelope:
        """Load a WalkEnvelope from a JSON file."""
        resolved = path.expanduser().resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"Walk envelope file not found: {resolved}")
        raw = json.loads(resolved.read_text(encoding="utf-8"))
        return cls.from_dict(raw)

    @classmethod
    def from_results_dict(
        cls,
        results_dict: dict[str, Any],
        validity: ValidityCriteria | None = None,
    ) -> WalkEnvelope:
        """Construct a WalkEnvelope from a walk evaluation `results.json` dictionary."""
        if validity is None:
            vc_raw = results_dict.get("sweep_config", {}).get("validity_criteria")
            validity = ValidityCriteria.from_dict(vc_raw) if isinstance(vc_raw, dict) else ValidityCriteria()

        rays = results_dict.get("rays", [])
        if not rays:
            raise ValueError("Cannot build WalkEnvelope: results contain no rays.")

        # Group planar translational rays by their slice origin z (fixed theta).
        planar_by_theta: dict[float, list[tuple[float, bool, float]]] = {}
        pure_pos_theta: float | None = None
        pure_neg_theta: float | None = None

        for ray_entry in rays:
            origin = ray_entry.get("origin", [0.0, 0.0, 0.0])
            direction = ray_entry["direction"]
            samples = ray_entry.get("samples", [])
            ox, oy, oz = float(origin[0]), float(origin[1]), float(origin[2])
            dx, dy, dz = float(direction[0]), float(direction[1]), float(direction[2])

            origin_valid, max_valid = _continuous_valid_magnitude(samples, validity)

            # Pure rotation rays from origin (0, 0, 0).
            if abs(ox) < 1e-9 and abs(oy) < 1e-9 and abs(oz) < 1e-9 and abs(dx) < 1e-9 and abs(dy) < 1e-9:
                if dz > 0.0:
                    pure_pos_theta = max_valid
                elif dz < 0.0:
                    pure_neg_theta = -max_valid
                continue

            # Planar translational rays anchored at (0, 0, oz).
            if abs(ox) < 1e-9 and abs(oy) < 1e-9 and abs(dz) < 1e-9 and math.hypot(dx, dy) > 1e-9:
                theta_key = round(oz, 6)
                angle_rad = math.atan2(dy, dx) % (2.0 * math.pi)
                planar_by_theta.setdefault(theta_key, []).append((angle_rad, origin_valid, max_valid))

        if not planar_by_theta:
            raise ValueError("Cannot build WalkEnvelope: results contain no planar (vx, vy) rays.")

        raw_slices: list[ThetaSlice] = []
        for theta_val in sorted(planar_by_theta):
            entries = planar_by_theta[theta_val]
            # Slice origin is valid if all rays in the slice agree (they share the same origin sample).
            origin_ok = all(e[1] for e in entries)
            angles = tuple(e[0] for e in entries)
            radii = tuple(e[2] if origin_ok else 0.0 for e in entries)
            raw_slices.append(ThetaSlice(theta=theta_val, origin_valid=origin_ok, angles_rad=angles, radii=radii))

        valid_slice_thetas = [s.theta for s in raw_slices if s.origin_valid]
        if pure_pos_theta is not None:
            theta_max = max(0.0, pure_pos_theta)
        else:
            theta_max = max([0.0, *valid_slice_thetas])

        if pure_neg_theta is not None:
            theta_min = min(0.0, pure_neg_theta)
        else:
            theta_min = min([0.0, *valid_slice_thetas])

        # Keep measured slices that bracket [theta_min, theta_max]; if pure rotation extends slightly
        # beyond the outermost measured slice, append conservative zero-radius endpoint slices so
        # interpolation inside [theta_min, theta_max] smoothly tapers to pure rotation at the boundary.
        slices: list[ThetaSlice] = [s for s in raw_slices if theta_min - 1e-6 <= s.theta <= theta_max + 1e-6]
        if not slices:
            # Fallback to the slice closest to 0.
            slices = [min(raw_slices, key=lambda s: abs(s.theta))]

        ref_angles = slices[0].angles_rad
        if slices[0].theta > theta_min + 1e-6:
            slices.insert(
                0,
                ThetaSlice(
                    theta=theta_min,
                    origin_valid=True,
                    angles_rad=ref_angles,
                    radii=tuple(0.0 for _ in ref_angles),
                ),
            )
        if slices[-1].theta < theta_max - 1e-6:
            slices.append(
                ThetaSlice(
                    theta=theta_max,
                    origin_valid=True,
                    angles_rad=ref_angles,
                    radii=tuple(0.0 for _ in ref_angles),
                ),
            )

        meta = dict(results_dict.get("metadata", {}))
        meta["stance"] = results_dict.get("stance", {})
        return cls(
            theta_min=theta_min,
            theta_max=theta_max,
            slices=slices,
            validity_criteria=validity,
            metadata=meta,
        )

    @classmethod
    def from_results_json(
        cls,
        results_json_path: Path,
        validity: ValidityCriteria | None = None,
    ) -> WalkEnvelope:
        """Load a walk evaluation `results.json` and build a WalkEnvelope from it."""
        resolved = results_json_path.expanduser().resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"Walk results file not found: {resolved}")
        data = json.loads(resolved.read_text(encoding="utf-8"))
        return cls.from_results_dict(data, validity=validity)


@dataclass(frozen=True)
class TeleopEnvelopeParams:
    """Four-parameter turn-coupled elliptical envelope for `bitbots_teleop` (`joy_node.py`).

    Defines the valid command region:
      `|theta| <= w_max`
      `hypot(x / vx_max, y / vy_max) <= max(0, 1 - turn_coupling * |theta| / w_max)`
    """

    vx_max: float
    vy_max: float
    w_max: float
    turn_coupling: float
    rmse: float
    max_overshoot: float
    mean_radius_coverage: float
    volume_coverage: float

    def max_speed_at(self, theta: float, angle_rad: float) -> float:
        """Return the elliptical translational speed limit at yaw rate `theta` and heading `angle_rad`."""
        if self.w_max <= 0.0:
            if abs(theta) > 1e-9:
                return 0.0
            scale = 1.0
        else:
            if abs(theta) > self.w_max + 1e-9:
                return 0.0
            scale = max(0.0, 1.0 - self.turn_coupling * abs(theta) / self.w_max)
        if scale <= 0.0 or self.vx_max <= 0.0 or self.vy_max <= 0.0:
            return 0.0
        denom = math.hypot(math.cos(angle_rad) / self.vx_max, math.sin(angle_rad) / self.vy_max)
        return scale / denom if denom > 1e-12 else 0.0

    def clamp(self, theta: float, x: float, y: float) -> tuple[float, float, float]:
        """Clamp `(theta, x, y)` using rotation-first turn-coupled ellipse clamping."""
        if self.w_max <= 0.0:
            theta_c = 0.0
            scale = 1.0
        else:
            theta_c = max(-self.w_max, min(self.w_max, float(theta)))
            scale = max(0.0, 1.0 - self.turn_coupling * abs(theta_c) / self.w_max)

        x_c = 0.0 if self.vx_max <= 0.0 else float(x)
        y_c = 0.0 if self.vy_max <= 0.0 else float(y)
        norm_x = 0.0 if self.vx_max <= 0.0 else x_c / self.vx_max
        norm_y = 0.0 if self.vy_max <= 0.0 else y_c / self.vy_max
        elliptical_norm = math.hypot(norm_x, norm_y)
        if elliptical_norm > scale:
            if scale == 0.0:
                return (float(theta_c), 0.0, 0.0)
            factor = scale / elliptical_norm
            x_c *= factor
            y_c *= factor
        return (float(theta_c), float(x_c), float(y_c))

    def to_dict(self) -> dict[str, float]:
        return {
            "vx_max": float(self.vx_max),
            "vy_max": float(self.vy_max),
            "w_max": float(self.w_max),
            "turn_coupling": float(self.turn_coupling),
            "rmse": float(self.rmse),
            "max_overshoot": float(self.max_overshoot),
            "mean_radius_coverage": float(self.mean_radius_coverage),
            "volume_coverage": float(self.volume_coverage),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> TeleopEnvelopeParams:
        return cls(
            vx_max=float(data["vx_max"]),
            vy_max=float(data["vy_max"]),
            w_max=float(data["w_max"]),
            turn_coupling=float(data["turn_coupling"]),
            rmse=float(data["rmse"]),
            max_overshoot=float(data["max_overshoot"]),
            mean_radius_coverage=float(data["mean_radius_coverage"]),
            volume_coverage=float(data["volume_coverage"]),
        )


@dataclass(frozen=True)
class TeleopEnvelopeFit:
    """Inscribed (100% valid) and soft best-fit teleop parameters for a measured WalkEnvelope."""

    inscribed: TeleopEnvelopeParams
    best_fit: TeleopEnvelopeParams
    num_slices: int
    num_points: int

    def to_dict(self) -> dict[str, Any]:
        return {
            "model": "ellipse_linear_turn_coupling",
            "inscribed": self.inscribed.to_dict(),
            "best_fit": self.best_fit.to_dict(),
            "num_slices": int(self.num_slices),
            "num_points": int(self.num_points),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> TeleopEnvelopeFit:
        return cls(
            inscribed=TeleopEnvelopeParams.from_dict(data["inscribed"]),
            best_fit=TeleopEnvelopeParams.from_dict(data["best_fit"]),
            num_slices=int(data["num_slices"]),
            num_points=int(data["num_points"]),
        )


def _evaluate_teleop_fit_metrics(
    vx_max: float,
    vy_max: float,
    w_max: float,
    turn_coupling: float,
    thetas: list[float],
    cos_a: list[float],
    sin_a: list[float],
    radii: list[float],
) -> TeleopEnvelopeParams:
    sq_err_sum = 0.0
    max_over = -math.inf
    rad_ratio_sum = 0.0
    clipped_area_sum = 0.0
    meas_area_sum = 0.0
    valid_rad_count = 0

    for th, cx, sy, r in zip(thetas, cos_a, sin_a, radii):
        if vx_max <= 0.0 or vy_max <= 0.0:
            pred = 0.0
        elif w_max <= 0.0:
            pred = (1.0 / math.hypot(cx / vx_max, sy / vy_max)) if abs(th) <= 1e-9 else 0.0
        elif abs(th) > w_max + 1e-9:
            pred = 0.0
        else:
            scale = max(0.0, 1.0 - turn_coupling * abs(th) / w_max)
            denom = math.hypot(cx / vx_max, sy / vy_max)
            pred = scale / denom if denom > 1e-12 else 0.0
        diff = pred - r
        sq_err_sum += diff * diff
        if diff > max_over:
            max_over = diff
        if r > 1e-9:
            rad_ratio_sum += min(pred, r) / r
            valid_rad_count += 1
        clipped = min(pred, r)
        clipped_area_sum += clipped * clipped
        meas_area_sum += r * r

    n = len(radii)
    rmse = math.sqrt(sq_err_sum / n) if n else 0.0
    mean_rad_cov = (rad_ratio_sum / valid_rad_count) if valid_rad_count else 0.0
    vol_cov = (clipped_area_sum / meas_area_sum) if meas_area_sum > 1e-12 else 0.0

    return TeleopEnvelopeParams(
        vx_max=float(vx_max),
        vy_max=float(vy_max),
        w_max=float(w_max),
        turn_coupling=float(turn_coupling),
        rmse=float(rmse),
        max_overshoot=float(max_over if math.isfinite(max_over) else 0.0),
        mean_radius_coverage=float(mean_rad_cov),
        volume_coverage=float(vol_cov),
    )


def fit_teleop_envelope(
    envelope: WalkEnvelope,
    *,
    w_max: float | None = None,
    overshoot_weight: float = 3.0,
) -> TeleopEnvelopeFit:
    """Fit 4-parameter turn-coupled ellipse parameters (`vx_max`, `vy_max`, `w_max`, `turn_coupling`).

    Produces both:
      - `inscribed`: largest volume ellipse strictly inside (`<=`) every measured valid boundary point.
      - `best_fit`: asymmetric L2 fit (penalizing overshoot by `overshoot_weight`) balancing coverage and fidelity.
    """
    if overshoot_weight <= 0.0:
        raise ValueError(f"overshoot_weight must be > 0, got {overshoot_weight}.")

    measured_slices = [s for s in envelope.slices if s.origin_valid and any(r > 0.0 for r in s.radii)]
    if not measured_slices:
        raise ValueError("Cannot fit teleop envelope: no valid slices with positive radii.")

    if w_max is not None:
        if w_max < 0.0 or not math.isfinite(w_max):
            raise ValueError(f"w_max must be finite and >= 0, got {w_max}.")
        resolved_w_max = float(w_max)
        fit_slices = [s for s in measured_slices if abs(s.theta) <= resolved_w_max + 1e-9]
        if not fit_slices:
            raise ValueError(f"No valid slices fall within |theta| <= {resolved_w_max}.")
    else:
        # The teleop ellipse is symmetric in +-theta, so bound w_max to the symmetric valid yaw limit.
        sym_yaw_limit = min(abs(envelope.theta_min), abs(envelope.theta_max))
        sym_slices = [s for s in measured_slices if abs(s.theta) <= sym_yaw_limit + 1e-9]
        fit_slices = sym_slices if sym_slices else measured_slices
        max_slice_theta = max(abs(s.theta) for s in fit_slices)
        if max_slice_theta > 1e-9:
            resolved_w_max = float(max_slice_theta)
        else:
            # Single-slice (theta=0) envelope: use measured symmetric pure yaw limit if available.
            resolved_w_max = float(sym_yaw_limit)

    thetas: list[float] = []
    cos_a: list[float] = []
    sin_a: list[float] = []
    radii: list[float] = []
    for sl in fit_slices:
        for ang, rad in zip(sl.angles_rad, sl.radii):
            thetas.append(sl.theta)
            cos_a.append(math.cos(ang))
            sin_a.append(math.sin(ang))
            radii.append(rad)

    ry_candidates = [0.35 + i * (1.85 / 37) for i in range(38)]

    def _fit_inscribed_for_w(w_cand: float) -> tuple[float, float, float, float]:
        """Return `(inscribed_vol, vx_max, ry, turn_coupling)` for candidate `w_cand`."""
        sub_idx = [i for i, t in enumerate(thetas) if abs(t) <= w_cand + 1e-9]
        if not sub_idx:
            return (-1.0, 0.0, 1.0, 0.0)
        sub_thetas = [thetas[i] for i in sub_idx]
        sub_cos = [cos_a[i] for i in sub_idx]
        sub_sin = [sin_a[i] for i in sub_idx]
        sub_radii = [radii[i] for i in sub_idx]

        multi_th = len({round(t, 6) for t in sub_thetas}) >= 2 and w_cand > 1e-9
        sub_norm = [abs(t) / w_cand if w_cand > 1e-9 else 0.0 for t in sub_thetas]
        c_list = [i * (1.0 / 50) for i in range(51)] if multi_th else [0.0]

        def _score(ry: float, coupling: float) -> tuple[float, float]:
            inv_ry = 1.0 / ry
            sh = [
                max(0.0, 1.0 - coupling * tn) / math.hypot(cx, sy * inv_ry)
                for tn, cx, sy in zip(sub_norm, sub_cos, sub_sin)
            ]
            vx_bound = math.inf
            for r, s_val in zip(sub_radii, sh):
                if s_val > 1e-12:
                    ratio = r / s_val
                    if ratio < vx_bound:
                        vx_bound = ratio
            if not math.isfinite(vx_bound) or vx_bound <= 0.0:
                return (-1.0, 0.0)
            vol = sum((vx_bound * s_val) ** 2 for s_val in sh)
            return (vol, vx_bound)

        best_score = -1.0
        best_ry = 1.0
        best_c = 0.0
        best_vx = 0.0
        for ry in ry_candidates:
            for c in c_list:
                sc, vx_v = _score(ry, c)
                if sc > best_score:
                    best_score = sc
                    best_ry = ry
                    best_c = c
                    best_vx = vx_v

        if best_vx <= 0.0:
            return (-1.0, 0.0, 1.0, 0.0)

        ry_step = 0.05
        c_step = 0.02 if multi_th else 0.0
        for _ in range(6):
            ry_grid = [max(0.2, min(3.0, best_ry + k * ry_step)) for k in range(-3, 4)]
            c_grid = [max(0.0, min(1.0, best_c + k * c_step)) for k in range(-3, 4)] if multi_th else [0.0]
            for ry in ry_grid:
                for c in c_grid:
                    sc, vx_v = _score(ry, c)
                    if sc > best_score:
                        best_score = sc
                        best_ry = ry
                        best_c = c
                        best_vx = vx_v
            ry_step *= 0.35
            c_step *= 0.35

        return (best_score, best_vx, best_ry, best_c)

    # --- 1. Strictly inscribed fit: maximize sum((vx * shape_i)^2) s.t. vx * shape_i <= r_i ---
    inscribed_w = resolved_w_max
    best_in_score, best_in_vx, best_in_ry, best_in_c = _fit_inscribed_for_w(resolved_w_max)

    # If an outer slice inside resolved_w_max has a zero-radius ray (blocking any positive
    # inscribed fit at full w_max) and w_max was not explicitly pinned, shrink inscribed w_max
    # across the smaller measured |theta| levels to find the largest strictly-inscribed envelope.
    if best_in_vx <= 0.0 and w_max is None:
        smaller_ws = sorted({round(abs(t), 6) for t in thetas if abs(t) < resolved_w_max - 1e-9}, reverse=True)
        for w_cand in smaller_ws:
            sc, vx_v, ry_v, c_v = _fit_inscribed_for_w(w_cand)
            if sc > best_in_score and vx_v > 0.0:
                best_in_score = sc
                best_in_vx = vx_v
                best_in_ry = ry_v
                best_in_c = c_v
                inscribed_w = w_cand

    inscribed_params = _evaluate_teleop_fit_metrics(
        vx_max=best_in_vx,
        vy_max=best_in_vx * best_in_ry,
        w_max=inscribed_w,
        turn_coupling=best_in_c,
        thetas=thetas,
        cos_a=cos_a,
        sin_a=sin_a,
        radii=radii,
    )

    # --- 2. Asymmetric-L2 soft best fit (penalizes overshoot more than undershoot) ---
    has_multiple_thetas = len({round(t, 6) for t in thetas}) >= 2 and resolved_w_max > 1e-9
    abs_th_norm = [abs(t) / resolved_w_max if resolved_w_max > 1e-9 else 0.0 for t in thetas]
    c_candidates = [i * (1.0 / 50) for i in range(51)] if has_multiple_thetas else [0.0]

    def _shape_values(ry: float, coupling: float) -> list[float]:
        inv_ry = 1.0 / ry
        return [
            max(0.0, 1.0 - coupling * tn) / math.hypot(cx, sy * inv_ry) for tn, cx, sy in zip(abs_th_norm, cos_a, sin_a)
        ]

    def _soft_loss(ry: float, coupling: float) -> tuple[float, float]:
        sh = _shape_values(ry, coupling)
        denom0 = sum(s_val * s_val for s_val in sh)
        if denom0 <= 1e-12:
            return (math.inf, 0.0)
        vx = sum(r * s_val for r, s_val in zip(radii, sh)) / denom0
        # Iteratively reweighted least squares converges in ~5 iterations for 1D piecewise-quadratic loss.
        for _ in range(6):
            num = 0.0
            den = 0.0
            for r, s_val in zip(radii, sh):
                w = overshoot_weight if (vx * s_val > r) else 1.0
                num += w * r * s_val
                den += w * s_val * s_val
            if den <= 1e-12:
                return (math.inf, 0.0)
            vx = max(0.0, num / den)
        loss = 0.0
        for r, s_val in zip(radii, sh):
            diff = vx * s_val - r
            w = overshoot_weight if diff > 0.0 else 1.0
            loss += w * diff * diff
        return (loss, vx)

    best_soft_loss = math.inf
    best_soft_ry = 1.0
    best_soft_c = 0.0
    best_soft_vx = 0.0
    for ry in ry_candidates:
        for c in c_candidates:
            loss_val, vx_val = _soft_loss(ry, c)
            if loss_val < best_soft_loss:
                best_soft_loss = loss_val
                best_soft_ry = ry
                best_soft_c = c
                best_soft_vx = vx_val

    ry_step = 0.05
    c_step = 0.02 if has_multiple_thetas else 0.0
    for _ in range(6):
        ry_grid = [max(0.2, min(3.0, best_soft_ry + k * ry_step)) for k in range(-3, 4)]
        c_grid = [max(0.0, min(1.0, best_soft_c + k * c_step)) for k in range(-3, 4)] if has_multiple_thetas else [0.0]
        for ry in ry_grid:
            for c in c_grid:
                loss_val, vx_val = _soft_loss(ry, c)
                if loss_val < best_soft_loss:
                    best_soft_loss = loss_val
                    best_soft_ry = ry
                    best_soft_c = c
                    best_soft_vx = vx_val
        ry_step *= 0.35
        c_step *= 0.35

    best_fit_params = _evaluate_teleop_fit_metrics(
        vx_max=best_soft_vx,
        vy_max=best_soft_vx * best_soft_ry,
        w_max=resolved_w_max,
        turn_coupling=best_soft_c,
        thetas=thetas,
        cos_a=cos_a,
        sin_a=sin_a,
        radii=radii,
    )

    return TeleopEnvelopeFit(
        inscribed=inscribed_params,
        best_fit=best_fit_params,
        num_slices=len(fit_slices),
        num_points=len(radii),
    )
