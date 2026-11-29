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
