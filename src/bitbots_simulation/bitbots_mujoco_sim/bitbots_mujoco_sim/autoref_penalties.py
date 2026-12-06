"""Simulator-side automatic referee penalty detectors using rich MuJoCo physics state."""

from dataclasses import dataclass, field
from enum import Enum, IntFlag
from typing import Any

from game_controller import Command, FieldDimensions, Side

from bitbots_mujoco_sim.autoref import Autoref, GameStateSnapshot

# Orientation/height thresholds used to classify whether a humanoid robot has fallen.
FALLEN_TILT_RAD = 0.85  # ~49 degrees from vertical
UPRIGHT_TILT_RAD = 0.45  # ~26 degrees from vertical (hysteresis for recovery)
GETUP_GRACE_DURATION_S = 1.5  # grace window after standing up to cover get-up arm motion


class SimAutorefFeatures(IntFlag):
    """Toggleable simulator-side penalty detectors complementing game_controller.Features."""

    PENALIZE_INCAPABLE_ROBOT = 1 << 0
    PENALIZE_GOAL_CONTACT = 1 << 1
    PENALIZE_PLAYING_WITH_ARMS_HANDS = 1 << 2
    PENALIZE_BALL_HOLDING = 1 << 3
    PENALIZE_PUSHING = 1 << 4
    ALL = (
        PENALIZE_INCAPABLE_ROBOT
        | PENALIZE_GOAL_CONTACT
        | PENALIZE_PLAYING_WITH_ARMS_HANDS
        | PENALIZE_BALL_HOLDING
        | PENALIZE_PUSHING
    )


class BodyPart(Enum):
    """Coarse body-part category of a robot collision geom."""

    ARM_HAND = "arm_hand"
    LEG_FOOT = "leg_foot"
    TORSO_HEAD = "torso_head"


def classify_body_part(body_name: str) -> BodyPart:
    """Classify a MuJoCo robot link name into arm/hand, leg/foot, or torso/head."""
    lower = body_name.lower()
    if any(token in lower for token in ("shoulder", "upper_arm", "elbow", "wrist", "hand", "arm")):
        return BodyPart.ARM_HAND
    if any(token in lower for token in ("hip", "thigh", "calf", "ankle", "foot", "leg")):
        return BodyPart.LEG_FOOT
    return BodyPart.TORSO_HEAD


@dataclass(frozen=True)
class RobotPhysicalState:
    """Per-tick physical and kinematic state of a single simulated robot."""

    side: Side
    player: int
    x: float
    y: float
    z: float
    yaw: float
    vx: float
    vy: float
    yaw_rate: float
    tilt_angle: float
    standing_z: float
    # Peak absolute angular velocity [rad/s] across each joint group:
    # head (searching/tracking activity), arm (active arm/hand motion), leg (walking/get-up activity).
    head_joint_speed: float
    arm_joint_speed: float
    leg_joint_speed: float
    l_foot_xy: tuple[float, float]
    r_foot_xy: tuple[float, float]
    shoulder_width: float
    # World-frame (x, y) centers of all collision geoms belonging to this robot, used to approximate
    # the robot's 2D ground-plane convex hull (e.g. for ball-holding coverage checks).
    footprint_xy: tuple[tuple[float, float], ...] = ()

    @property
    def horizontal_speed(self) -> float:
        return (self.vx * self.vx + self.vy * self.vy) ** 0.5

    @property
    def is_fallen(self) -> bool:
        return self.tilt_angle >= FALLEN_TILT_RAD or self.z < self.standing_z * 0.55


@dataclass(frozen=True)
class StepContacts:
    """Contacts accumulated across physics steps within one autoref update window."""

    ball_arm_contacts: dict[tuple[Side, int], tuple[float, float, float]] = field(default_factory=dict)
    ball_leg_contacts: frozenset[tuple[Side, int]] = frozenset()
    goal_contacts: frozenset[tuple[Side, int]] = frozenset()
    # Canonical unordered opponent pair ((side_a, num_a), (side_b, num_b)) -> peak contact force [N].
    opponent_contacts: dict[tuple[tuple[Side, int], tuple[Side, int]], float] = field(default_factory=dict)


def canonical_player_pair(p1: tuple[Side, int], p2: tuple[Side, int]) -> tuple[tuple[Side, int], tuple[Side, int]]:
    """Return a deterministic ordering for a pair of players."""
    k1 = (0 if p1[0] == Side.HOME else 1, p1[1])
    k2 = (0 if p2[0] == Side.HOME else 1, p2[1])
    return (p1, p2) if k1 <= k2 else (p2, p1)


def _player_label(player_key: tuple[Side, int]) -> str:
    side, player = player_key
    return f"{str(side).removeprefix('Side.')} #{player}"


class PenaltyDetectorManager:
    """Coordinates toggleable simulator-side penalty detectors on each autoref tick."""

    def __init__(
        self,
        field_dimensions: FieldDimensions,
        features: SimAutorefFeatures = SimAutorefFeatures.ALL,
        logger: Any | None = None,
    ):
        self.field = field_dimensions
        self._features = SimAutorefFeatures(features)
        self._logger = logger
        self._was_fallen: dict[tuple[Side, int], bool] = {}
        self._getup_grace_remaining: dict[tuple[Side, int], float] = {}

    def _log_debug(self, message: str) -> None:
        if self._logger is not None:
            self._logger.debug(message)

    def _log_info(self, message: str) -> None:
        if self._logger is not None:
            self._logger.info(message)

    @property
    def features(self) -> SimAutorefFeatures:
        return self._features

    @features.setter
    def features(self, value: SimAutorefFeatures) -> None:
        new_features = SimAutorefFeatures(value)
        disabled = self._features & ~new_features
        if new_features != self._features:
            self._log_info(f"[Autoref] Updated sim penalty features: {new_features!r}")
        self._features = new_features
        if disabled:
            self._log_debug(f"[Autoref] Resetting disabled sim penalty detectors: {disabled!r}")
            self._reset_disabled_detectors(disabled)

    def _reset_disabled_detectors(self, disabled: SimAutorefFeatures) -> None:
        """Clear per-detector timers whenever a feature flag is turned off."""
        # Individual detector state resets will be hooked here as detectors are added.
        _ = disabled

    def _update_fall_tracking(self, dt: float, states: dict[tuple[Side, int], RobotPhysicalState]) -> None:
        """Track fallen state and post-fall get-up grace windows for every present robot."""
        for key, state in states.items():
            was_fallen = self._was_fallen.get(key, False)
            if was_fallen:
                still_fallen = state.tilt_angle > UPRIGHT_TILT_RAD or state.z < state.standing_z * 0.65
                if still_fallen:
                    self._was_fallen[key] = True
                    self._getup_grace_remaining[key] = GETUP_GRACE_DURATION_S
                else:
                    self._was_fallen[key] = False
                    self._getup_grace_remaining[key] = max(0.0, self._getup_grace_remaining.get(key, 0.0) - dt)
                    self._log_debug(
                        f"[Autoref] Observed upright recovery: {_player_label(key)} "
                        f"(tilt={state.tilt_angle:.2f} rad, z={state.z:.2f} m)"
                    )
            elif state.is_fallen:
                self._was_fallen[key] = True
                self._getup_grace_remaining[key] = GETUP_GRACE_DURATION_S
                self._log_debug(
                    f"[Autoref] Observed fall: {_player_label(key)} "
                    f"(tilt={state.tilt_angle:.2f} rad, z={state.z:.2f} m)"
                )
            else:
                remaining = self._getup_grace_remaining.get(key, 0.0)
                if remaining > 0.0:
                    new_remaining = max(0.0, remaining - dt)
                    self._getup_grace_remaining[key] = new_remaining
                    if new_remaining == 0.0:
                        self._log_debug(f"[Autoref] Get-up grace window ended: {_player_label(key)}")

    def _log_contact_observations(self, contacts: StepContacts) -> None:
        if self._logger is None:
            return
        if contacts.ball_arm_contacts:
            details = ", ".join(
                f"{_player_label(key)}@({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})"
                for key, pos in contacts.ball_arm_contacts.items()
            )
            self._log_debug(f"[Autoref] Observed ball-arm contact: {details}")
        if contacts.goal_contacts:
            players = ", ".join(_player_label(key) for key in contacts.goal_contacts)
            self._log_debug(f"[Autoref] Observed goal contact: {players}")
        if contacts.opponent_contacts:
            pairs = ", ".join(
                f"{_player_label(p1)}<->{_player_label(p2)} ({force:.1f} N)"
                for (p1, p2), force in contacts.opponent_contacts.items()
            )
            self._log_debug(f"[Autoref] Observed opponent contact: {pairs}")

    def is_fallen(self, player_key: tuple[Side, int]) -> bool:
        """Return whether the player is currently considered fallen (with upright hysteresis)."""
        return self._was_fallen.get(player_key, False)

    def is_fallen_or_getting_up(self, player_key: tuple[Side, int]) -> bool:
        """Return whether the player is fallen or within its post-fall get-up grace window."""
        return self._was_fallen.get(player_key, False) or self._getup_grace_remaining.get(player_key, 0.0) > 0.0

    def update(
        self,
        dt: float,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        ball_pos: tuple[float, float, float],
        robot_states: dict[tuple[Side, int], RobotPhysicalState],
        contacts: StepContacts,
    ) -> list[Command]:
        """Run all enabled simulator-side penalty detectors for one autoref tick."""
        self._update_fall_tracking(dt, robot_states)
        self._log_contact_observations(contacts)
        _ = (autoref, snapshot, ball_pos)
        return []
