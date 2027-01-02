"""Simulator-side automatic referee penalty detectors using rich MuJoCo physics state."""

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum, IntFlag
from typing import Any

from game_controller import (
    ActionSource,
    Command,
    FieldDimensions,
    FinishSetPlay,
    Penalize,
    PenaltyCall,
    SetPlay,
    Side,
    StartSetPlay,
    StopPlay,
)

from bitbots_mujoco_sim.autoref import Autoref, GameStateSnapshot

# Orientation/height thresholds used to classify whether a humanoid robot has fallen.
FALLEN_TILT_RAD = 0.85  # ~49 degrees from vertical
UPRIGHT_TILT_RAD = 0.45  # ~26 degrees from vertical (hysteresis for recovery)
GETUP_GRACE_DURATION_S = 1.5  # grace window after standing up to cover get-up arm motion

# Incapable Robot (§ 12.5.5) rule limits and motion thresholds.
INCAPABLE_INACTIVITY_LIMIT_S = 10.0
FALLEN_NO_ATTEMPT_LIMIT_S = 20.0
FALLEN_MAX_FAILED_ATTEMPTS = 3
FALLEN_MAX_FAILED_ATTEMPTS_DISTURBED = 4
WIDE_STANCE_LIMIT_S = 10.0
WIDE_STANCE_SHOULDER_RATIO = 1.5
ACTIVE_LINEAR_SPEED_MPS = 0.02
ACTIVE_YAW_RATE_RADPS = 0.05
ACTIVE_HEAD_SPEED_RADPS = 0.05
ACTIVE_LEG_SPEED_RADPS = 0.15
GETUP_ATTEMPT_JOINT_SPEED_RADPS = 0.5
GETUP_CALM_JOINT_SPEED_RADPS = 0.15
GETUP_ATTEMPT_PAUSE_S = 1.0
# Joint motion right after a fall is still caused by walking or the impact. It only counts as a
# get-up attempt once the robot has been calm, or once the fall must be over in any case.
FALL_SETTLE_CALM_S = 0.2
FALL_SETTLE_MAX_S = 1.5

# Goalpost / net contact (§ 12.5.8) thresholds.
GOAL_CONTACT_LIMIT_S = 5.0
GOAL_CONTACT_DEBOUNCE_S = 0.3

# Playing with Arms / Hands (§ 12.5.9) threshold.
ARM_HANDBALL_MIN_SPEED_RADPS = 0.2

# Ball Holding (§ 12.5.7) rule limits and geometry thresholds.
BALL_HOLDING_LIMIT_S = 5.0
BALL_HOLDING_GOALKEEPER_LIMIT_S = 10.0
BALL_HOLDING_COVERAGE_RATIO = 0.5
BALL_STUCK_BETWEEN_LEGS_MARGIN_M = 0.05

# Pushing (§ 12.5.10) rule limits and contact/kinematic thresholds.
PUSH_SUSTAINED_LIMIT_S = 5.0
PUSH_CONTACT_DEBOUNCE_S = 0.3
PUSH_DESTABILIZE_FORCE_N = 25.0
PUSH_DESTABILIZE_WATCH_S = 0.8
PUSH_DESTABILIZE_MIN_TILT_RAD = 0.50
PUSH_DESTABILIZE_TILT_DELTA_RAD = 0.25
PUSH_STATIONARY_SPEED_MPS = 0.04
PUSH_STATIONARY_YAW_RATE_RADPS = 0.15
PUSH_KICK_BALL_RANGE_M = 0.40
PUSH_KICK_LEG_SPEED_RADPS = 0.8
PUSH_KICK_MAX_SPEED_MPS = 0.15
PUSH_FRONT_COS_THRESHOLD = 0.5  # ~60 degrees half-angle cone
PUSH_FRONT_SPEED_RATIO = 2.0
PUSH_FRONT_SPEED_DIFF_MPS = 0.10
PUSH_VICTIM_PROTECTION_S = 1.0
PUSH_BALL_MOVED_RADIUS_FACTOR = 2.0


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


def _side_label(side: Side) -> str:
    return str(side).removeprefix("Side.")


def _opponent_side(side: Side) -> Side:
    return Side.AWAY if side == Side.HOME else Side.HOME


def _player_label(player_key: tuple[Side, int]) -> str:
    side, player = player_key
    return f"{_side_label(side)} #{player}"


def _side_to_sign(side: Side, home_defends_left_goal: bool) -> float:
    """Factor transforming global x to team x (own goal at -x, opponent goal at +x)."""
    return -1.0 if (side == Side.HOME) == home_defends_left_goal else 1.0


def convex_hull_2d(points: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    """Compute the 2D convex hull in counter-clockwise order using Andrew's monotone chain."""
    unique_points = sorted(set(points))
    if len(unique_points) < 3:
        return []

    def _cross(o: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[float, float]] = []
    for p in unique_points:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0.0:
            lower.pop()
        lower.append(p)

    upper: list[tuple[float, float]] = []
    for p in reversed(unique_points):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0.0:
            upper.pop()
        upper.append(p)

    hull = lower[:-1] + upper[:-1]
    return hull if len(hull) >= 3 else []


def circle_polygon_intersection_area(
    cx: float,
    cy: float,
    radius: float,
    polygon: Sequence[tuple[float, float]],
) -> float:
    """Compute the exact intersection area between a 2D circle and a simple polygon."""
    n = len(polygon)
    if n < 3 or radius <= 0.0:
        return 0.0

    r_sq = radius * radius
    verts = [(x - cx, y - cy) for x, y in polygon]
    total = 0.0
    for i in range(n):
        x1, y1 = verts[i]
        x2, y2 = verts[(i + 1) % n]
        dx = x2 - x1
        dy = y2 - y1
        a = dx * dx + dy * dy
        if a < 1e-18:
            continue
        b = 2.0 * (x1 * dx + y1 * dy)
        c = x1 * x1 + y1 * y1 - r_sq
        disc = b * b - 4.0 * a * c
        ts = [0.0]
        if disc > 0.0:
            sqrt_disc = math.sqrt(disc)
            t1 = (-b - sqrt_disc) / (2.0 * a)
            t2 = (-b + sqrt_disc) / (2.0 * a)
            if 0.0 < t1 < 1.0:
                ts.append(t1)
            if 0.0 < t2 < 1.0:
                ts.append(t2)
        ts.append(1.0)

        for ta, tb in zip(ts, ts[1:], strict=False):
            ax = x1 + ta * dx
            ay = y1 + ta * dy
            bx = x1 + tb * dx
            by = y1 + tb * dy
            mx = 0.5 * (ax + bx)
            my = 0.5 * (ay + by)
            cross = ax * by - ay * bx
            if mx * mx + my * my <= r_sq + 1e-12:
                total += 0.5 * cross
            else:
                dot = ax * bx + ay * by
                total += 0.5 * r_sq * math.atan2(cross, dot)
    return abs(total)


def _point_to_segment_distance(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    dx = bx - ax
    dy = by - ay
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq < 1e-18:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg_len_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


@dataclass
class _FallEpisode:
    """Tracks get-up attempts and idle time during a single fall (§ 12.5.5)."""

    settled: bool = False
    time_since_fall: float = 0.0
    calm_time_since_fall: float = 0.0
    no_attempt_time: float = 0.0
    in_attempt: bool = False
    calm_time_in_attempt: float = 0.0
    failed_attempts: int = 0
    disturbed_during_attempt: bool = False


@dataclass
class _PushEpisode:
    """Tracks a single opponent-pair contact episode for pushing detection (§ 12.5.10)."""

    ball_pos_at_start: tuple[float, float, float]
    offender: tuple[Side, int] | None = None
    victim: tuple[Side, int] | None = None
    victim_initial_tilt: float = 0.0
    # Whether the victim stood at some point of this contact. Only then can the contact destabilize it.
    victim_was_upright: bool = False
    contact_time: float = 0.0
    gap_time: float = 0.0
    peak_force: float = 0.0
    destabilize_watch_remaining: float = 0.0


@dataclass(frozen=True)
class _PushingOffense:
    """Metadata for a detected pushing offense (location of the offending robot)."""

    offender: tuple[Side, int]
    x: float
    y: float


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
        # Incapable Robot (§ 12.5.5) per-player state.
        self._inactivity_time: dict[tuple[Side, int], float] = {}
        self._fall_episodes: dict[tuple[Side, int], _FallEpisode] = {}
        self._wide_stance_time: dict[tuple[Side, int], float] = {}
        # Goalpost / net contact (§ 12.5.8) per-player state.
        self._goal_contact_time: dict[tuple[Side, int], float] = {}
        self._goal_contact_gap: dict[tuple[Side, int], float] = {}
        # Ball Holding (§ 12.5.7) per-player leaky-bucket hold timer.
        self._ball_hold_time: dict[tuple[Side, int], float] = {}
        # Pushing (§ 12.5.10) per-pair contact episodes, victim protection, and free-kick auto-resume timer.
        self._push_episodes: dict[tuple[tuple[Side, int], tuple[Side, int]], _PushEpisode] = {}
        self._push_episode_state: str | None = None
        self._push_protected_remaining: dict[tuple[Side, int], float] = {}
        self._pending_resume_remaining: float | None = None
        self._pending_resume_placement_count: int = 0
        self._pending_resume_wait_logged: bool = False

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
        if disabled & SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT:
            self._inactivity_time.clear()
            self._fall_episodes.clear()
            self._wide_stance_time.clear()
        if disabled & SimAutorefFeatures.PENALIZE_GOAL_CONTACT:
            self._goal_contact_time.clear()
            self._goal_contact_gap.clear()
        if disabled & SimAutorefFeatures.PENALIZE_BALL_HOLDING:
            self._ball_hold_time.clear()
        if disabled & SimAutorefFeatures.PENALIZE_PUSHING:
            self._push_episodes.clear()
            self._push_protected_remaining.clear()

    def _clear_incapable_state(self, key: tuple[Side, int]) -> None:
        self._inactivity_time.pop(key, None)
        self._fall_episodes.pop(key, None)
        self._wide_stance_time.pop(key, None)

    @staticmethod
    def _penalized_players(snapshot: GameStateSnapshot) -> set[tuple[Side, int]]:
        return {(p.side, p.player) for p in snapshot.penalties}

    @staticmethod
    def _is_goalkeeper(snapshot: GameStateSnapshot, key: tuple[Side, int]) -> bool:
        side, player = key
        return (snapshot.home_goalkeeper if side == Side.HOME else snapshot.away_goalkeeper) == player

    def _point_in_own_penalty_area(
        self,
        side: Side,
        home_defends_left_goal: bool,
        x: float,
        y: float,
    ) -> bool:
        team_x = _side_to_sign(side, home_defends_left_goal) * x
        half_len = self.field.length * 0.5
        return (
            -half_len <= team_x <= -half_len + self.field.penalty_area_length
            and abs(y) <= self.field.penalty_area_width * 0.5
        )

    def _has_foot_in_own_penalty_area(
        self,
        state: RobotPhysicalState,
        home_defends_left_goal: bool,
    ) -> bool:
        return self._point_in_own_penalty_area(
            state.side, home_defends_left_goal, state.l_foot_xy[0], state.l_foot_xy[1]
        ) or self._point_in_own_penalty_area(state.side, home_defends_left_goal, state.r_foot_xy[0], state.r_foot_xy[1])

    def _apply_penalty(
        self,
        autoref: Autoref,
        key: tuple[Side, int],
        call: PenaltyCall,
        reason: str,
    ) -> bool:
        side, player = key
        applied = autoref.apply(Penalize(side, player, call), source=ActionSource.AUTOREFEREE)
        if applied:
            self._log_info(
                f"[Autoref] Calling {str(call).removeprefix('PenaltyCall.')} on {_player_label(key)}: {reason}"
            )
        return applied

    @staticmethod
    def _is_robot_active(state: RobotPhysicalState) -> bool:
        return (
            state.horizontal_speed >= ACTIVE_LINEAR_SPEED_MPS
            or abs(state.yaw_rate) >= ACTIVE_YAW_RATE_RADPS
            or state.head_joint_speed >= ACTIVE_HEAD_SPEED_RADPS
            or state.leg_joint_speed >= ACTIVE_LEG_SPEED_RADPS
        )

    @staticmethod
    def _lateral_stance_width(state: RobotPhysicalState) -> float:
        """Project foot-to-foot vector onto the robot's lateral axis so stride length is ignored."""
        dx = state.l_foot_xy[0] - state.r_foot_xy[0]
        dy = state.l_foot_xy[1] - state.r_foot_xy[1]
        lat_x = -math.sin(state.yaw)
        lat_y = math.cos(state.yaw)
        return abs(dx * lat_x + dy * lat_y)

    def _check_incapable_robot(
        self,
        dt: float,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        robot_states: dict[tuple[Side, int], RobotPhysicalState],
        contacts: StepContacts,
    ) -> None:
        """Enforce § 12.5.5: inactivity, fallen without/failed get-up, and excessively wide stance."""
        if snapshot.stopped or snapshot.state not in ("READY", "PLAYING"):
            # Robots must stand still in Set and while play is stopped, so the time before that
            # must not count towards the limits afterwards.
            self._inactivity_time.clear()
            self._wide_stance_time.clear()
            if snapshot.state not in ("READY", "SET", "PLAYING"):
                self._fall_episodes.clear()
            return

        penalized = self._penalized_players(snapshot)
        contacted_players = {p for pair in contacts.opponent_contacts for p in pair}

        for key, state in robot_states.items():
            if key in penalized:
                self._clear_incapable_state(key)
                continue

            if self.is_fallen(key):
                self._inactivity_time[key] = 0.0
                self._wide_stance_time[key] = 0.0
                episode = self._fall_episodes.setdefault(key, _FallEpisode())
                effort_speed = max(state.leg_joint_speed, state.arm_joint_speed)

                if not episode.settled:
                    episode.time_since_fall += dt
                    episode.no_attempt_time += dt
                    if effort_speed < GETUP_CALM_JOINT_SPEED_RADPS:
                        episode.calm_time_since_fall += dt
                    else:
                        episode.calm_time_since_fall = 0.0
                    episode.settled = (
                        episode.calm_time_since_fall >= FALL_SETTLE_CALM_S
                        or episode.time_since_fall >= FALL_SETTLE_MAX_S
                    )
                elif episode.in_attempt:
                    if key in contacted_players:
                        episode.disturbed_during_attempt = True
                    if effort_speed < GETUP_CALM_JOINT_SPEED_RADPS:
                        episode.calm_time_in_attempt += dt
                        if episode.calm_time_in_attempt >= GETUP_ATTEMPT_PAUSE_S:
                            episode.in_attempt = False
                            episode.calm_time_in_attempt = 0.0
                            episode.failed_attempts += 1
                            self._log_debug(
                                f"[Autoref] Observed failed get-up attempt #{episode.failed_attempts} "
                                f"for {_player_label(key)} (disturbed={episode.disturbed_during_attempt})"
                            )
                    else:
                        episode.calm_time_in_attempt = 0.0
                elif effort_speed >= GETUP_ATTEMPT_JOINT_SPEED_RADPS:
                    episode.in_attempt = True
                    episode.calm_time_in_attempt = 0.0
                    episode.no_attempt_time = 0.0
                    if key in contacted_players:
                        episode.disturbed_during_attempt = True
                    self._log_debug(f"[Autoref] Observed get-up attempt started: {_player_label(key)}")
                else:
                    episode.no_attempt_time += dt

                max_attempts = (
                    FALLEN_MAX_FAILED_ATTEMPTS_DISTURBED
                    if episode.disturbed_during_attempt
                    else FALLEN_MAX_FAILED_ATTEMPTS
                )
                if episode.no_attempt_time >= FALLEN_NO_ATTEMPT_LIMIT_S:
                    if self._apply_penalty(
                        autoref,
                        key,
                        PenaltyCall.INCAPABLE_ROBOT,
                        f"fallen without get-up attempt for {episode.no_attempt_time:.1f}s",
                    ):
                        self._clear_incapable_state(key)
                elif episode.failed_attempts >= max_attempts:
                    if self._apply_penalty(
                        autoref,
                        key,
                        PenaltyCall.INCAPABLE_ROBOT,
                        f"failed to get up after {episode.failed_attempts} attempts",
                    ):
                        self._clear_incapable_state(key)
                continue

            # Robot is upright: clear any fall episode and check inactivity & wide stance.
            self._fall_episodes.pop(key, None)

            if self._is_robot_active(state):
                self._inactivity_time[key] = 0.0
            else:
                inactive_s = self._inactivity_time.get(key, 0.0) + dt
                self._inactivity_time[key] = inactive_s
                if inactive_s >= INCAPABLE_INACTIVITY_LIMIT_S:
                    if self._apply_penalty(
                        autoref,
                        key,
                        PenaltyCall.INCAPABLE_ROBOT,
                        f"inactive for {inactive_s:.1f}s",
                    ):
                        self._clear_incapable_state(key)
                    continue

            stance_width = self._lateral_stance_width(state)
            max_stance = WIDE_STANCE_SHOULDER_RATIO * state.shoulder_width
            if stance_width > max_stance:
                wide_s = self._wide_stance_time.get(key, 0.0) + dt
                self._wide_stance_time[key] = wide_s
                if wide_s >= WIDE_STANCE_LIMIT_S:
                    if self._apply_penalty(
                        autoref,
                        key,
                        PenaltyCall.INCAPABLE_ROBOT,
                        f"excessive stance width {stance_width:.2f}m > {max_stance:.2f}m for {wide_s:.1f}s",
                    ):
                        self._clear_incapable_state(key)
            else:
                self._wide_stance_time[key] = 0.0

    def _check_goal_contact(
        self,
        dt: float,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        robot_states: dict[tuple[Side, int], RobotPhysicalState],
        contacts: StepContacts,
    ) -> None:
        """Enforce § 12.5.8: walking into or getting stuck on goalposts / net for more than 5 s."""
        if snapshot.stopped or snapshot.state not in ("READY", "PLAYING"):
            if snapshot.state not in ("READY", "SET", "PLAYING"):
                self._goal_contact_time.clear()
                self._goal_contact_gap.clear()
            return

        penalized = self._penalized_players(snapshot)
        for key in robot_states:
            if key in penalized:
                self._goal_contact_time.pop(key, None)
                self._goal_contact_gap.pop(key, None)
                continue

            if key in contacts.goal_contacts:
                self._goal_contact_gap[key] = 0.0
                contact_s = self._goal_contact_time.get(key, 0.0) + dt
                self._goal_contact_time[key] = contact_s
                if contact_s >= GOAL_CONTACT_LIMIT_S:
                    if self._apply_penalty(
                        autoref,
                        key,
                        PenaltyCall.LEAVING_THE_FIELD,
                        f"in contact with goalpost/net for {contact_s:.1f}s",
                    ):
                        self._goal_contact_time.pop(key, None)
                        self._goal_contact_gap.pop(key, None)
            elif key in self._goal_contact_time:
                gap_s = self._goal_contact_gap.get(key, 0.0) + dt
                if gap_s >= GOAL_CONTACT_DEBOUNCE_S:
                    self._goal_contact_time.pop(key, None)
                    self._goal_contact_gap.pop(key, None)
                else:
                    self._goal_contact_gap[key] = gap_s

    def _check_playing_with_arms_hands(
        self,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        robot_states: dict[tuple[Side, int], RobotPhysicalState],
        contacts: StepContacts,
        commands: list[Command],
    ) -> None:
        """Enforce § 12.5.9: moving arms/hands to touch the ball (with goalie and fall/get-up exemptions)."""
        if snapshot.stopped or snapshot.state != "PLAYING" or not contacts.ball_arm_contacts:
            return

        penalized = self._penalized_players(snapshot)
        for key, contact_ball_pos in contacts.ball_arm_contacts.items():
            if key in penalized:
                continue
            state = robot_states.get(key)
            if state is None:
                continue
            if self.is_fallen_or_getting_up(key):
                self._log_debug(f"[Autoref] Ignored arm-ball contact for {_player_label(key)} (fallen/getting up)")
                continue
            if self._is_goalkeeper(snapshot, key) and (
                self._has_foot_in_own_penalty_area(state, snapshot.home_defends_left_goal)
                or self._point_in_own_penalty_area(state.side, snapshot.home_defends_left_goal, state.x, state.y)
            ):
                self._log_debug(
                    f"[Autoref] Ignored arm-ball contact for goalkeeper {_player_label(key)} inside own penalty area"
                )
                continue
            if state.arm_joint_speed < ARM_HANDBALL_MIN_SPEED_RADPS:
                self._log_debug(
                    f"[Autoref] Ignored passive arm-ball contact for {_player_label(key)} "
                    f"(arm_speed={state.arm_joint_speed:.2f} rad/s)"
                )
                continue

            if self._apply_penalty(
                autoref,
                key,
                PenaltyCall.PLAYING_WITH_ARMS_HANDS,
                f"moved arm/hand into ball (arm_speed={state.arm_joint_speed:.2f} rad/s)",
            ):
                commands.append(
                    Command.PlaceBall(
                        x=contact_ball_pos[0],
                        y=contact_ball_pos[1],
                        z=max(contact_ball_pos[2], self.field.ball_radius),
                    )
                )

    def _is_ball_stuck_between_legs(
        self,
        key: tuple[Side, int],
        state: RobotPhysicalState,
        ball_pos: tuple[float, float, float],
        contacts: StepContacts,
    ) -> bool:
        """Return whether the ball is trapped between the robot's legs (handled by CLEAR_BALL)."""
        if key not in contacts.ball_leg_contacts or key in contacts.ball_arm_contacts:
            return False
        if ball_pos[2] > state.standing_z:
            return False
        dist = _point_to_segment_distance(
            ball_pos[0],
            ball_pos[1],
            state.l_foot_xy[0],
            state.l_foot_xy[1],
            state.r_foot_xy[0],
            state.r_foot_xy[1],
        )
        return dist <= self.field.ball_radius + BALL_STUCK_BETWEEN_LEGS_MARGIN_M

    def _is_covering_ball(self, state: RobotPhysicalState, ball_pos: tuple[float, float, float]) -> bool:
        """Return whether the robot's 2D convex hull covers more than half of the ball disk."""
        # Ignore a ball flying well above the robot.
        if ball_pos[2] - self.field.ball_radius > state.standing_z * 2.5:
            return False
        hull = convex_hull_2d(state.footprint_xy)
        if not hull:
            return False
        ball_area = math.pi * self.field.ball_radius * self.field.ball_radius
        covered_area = circle_polygon_intersection_area(ball_pos[0], ball_pos[1], self.field.ball_radius, hull)
        return covered_area > BALL_HOLDING_COVERAGE_RATIO * ball_area

    def _check_ball_holding(
        self,
        dt: float,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        ball_pos: tuple[float, float, float],
        robot_states: dict[tuple[Side, int], RobotPhysicalState],
        contacts: StepContacts,
        commands: list[Command],
    ) -> None:
        """Enforce § 12.5.7: covering more than half of the ball beyond the allowed duration."""
        if snapshot.stopped or snapshot.state != "PLAYING":
            if snapshot.state != "PLAYING":
                self._ball_hold_time.clear()
            return

        penalized = self._penalized_players(snapshot)
        for key, state in robot_states.items():
            if key in penalized or self.is_fallen(key):
                self._ball_hold_time.pop(key, None)
                continue

            covering = self._is_covering_ball(state, ball_pos)
            if covering and self._is_ball_stuck_between_legs(key, state, ball_pos, contacts):
                self._log_debug(
                    f"[Autoref] Observed ball stuck between legs of {_player_label(key)} (exempt from ball holding)"
                )
                covering = False

            if covering:
                prev_hold = self._ball_hold_time.get(key, 0.0)
                if prev_hold == 0.0:
                    self._log_debug(f"[Autoref] Observed ball holding started: {_player_label(key)}")
                hold_s = prev_hold + dt
                self._ball_hold_time[key] = hold_s
                is_gk_in_box = self._is_goalkeeper(snapshot, key) and self._has_foot_in_own_penalty_area(
                    state, snapshot.home_defends_left_goal
                )
                limit_s = BALL_HOLDING_GOALKEEPER_LIMIT_S if is_gk_in_box else BALL_HOLDING_LIMIT_S
                if hold_s >= limit_s:
                    if self._apply_penalty(
                        autoref,
                        key,
                        PenaltyCall.BALL_HOLDING,
                        f"covered more than half of the ball for {hold_s:.1f}s (limit {limit_s:.1f}s)",
                    ):
                        self._ball_hold_time.pop(key, None)
                        commands.append(
                            Command.PlaceBall(
                                x=ball_pos[0],
                                y=ball_pos[1],
                                z=max(ball_pos[2], self.field.ball_radius),
                            )
                        )
            elif key in self._ball_hold_time:
                # § 12.5.7: releasing the ball must last roughly as long as the hold to reset the clock.
                remaining = max(0.0, self._ball_hold_time[key] - dt)
                if remaining == 0.0:
                    self._ball_hold_time.pop(key, None)
                    self._log_debug(f"[Autoref] Ball holding timer reset: {_player_label(key)}")
                else:
                    self._ball_hold_time[key] = remaining

    def _is_push_exempt(
        self,
        key: tuple[Side, int],
        state: RobotPhysicalState,
        ball_pos: tuple[float, float, float],
    ) -> bool:
        """Return whether a robot is exempt from being called as the pushing offender (§ 12.5.10)."""
        if self.is_fallen(key) or self._push_protected_remaining.get(key, 0.0) > 0.0:
            return True
        if state.horizontal_speed < PUSH_STATIONARY_SPEED_MPS and abs(state.yaw_rate) < PUSH_STATIONARY_YAW_RATE_RADPS:
            return True
        ball_dist = math.hypot(ball_pos[0] - state.x, ball_pos[1] - state.y)
        return (
            ball_dist <= PUSH_KICK_BALL_RANGE_M
            and state.leg_joint_speed >= PUSH_KICK_LEG_SPEED_RADPS
            and state.horizontal_speed < PUSH_KICK_MAX_SPEED_MPS
        )

    def _identify_push_offender(
        self,
        p1: tuple[Side, int],
        s1: RobotPhysicalState,
        p2: tuple[Side, int],
        s2: RobotPhysicalState,
        ball_pos: tuple[float, float, float],
    ) -> tuple[tuple[Side, int] | None, tuple[Side, int] | None]:
        """Classify (offender, victim) for an opponent contact pair under § 12.5.10."""
        exempt1 = self._is_push_exempt(p1, s1, ball_pos)
        exempt2 = self._is_push_exempt(p2, s2, ball_pos)
        if exempt1 and exempt2:
            return None, None

        dx = s2.x - s1.x
        dy = s2.y - s1.y
        dist = math.hypot(dx, dy)
        ux, uy = (dx / dist, dy / dist) if dist > 1e-6 else (1.0, 0.0)

        fwd1_x, fwd1_y = math.cos(s1.yaw), math.sin(s1.yaw)
        fwd2_x, fwd2_y = math.cos(s2.yaw), math.sin(s2.yaw)
        facing1 = fwd1_x * ux + fwd1_y * uy
        facing2 = -(fwd2_x * ux + fwd2_y * uy)
        close1 = max(0.0, s1.vx * ux + s1.vy * uy)
        close2 = max(0.0, -(s2.vx * ux + s2.vy * uy))

        if facing1 >= PUSH_FRONT_COS_THRESHOLD and facing2 >= PUSH_FRONT_COS_THRESHOLD:
            # Front-to-front contact only counts as pushing when one robot moves into a stationary
            # opponent or closes significantly faster than the other.
            if exempt1 and not exempt2 and close2 >= PUSH_STATIONARY_SPEED_MPS:
                return p2, p1
            if exempt2 and not exempt1 and close1 >= PUSH_STATIONARY_SPEED_MPS:
                return p1, p2
            if (
                not exempt1
                and close1 >= close2 * PUSH_FRONT_SPEED_RATIO
                and close1 - close2 >= PUSH_FRONT_SPEED_DIFF_MPS
            ):
                return p1, p2
            if (
                not exempt2
                and close2 >= close1 * PUSH_FRONT_SPEED_RATIO
                and close2 - close1 >= PUSH_FRONT_SPEED_DIFF_MPS
            ):
                return p2, p1
            return None, None

        if exempt1:
            return p2, p1
        if exempt2:
            return p1, p2
        if close1 > close2 + 0.02:
            return p1, p2
        if close2 > close1 + 0.02:
            return p2, p1
        if facing1 > facing2 + 0.1:
            return p1, p2
        if facing2 > facing1 + 0.1:
            return p2, p1
        return None, None

    def _is_victim_destabilized(self, episode: _PushEpisode, victim_state: RobotPhysicalState) -> bool:
        victim = episode.victim
        if victim is None or not episode.victim_was_upright:
            return False
        if self.is_fallen(victim) or victim_state.is_fallen:
            return True
        return (
            victim_state.tilt_angle >= PUSH_DESTABILIZE_MIN_TILT_RAD
            and victim_state.tilt_angle - episode.victim_initial_tilt >= PUSH_DESTABILIZE_TILT_DELTA_RAD
        )

    def _decay_push_protection(self, dt: float) -> None:
        expired = []
        for key, remaining in self._push_protected_remaining.items():
            new_rem = remaining - dt
            if new_rem <= 0.0:
                expired.append(key)
            else:
                self._push_protected_remaining[key] = new_rem
        for key in expired:
            self._push_protected_remaining.pop(key, None)

    def _check_pushing(
        self,
        dt: float,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        ball_pos: tuple[float, float, float],
        robot_states: dict[tuple[Side, int], RobotPhysicalState],
        contacts: StepContacts,
        commands: list[Command],
    ) -> list[_PushingOffense]:
        """Enforce § 12.5.10: forceful destabilizing contact or sustained opponent contact."""
        if snapshot.stopped or snapshot.state != self._push_episode_state:
            # The ball is placed for the restart, so the position from before must not be restored.
            self._push_episodes.clear()
        self._push_episode_state = snapshot.state
        if snapshot.stopped or snapshot.state not in ("READY", "PLAYING"):
            if snapshot.state not in ("READY", "SET", "PLAYING"):
                self._push_protected_remaining.clear()
            return []

        self._decay_push_protection(dt)
        penalized = self._penalized_players(snapshot)
        offenses: list[_PushingOffense] = []

        # Create or update episodes for active opponent contact pairs.
        for pair, force in contacts.opponent_contacts.items():
            p1, p2 = pair
            if p1 in penalized or p2 in penalized:
                self._push_episodes.pop(pair, None)
                continue
            s1 = robot_states.get(p1)
            s2 = robot_states.get(p2)
            if s1 is None or s2 is None:
                continue

            episode = self._push_episodes.get(pair)
            if episode is None:
                episode = _PushEpisode(ball_pos_at_start=ball_pos)
                self._push_episodes[pair] = episode

            episode.gap_time = 0.0
            episode.peak_force = max(episode.peak_force, force)

            if episode.offender is None:
                offender, victim = self._identify_push_offender(p1, s1, p2, s2, ball_pos)
                if offender is not None and victim is not None:
                    episode.offender = offender
                    episode.victim = victim
                    episode.victim_initial_tilt = robot_states[victim].tilt_angle
                    episode.victim_was_upright = not self.is_fallen(victim)
                    self._log_debug(
                        f"[Autoref] Observed pushing contact: {_player_label(offender)} -> "
                        f"{_player_label(victim)} (force={force:.1f} N)"
                    )

            elif episode.victim is not None and not episode.victim_was_upright and not self.is_fallen(episode.victim):
                # The victim got up during the contact, so only the force from now on can push it over.
                episode.victim_was_upright = True
                episode.victim_initial_tilt = robot_states[episode.victim].tilt_angle
                episode.peak_force = force

            if episode.offender is not None:
                episode.contact_time += dt
                if episode.peak_force >= PUSH_DESTABILIZE_FORCE_N:
                    episode.destabilize_watch_remaining = PUSH_DESTABILIZE_WATCH_S

        # Update gap / destabilize watch timers and evaluate triggers across all active episodes.
        completed_pairs: list[tuple[tuple[Side, int], tuple[Side, int]]] = []
        for pair, episode in list(self._push_episodes.items()):
            p1, p2 = pair
            if p1 in penalized or p2 in penalized or p1 not in robot_states or p2 not in robot_states:
                completed_pairs.append(pair)
                continue

            in_contact = pair in contacts.opponent_contacts
            if not in_contact:
                episode.gap_time += dt
                if episode.destabilize_watch_remaining > 0.0:
                    episode.destabilize_watch_remaining = max(0.0, episode.destabilize_watch_remaining - dt)
                if episode.gap_time >= PUSH_CONTACT_DEBOUNCE_S:
                    episode.contact_time = 0.0

            offender = episode.offender
            victim = episode.victim
            trigger_reason: str | None = None
            if offender is not None and victim is not None and self._push_protected_remaining.get(offender, 0.0) <= 0.0:
                victim_state = robot_states[victim]
                if episode.peak_force >= PUSH_DESTABILIZE_FORCE_N and self._is_victim_destabilized(
                    episode, victim_state
                ):
                    trigger_reason = (
                        f"destabilized {_player_label(victim)} (peak_force={episode.peak_force:.1f} N, "
                        f"victim_tilt={victim_state.tilt_angle:.2f} rad)"
                    )
                elif episode.contact_time >= PUSH_SUSTAINED_LIMIT_S:
                    trigger_reason = f"sustained contact with {_player_label(victim)} for {episode.contact_time:.1f}s"

            if trigger_reason is not None and offender is not None and victim is not None:
                if self._apply_penalty(autoref, offender, PenaltyCall.PUSHING, trigger_reason):
                    offender_state = robot_states[offender]
                    offenses.append(_PushingOffense(offender=offender, x=offender_state.x, y=offender_state.y))
                    # Protect the victim from being simultaneously penalized for the same pushing incident.
                    self._push_protected_remaining[victim] = PUSH_VICTIM_PROTECTION_S
                    penalized.add(offender)
                    ball_shift = math.hypot(
                        ball_pos[0] - episode.ball_pos_at_start[0],
                        ball_pos[1] - episode.ball_pos_at_start[1],
                    )
                    if ball_shift > PUSH_BALL_MOVED_RADIUS_FACTOR * self.field.ball_radius:
                        commands.append(
                            Command.PlaceBall(
                                x=episode.ball_pos_at_start[0],
                                y=episode.ball_pos_at_start[1],
                                z=max(episode.ball_pos_at_start[2], self.field.ball_radius),
                            )
                        )
                completed_pairs.append(pair)
            elif (
                not in_contact
                and episode.gap_time >= PUSH_CONTACT_DEBOUNCE_S
                and episode.destabilize_watch_remaining <= 0.0
            ):
                completed_pairs.append(pair)

        for pair in completed_pairs:
            self._push_episodes.pop(pair, None)

        return offenses

    def _update_pending_resume(
        self,
        dt: float,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        ball_pos: tuple[float, float, float],
    ) -> None:
        """Resume play for simulator-initiated Direct Free Kicks.

        Like the upstream Autoreferee, this waits for time_until_resume and until the ball is in place.
        """
        if self._pending_resume_remaining is None:
            return
        if not snapshot.stopped or snapshot.state != "PLAYING" or snapshot.set_play != "DIRECT_FREE_KICK":
            self._pending_resume_remaining = None
            return
        self._pending_resume_remaining = max(0.0, self._pending_resume_remaining - dt)
        if self._pending_resume_remaining == 0.0:
            if not autoref.is_ball_placed_since(self._pending_resume_placement_count, ball_pos):
                if not self._pending_resume_wait_logged:
                    self._pending_resume_wait_logged = True
                    self._log_info("[Autoref] Waiting for the ball to be placed before resuming play")
                return
            self._pending_resume_remaining = None
            if autoref.apply(StopPlay(resume=True), source=ActionSource.AUTOREFEREE):
                self._log_info("[Autoref] Resumed play for Pushing Free Kick")

    def _award_pushing_restart(
        self,
        autoref: Autoref,
        snapshot: GameStateSnapshot,
        offenses: list[_PushingOffense],
    ) -> None:
        """Award a Pushing Free Kick (§ 13.1) or Penalty Kick (§ 14.1) on live-play pushing fouls."""
        if not offenses or snapshot.stopped or snapshot.state != "PLAYING" or snapshot.set_play != "NONE":
            return

        offense = offenses[0]
        offender_side = offense.offender[0]
        opponent_side = _opponent_side(offender_side)
        in_own_penalty_area = self._point_in_own_penalty_area(
            offender_side, snapshot.home_defends_left_goal, offense.x, offense.y
        )

        set_play = SetPlay.PENALTY_KICK if in_own_penalty_area else SetPlay.DIRECT_FREE_KICK
        action = StartSetPlay(set_play, side=opponent_side)
        # During the opening kick-off window (encoded as SET_PLAY_NONE on the wire), GameController
        # rejects starting a new set play for the same kicking side until FinishSetPlay is applied.
        if not autoref.is_legal(action) and autoref.is_legal(FinishSetPlay()):
            autoref.apply(FinishSetPlay(), source=ActionSource.AUTOREFEREE)

        if not autoref.apply(action, source=ActionSource.AUTOREFEREE):
            return

        if in_own_penalty_area:
            self._log_info(
                f"[Autoref] Awarded Penalty Kick to {_side_label(opponent_side)} "
                f"(pushing by {_player_label(offense.offender)} inside own penalty area)"
            )
        else:
            # Upstream Autoreferee only schedules auto-resume for set plays it starts itself;
            # schedule the matching time_until_resume countdown here so play does not stay stopped.
            self._pending_resume_remaining = max(0.0, autoref.config.time_until_resume)
            self._pending_resume_placement_count = autoref.ball_placement_count
            self._pending_resume_wait_logged = False
            self._log_info(
                f"[Autoref] Awarded Pushing Free Kick to {_side_label(opponent_side)} "
                f"(pushing by {_player_label(offense.offender)})"
            )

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
        self._update_pending_resume(dt, autoref, snapshot, ball_pos)
        commands: list[Command] = []
        if self._features & SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT:
            self._check_incapable_robot(dt, autoref, snapshot, robot_states, contacts)
        if self._features & SimAutorefFeatures.PENALIZE_GOAL_CONTACT:
            self._check_goal_contact(dt, autoref, snapshot, robot_states, contacts)
        if self._features & SimAutorefFeatures.PENALIZE_PLAYING_WITH_ARMS_HANDS:
            self._check_playing_with_arms_hands(autoref, snapshot, robot_states, contacts, commands)
        if self._features & SimAutorefFeatures.PENALIZE_BALL_HOLDING:
            self._check_ball_holding(dt, autoref, snapshot, ball_pos, robot_states, contacts, commands)
        if self._features & SimAutorefFeatures.PENALIZE_PUSHING:
            pushing_offenses = self._check_pushing(dt, autoref, snapshot, ball_pos, robot_states, contacts, commands)
            self._award_pushing_restart(autoref, snapshot, pushing_offenses)
        return commands
