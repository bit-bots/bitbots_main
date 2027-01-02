import math

import pytest
from bitbots_mujoco_sim.autoref import Autoref, AutorefConfig
from bitbots_mujoco_sim.autoref_penalties import (
    FALLEN_MAX_FAILED_ATTEMPTS,
    FALLEN_NO_ATTEMPT_LIMIT_S,
    GETUP_GRACE_DURATION_S,
    INCAPABLE_INACTIVITY_LIMIT_S,
    PUSH_SUSTAINED_LIMIT_S,
    BodyPart,
    PenaltyDetectorManager,
    RobotPhysicalState,
    SimAutorefFeatures,
    StepContacts,
    canonical_player_pair,
    circle_polygon_intersection_area,
    classify_body_part,
    convex_hull_2d,
)
from game_controller import Command, Features, FieldDimensions, FinishSetPlay, PlayerPose, SetPlay, Side, StartSetPlay


def _kid_field() -> FieldDimensions:
    return FieldDimensions(
        length=9.0,
        width=6.0,
        goal_width=1.85,
        goal_height=1.20,
        goal_area_length=1.0,
        goal_area_width=3.0,
        penalty_area_length=2.0,
        penalty_area_width=4.0,
        penalty_mark_distance=1.5,
        center_circle_radius=0.75,
        border_strip_width=1.0,
        mark_radius=0.05,
        line_width=0.05,
        ball_radius=0.07,
    )


def _make_state(
    side: Side = Side.HOME,
    player: int = 1,
    *,
    x: float = -1.0,
    y: float = 0.0,
    z: float = 0.385,
    yaw: float = 0.0,
    vx: float = 0.0,
    vy: float = 0.0,
    yaw_rate: float = 0.0,
    tilt_angle: float = 0.0,
    standing_z: float = 0.385,
    head_joint_speed: float = 0.0,
    arm_joint_speed: float = 0.0,
    leg_joint_speed: float = 0.0,
    l_foot_xy: tuple[float, float] = (-1.0, 0.08),
    r_foot_xy: tuple[float, float] = (-1.0, -0.08),
    shoulder_width: float = 0.2168,
    footprint_xy: tuple[tuple[float, float], ...] = (),
) -> RobotPhysicalState:
    return RobotPhysicalState(
        side=side,
        player=player,
        x=x,
        y=y,
        z=z,
        yaw=yaw,
        vx=vx,
        vy=vy,
        yaw_rate=yaw_rate,
        tilt_angle=tilt_angle,
        standing_z=standing_z,
        head_joint_speed=head_joint_speed,
        arm_joint_speed=arm_joint_speed,
        leg_joint_speed=leg_joint_speed,
        l_foot_xy=l_foot_xy,
        r_foot_xy=r_foot_xy,
        shoulder_width=shoulder_width,
        footprint_xy=footprint_xy,
    )


def test_classify_body_part():
    assert classify_body_part("robot_0_r_wrist_link") == BodyPart.ARM_HAND
    assert classify_body_part("robot_0_l_upper_arm_link") == BodyPart.ARM_HAND
    assert classify_body_part("robot_0_r_elbow_link") == BodyPart.ARM_HAND
    assert classify_body_part("robot_0_l_calf_link") == BodyPart.LEG_FOOT
    assert classify_body_part("robot_0_r_ankle_roll_link") == BodyPart.LEG_FOOT
    assert classify_body_part("robot_0_torso_link") == BodyPart.TORSO_HEAD
    assert classify_body_part("robot_0_base_link") == BodyPart.TORSO_HEAD


def test_fall_and_getup_grace_tracking():
    dims = _kid_field()
    autoref = Autoref(dims)
    manager = PenaltyDetectorManager(dims)
    key = (Side.HOME, 1)

    upright = {key: _make_state(tilt_angle=0.05)}
    manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), upright, StepContacts())
    assert not manager.is_fallen(key)
    assert not manager.is_fallen_or_getting_up(key)

    # Robot tips past FALLEN_TILT_RAD.
    fallen = {key: _make_state(tilt_angle=1.2, z=0.15)}
    manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), fallen, StepContacts())
    assert manager.is_fallen(key)
    assert manager.is_fallen_or_getting_up(key)

    # Robot recovers upright: no longer fallen, but still inside get-up grace window.
    manager.update(0.2, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), upright, StepContacts())
    assert not manager.is_fallen(key)
    assert manager.is_fallen_or_getting_up(key)

    # Once grace window expires, robot is fully clear.
    manager.update(GETUP_GRACE_DURATION_S, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), upright, StepContacts())
    assert not manager.is_fallen_or_getting_up(key)


def test_sim_autoref_features_toggle():
    manager = PenaltyDetectorManager(_kid_field())
    assert manager.features == SimAutorefFeatures.ALL
    manager.features &= ~SimAutorefFeatures.PENALIZE_PUSHING
    assert not (manager.features & SimAutorefFeatures.PENALIZE_PUSHING)
    assert manager.features & SimAutorefFeatures.PENALIZE_BALL_HOLDING
    assert math.isclose(manager.field.length, 9.0)
    with pytest.raises(ValueError):
        SimAutorefFeatures("invalid")  # type: ignore[arg-type]


def test_observation_debug_logging_and_decision_info_logging():
    debug_msgs: list[str] = []
    info_msgs: list[str] = []

    class _Recorder:
        def debug(self, msg: str) -> None:
            debug_msgs.append(msg)

        def info(self, msg: str) -> None:
            info_msgs.append(msg)

    dims = _kid_field()
    autoref = Autoref(dims)
    manager = PenaltyDetectorManager(dims, logger=_Recorder())
    key = (Side.HOME, 1)

    # Fall -> recovery -> grace end emit observation debug logs.
    manager.update(
        0.1,
        autoref,
        autoref.snapshot(),
        (0.0, 0.0, 0.07),
        {key: _make_state(tilt_angle=1.2, z=0.15)},
        StepContacts(
            ball_arm_contacts={key: (0.1, 0.2, 0.07)},
            goal_contacts=frozenset({key}),
            opponent_contacts={(key, (Side.AWAY, 1)): 35.0},
        ),
    )
    manager.update(
        0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), {key: _make_state(tilt_angle=0.05)}, StepContacts()
    )
    manager.update(
        GETUP_GRACE_DURATION_S,
        autoref,
        autoref.snapshot(),
        (0.0, 0.0, 0.07),
        {key: _make_state(tilt_angle=0.05)},
        StepContacts(),
    )

    assert any("Observed fall: HOME #1" in m for m in debug_msgs)
    assert any("Observed upright recovery: HOME #1" in m for m in debug_msgs)
    assert any("Get-up grace window ended: HOME #1" in m for m in debug_msgs)
    assert any("Observed ball-arm contact" in m for m in debug_msgs)
    assert any("Observed goal contact" in m for m in debug_msgs)
    assert any("Observed opponent contact" in m and "35.0 N" in m for m in debug_msgs)

    manager.features &= ~SimAutorefFeatures.PENALIZE_PUSHING
    assert any("Updated sim penalty features" in m for m in info_msgs)


def _enter_playing(autoref: Autoref) -> None:
    assert autoref.start_kick_off()
    assert autoref.wait_for_set_play()
    assert autoref.free_set_play()


def _has_penalty(autoref: Autoref, side: Side, player: int, penalty: str) -> bool:
    return any(p.side == side and p.player == player and p.penalty == penalty for p in autoref.snapshot().penalties)


def test_incapable_robot_inactivity_and_head_scan_exemption():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT)
    key = (Side.HOME, 1)

    # Head scanning keeps the robot active indefinitely.
    scanning = {key: _make_state(head_joint_speed=0.2)}
    for _ in range(150):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), scanning, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")

    # Completely motionless while stopped does not accumulate inactivity.
    assert autoref.stop_play()
    idle = {key: _make_state()}
    for _ in range(150):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), idle, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")
    assert autoref.resume_play()

    # Motionless for 10s in live PLAYING triggers INCAPABLE_ROBOT.
    for _ in range(95):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), idle, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")
    for _ in range(10):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), idle, StepContacts())
    assert _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")


def test_incapable_robot_fallen_no_attempt_20s():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT)
    key = (Side.HOME, 1)

    fallen = {key: _make_state(tilt_angle=1.3, z=0.12)}
    for _ in range(195):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), fallen, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")

    for _ in range(10):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), fallen, StepContacts())
    assert _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")


def test_incapable_robot_failed_getup_attempts_and_disturbance_allowance():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT)
    key = (Side.HOME, 1)
    trying = {key: _make_state(tilt_angle=1.2, z=0.15, leg_joint_speed=1.0)}
    calm = {key: _make_state(tilt_angle=1.2, z=0.15, leg_joint_speed=0.0)}

    def _run_failed_attempt(*, disturbed: bool = False) -> None:
        contacts = StepContacts(opponent_contacts={(key, (Side.AWAY, 1)): 20.0}) if disturbed else StepContacts()
        for _ in range(5):
            manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), trying, contacts)
        for _ in range(12):
            manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), calm, StepContacts())

    # The robot first comes to rest after the fall.
    for _ in range(3):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), calm, StepContacts())

    # Attempt 1 is disturbed by an opponent -> limit increases from 3 to 4 attempts.
    _run_failed_attempt(disturbed=True)
    _run_failed_attempt()
    _run_failed_attempt()
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")

    # 4th failed attempt triggers the penalty.
    _run_failed_attempt()
    assert _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")


def test_incapable_robot_does_not_count_fall_motion_as_getup_attempt():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT)
    key = (Side.HOME, 1)
    trying = {key: _make_state(tilt_angle=1.2, z=0.15, leg_joint_speed=1.0)}
    calm = {key: _make_state(tilt_angle=1.2, z=0.15)}

    def _update(states: dict, ticks: int) -> None:
        for _ in range(ticks):
            manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), states, StepContacts())

    # The legs are still moving from walking when the robot falls, then it lies still.
    _update({key: _make_state(leg_joint_speed=2.0)}, 5)
    _update(trying, 3)
    _update(calm, 12)

    for _ in range(FALLEN_MAX_FAILED_ATTEMPTS - 1):
        _update(trying, 5)
        _update(calm, 12)
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")
    _update(trying, 5)
    _update(calm, 12)
    assert _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")


def test_incapable_robot_getup_right_after_fall_counts_as_attempt():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT)
    key = (Side.HOME, 1)
    trying = {key: _make_state(tilt_angle=1.2, z=0.15, leg_joint_speed=1.0)}

    # Without any pause after the fall, a long get-up must not be mistaken for lying around.
    for _ in range(round(FALLEN_NO_ATTEMPT_LIMIT_S / 0.1) + 10):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), trying, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")


@pytest.mark.parametrize("kick_off", [True, False])
def test_incapable_robot_inactivity_restarts_after_set_or_stop(kick_off: bool):
    dims = _kid_field()
    autoref = Autoref(dims)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT)
    idle = {(Side.HOME, 1): _make_state()}

    def _idle(seconds: float) -> None:
        for _ in range(round(seconds / 0.1)):
            manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), idle, StepContacts())

    before = INCAPABLE_INACTIVITY_LIMIT_S - 1.0
    if kick_off:
        assert autoref.start_kick_off()
        _idle(before)
        assert autoref.wait_for_set_play()
        _idle(2.0)
        assert autoref.free_set_play()
    else:
        _enter_playing(autoref)
        _idle(before)
        assert autoref.stop_play()
        _idle(2.0)
        assert autoref.resume_play()

    _idle(before)
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")
    _idle(2.0)
    assert _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")


def test_incapable_robot_wide_stance_ignores_forward_stride():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_INCAPABLE_ROBOT)
    key = (Side.HOME, 1)

    # Robot facing +x (yaw=0): large longitudinal stride along x (0.5m) with narrow lateral width (0.16m) is legal.
    stride = {
        key: _make_state(
            yaw=0.0,
            head_joint_speed=0.2,
            l_foot_xy=(-0.75, 0.08),
            r_foot_xy=(-1.25, -0.08),
            shoulder_width=0.22,
        )
    }
    for _ in range(120):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), stride, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")

    # Lateral foot separation of 0.40m > 1.5 * 0.22m = 0.33m for 10s triggers INCAPABLE_ROBOT.
    wide = {
        key: _make_state(
            yaw=0.0,
            head_joint_speed=0.2,
            l_foot_xy=(-1.0, 0.20),
            r_foot_xy=(-1.0, -0.20),
            shoulder_width=0.22,
        )
    }
    for _ in range(105):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), wide, StepContacts())
    assert _has_penalty(autoref, Side.HOME, 1, "INCAPABLE_ROBOT")


def test_goal_contact_penalizes_leaving_the_field_after_5s_with_debounce():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_GOAL_CONTACT)
    key = (Side.HOME, 1)
    states = {key: _make_state(x=-4.4, y=0.9)}
    touching = StepContacts(goal_contacts=frozenset({key}))

    # Brief contact (< 5s) followed by separation (> debounce) resets cleanly without penalty.
    for _ in range(30):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), states, touching)
    for _ in range(5):
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), states, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "LEAVING_THE_FIELD")

    # Sustained contact with brief single-tick chatter still reaches 5s and penalizes LEAVING_THE_FIELD.
    for tick in range(55):
        step_contacts = StepContacts() if tick == 20 else touching
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), states, step_contacts)
    assert _has_penalty(autoref, Side.HOME, 1, "LEAVING_THE_FIELD")


def test_arms_hands_penalizes_active_field_player_and_replaces_ball():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PLAYING_WITH_ARMS_HANDS)
    key = (Side.HOME, 1)

    # Passive (non-moving) arm touch is ignored.
    passive = {key: _make_state(arm_joint_speed=0.05)}
    cmds = manager.update(
        0.02,
        autoref,
        autoref.snapshot(),
        (1.0, 0.5, 0.07),
        passive,
        StepContacts(ball_arm_contacts={key: (0.8, 0.4, 0.07)}),
    )
    assert cmds == []
    assert not _has_penalty(autoref, Side.HOME, 1, "PLAYING_WITH_ARMS_HANDS")

    # Active arm swing into ball penalizes and emits PlaceBall at the contact location.
    active = {key: _make_state(arm_joint_speed=1.2)}
    cmds = manager.update(
        0.02,
        autoref,
        autoref.snapshot(),
        (1.5, 0.5, 0.07),
        active,
        StepContacts(ball_arm_contacts={key: (0.8, 0.4, 0.07)}),
    )
    assert _has_penalty(autoref, Side.HOME, 1, "PLAYING_WITH_ARMS_HANDS")
    assert len(cmds) == 1
    assert cmds[0].x == pytest.approx(0.8)
    assert cmds[0].y == pytest.approx(0.4)


def test_arms_hands_exempts_goalkeeper_in_own_penalty_area_and_fallen_players():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PLAYING_WITH_ARMS_HANDS)

    # Default goalkeeper is player #1. Inside HOME's own penalty area (x in [-4.5, -2.5], |y| <= 2.0): exempt.
    gk_key = (Side.HOME, 1)
    gk_in_box = {
        gk_key: _make_state(
            x=-3.5,
            y=0.0,
            l_foot_xy=(-3.5, 0.08),
            r_foot_xy=(-3.5, -0.08),
            arm_joint_speed=2.0,
        )
    }
    cmds = manager.update(
        0.02,
        autoref,
        autoref.snapshot(),
        (-3.2, 0.0, 0.07),
        gk_in_box,
        StepContacts(ball_arm_contacts={gk_key: (-3.2, 0.0, 0.07)}),
    )
    assert cmds == []
    assert not _has_penalty(autoref, Side.HOME, 1, "PLAYING_WITH_ARMS_HANDS")

    # Goalkeeper outside its own penalty area IS penalized for moving arms into the ball.
    gk_outside = {
        gk_key: _make_state(
            x=-1.0,
            y=0.0,
            l_foot_xy=(-1.0, 0.08),
            r_foot_xy=(-1.0, -0.08),
            arm_joint_speed=2.0,
        )
    }
    cmds = manager.update(
        0.02,
        autoref,
        autoref.snapshot(),
        (-0.8, 0.0, 0.07),
        gk_outside,
        StepContacts(ball_arm_contacts={gk_key: (-0.8, 0.0, 0.07)}),
    )
    assert _has_penalty(autoref, Side.HOME, 1, "PLAYING_WITH_ARMS_HANDS")
    assert len(cmds) == 1

    # Fallen field player (AWAY #2) touching the ball with moving arms during fall/get-up is exempt.
    away_key = (Side.AWAY, 2)
    fallen_away = {away_key: _make_state(side=Side.AWAY, player=2, x=1.0, tilt_angle=1.2, z=0.15, arm_joint_speed=2.5)}
    cmds = manager.update(
        0.02,
        autoref,
        autoref.snapshot(),
        (1.0, 0.1, 0.07),
        fallen_away,
        StepContacts(ball_arm_contacts={away_key: (1.0, 0.1, 0.07)}),
    )
    assert cmds == []
    assert not _has_penalty(autoref, Side.AWAY, 2, "PLAYING_WITH_ARMS_HANDS")


def _box_footprint(cx: float, cy: float, half_size: float = 0.25) -> tuple[tuple[float, float], ...]:
    return (
        (cx - half_size, cy - half_size),
        (cx + half_size, cy - half_size),
        (cx + half_size, cy + half_size),
        (cx - half_size, cy + half_size),
        (cx, cy),
    )


def test_convex_hull_and_circle_coverage_geometry():
    hull = convex_hull_2d(_box_footprint(0.0, 0.0, 0.2))
    assert len(hull) == 4
    r = 0.07
    disk = math.pi * r * r
    # Ball fully inside hull -> 100% covered.
    assert circle_polygon_intersection_area(0.0, 0.0, r, hull) == pytest.approx(disk, rel=1e-4)
    # Ball center on hull edge -> 50% covered.
    assert circle_polygon_intersection_area(0.2, 0.0, r, hull) == pytest.approx(0.5 * disk, rel=1e-4)
    # Ball outside hull -> 0% covered.
    assert circle_polygon_intersection_area(0.5, 0.0, r, hull) == pytest.approx(0.0, abs=1e-6)


def test_ball_holding_field_player_5s_and_goalkeeper_10s():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_BALL_HOLDING)

    # Field player (HOME #2) holding ball for 5s -> penalized and ball replaced.
    field_key = (Side.HOME, 2)
    ball = (-1.0, 0.0, 0.07)
    field_state = {field_key: _make_state(player=2, x=-1.0, y=0.0, footprint_xy=_box_footprint(-1.0, 0.0))}
    for _ in range(45):
        cmds = manager.update(0.1, autoref, autoref.snapshot(), ball, field_state, StepContacts())
        assert cmds == []
    assert not _has_penalty(autoref, Side.HOME, 2, "BALL_HOLDING")

    place_cmds = []
    for _ in range(10):
        place_cmds.extend(manager.update(0.1, autoref, autoref.snapshot(), ball, field_state, StepContacts()))
    assert _has_penalty(autoref, Side.HOME, 2, "BALL_HOLDING")
    assert len(place_cmds) == 1
    assert place_cmds[0].x == pytest.approx(-1.0)
    assert place_cmds[0].y == pytest.approx(0.0)

    # Goalkeeper (HOME #1) with one foot inside own penalty area is allowed up to 10s, not 5s.
    gk_key = (Side.HOME, 1)
    gk_ball = (-2.5, 0.0, 0.07)
    gk_state = {
        gk_key: _make_state(
            player=1,
            x=-2.5,
            y=0.0,
            l_foot_xy=(-2.6, 0.08),  # inside penalty area (x in [-4.5, -2.5])
            r_foot_xy=(-2.4, -0.08),  # outside penalty area
            footprint_xy=_box_footprint(-2.5, 0.0),
        )
    }
    for _ in range(85):
        manager.update(0.1, autoref, autoref.snapshot(), gk_ball, gk_state, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 1, "BALL_HOLDING")

    for _ in range(20):
        manager.update(0.1, autoref, autoref.snapshot(), gk_ball, gk_state, StepContacts())
    assert _has_penalty(autoref, Side.HOME, 1, "BALL_HOLDING")


def test_ball_holding_quick_release_hysteresis_and_exemptions():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_BALL_HOLDING)

    # Repeatedly holding for 3s and releasing for 1s does NOT reset the clock (1:1 decay).
    key = (Side.HOME, 2)
    holding = {key: _make_state(player=2, x=0.0, y=0.0, footprint_xy=_box_footprint(0.0, 0.0))}
    ball_in = (0.0, 0.0, 0.07)
    ball_out = (1.0, 0.0, 0.07)
    for _ in range(30):
        manager.update(0.1, autoref, autoref.snapshot(), ball_in, holding, StepContacts())
    for _ in range(10):
        manager.update(0.1, autoref, autoref.snapshot(), ball_out, holding, StepContacts())
    assert not _has_penalty(autoref, Side.HOME, 2, "BALL_HOLDING")
    # Remaining hold time is 2.0s; another 3.2s exceeds the 5.0s limit.
    for _ in range(32):
        manager.update(0.1, autoref, autoref.snapshot(), ball_in, holding, StepContacts())
    assert _has_penalty(autoref, Side.HOME, 2, "BALL_HOLDING")

    # Fallen robot covering the ball is exempt from Ball Holding.
    away_fallen = (Side.AWAY, 2)
    fallen_state = {
        away_fallen: _make_state(
            side=Side.AWAY,
            player=2,
            x=1.0,
            y=0.0,
            tilt_angle=1.3,
            z=0.12,
            footprint_xy=_box_footprint(1.0, 0.0),
        )
    }
    for _ in range(80):
        manager.update(0.1, autoref, autoref.snapshot(), (1.0, 0.0, 0.07), fallen_state, StepContacts())
    assert not _has_penalty(autoref, Side.AWAY, 2, "BALL_HOLDING")

    # Ball stuck between a robot's legs (leg contact + between feet) is exempt so CLEAR_BALL handles it.
    away_stuck = (Side.AWAY, 3)
    stuck_state = {
        away_stuck: _make_state(
            side=Side.AWAY,
            player=3,
            x=2.0,
            y=0.0,
            l_foot_xy=(2.0, 0.10),
            r_foot_xy=(2.0, -0.10),
            footprint_xy=_box_footprint(2.0, 0.0),
        )
    }
    leg_contacts = StepContacts(ball_leg_contacts=frozenset({away_stuck}))
    for _ in range(80):
        manager.update(0.1, autoref, autoref.snapshot(), (2.0, 0.0, 0.07), stuck_state, leg_contacts)
    assert not _has_penalty(autoref, Side.AWAY, 3, "BALL_HOLDING")


def test_pushing_forceful_destabilization_and_ball_replacement():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)

    home_p = (Side.HOME, 2)
    away_p = (Side.AWAY, 2)
    pair = canonical_player_pair(home_p, away_p)
    ball_start = (0.0, 0.2, 0.07)

    # HOME #2 runs into the back of stationary AWAY #2 with high force.
    states_hit = {
        home_p: _make_state(side=Side.HOME, player=2, x=-0.3, y=0.0, yaw=0.0, vx=0.25),
        away_p: _make_state(side=Side.AWAY, player=2, x=0.0, y=0.0, yaw=0.0, vx=0.0, tilt_angle=0.05),
    }
    cmds = manager.update(
        0.1, autoref, autoref.snapshot(), ball_start, states_hit, StepContacts(opponent_contacts={pair: 40.0})
    )
    assert cmds == []
    assert not _has_penalty(autoref, Side.HOME, 2, "PUSHING")

    # Even after contact separates, victim destabilizes 0.2s later and the ball was knocked away ->
    # penalize HOME #2 (not AWAY #2) and replace ball to where it was at the infraction start.
    states_fall = {
        home_p: _make_state(side=Side.HOME, player=2, x=-0.25, y=0.0, yaw=0.0, vx=0.10),
        away_p: _make_state(side=Side.AWAY, player=2, x=0.1, y=0.0, yaw=0.0, vx=0.15, tilt_angle=0.65),
    }
    ball_moved = (0.8, 0.5, 0.07)
    cmds = manager.update(0.1, autoref, autoref.snapshot(), ball_moved, states_fall, StepContacts())
    assert _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    assert not _has_penalty(autoref, Side.AWAY, 2, "PUSHING")
    assert len(cmds) == 1
    assert cmds[0].x == pytest.approx(0.0)
    assert cmds[0].y == pytest.approx(0.2)


def test_pushing_ignores_bumping_into_an_already_fallen_robot():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)
    home_p = (Side.HOME, 2)
    away_p = (Side.AWAY, 2)
    hit = StepContacts(opponent_contacts={canonical_player_pair(home_p, away_p): 40.0})
    ball = (0.0, 0.2, 0.07)

    def _states(tilt: float, z: float) -> dict:
        return {
            home_p: _make_state(side=Side.HOME, player=2, x=-0.3, vx=0.25),
            away_p: _make_state(side=Side.AWAY, player=2, x=0.0, tilt_angle=tilt, z=z),
        }

    for _ in range(10):
        manager.update(0.1, autoref, autoref.snapshot(), ball, _states(1.3, 0.12), StepContacts())
    for _ in range(10):
        manager.update(0.1, autoref, autoref.snapshot(), ball, _states(1.3, 0.12), hit)
    assert not _has_penalty(autoref, Side.HOME, 2, "PUSHING")

    # Pushing the same robot over again after it got up is a foul, even if the contact never ended.
    manager.update(0.1, autoref, autoref.snapshot(), ball, _states(0.05, 0.385), hit)
    assert not _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    manager.update(0.1, autoref, autoref.snapshot(), ball, _states(1.3, 0.12), hit)
    assert _has_penalty(autoref, Side.HOME, 2, "PUSHING")


def test_pushing_contact_across_a_stop_starts_over():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)
    home_p = (Side.HOME, 2)
    away_p = (Side.AWAY, 2)
    contact = StepContacts(opponent_contacts={canonical_player_pair(home_p, away_p): 5.0})
    states = {
        home_p: _make_state(side=Side.HOME, player=2, x=-0.3, vx=0.25),
        away_p: _make_state(side=Side.AWAY, player=2, x=0.0),
    }

    def _push(seconds: float, ball: tuple[float, float, float]) -> list:
        commands = []
        for _ in range(round(seconds / 0.1)):
            commands += manager.update(0.1, autoref, autoref.snapshot(), ball, states, contact)
        return commands

    before = PUSH_SUSTAINED_LIMIT_S - 1.0
    restart_ball = (1.0, 3.0, 0.07)
    assert _push(before, (0.0, 0.2, 0.07)) == []
    assert autoref.stop_play()
    assert _push(1.0, restart_ball) == []
    assert autoref.resume_play()

    assert _push(before, restart_ball) == []
    assert not _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    # The foul is called for the contact since the restart and leaves the ball where it is.
    assert _push(2.0, restart_ball) == []
    assert _has_penalty(autoref, Side.HOME, 2, "PUSHING")


def test_pushing_sustained_minimal_force_and_front_to_front_rules():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)

    home_p = (Side.HOME, 2)
    away_p = (Side.AWAY, 2)
    pair = canonical_player_pair(home_p, away_p)
    ball = (2.0, 2.0, 0.07)

    # Balanced front-to-front contact between two equally moving robots is NOT pushing.
    balanced_front = {
        home_p: _make_state(side=Side.HOME, player=2, x=-0.15, y=0.0, yaw=0.0, vx=0.10),
        away_p: _make_state(side=Side.AWAY, player=2, x=0.15, y=0.0, yaw=math.pi, vx=-0.10),
    }
    light_contact = StepContacts(opponent_contacts={pair: 5.0})
    for _ in range(70):
        manager.update(0.1, autoref, autoref.snapshot(), ball, balanced_front, light_contact)
    assert not _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    assert not _has_penalty(autoref, Side.AWAY, 2, "PUSHING")

    # Separate cleanly to end episode.
    for _ in range(5):
        manager.update(0.1, autoref, autoref.snapshot(), ball, balanced_front, StepContacts())

    # Sustained minimal-force pushing by HOME #2 into stationary AWAY #2 for > 5s triggers PUSHING on HOME #2 only.
    pushing_stationary = {
        home_p: _make_state(side=Side.HOME, player=2, x=-0.15, y=0.0, yaw=0.0, vx=0.08),
        away_p: _make_state(side=Side.AWAY, player=2, x=0.15, y=0.0, yaw=math.pi, vx=0.0),
    }
    for _ in range(45):
        manager.update(0.1, autoref, autoref.snapshot(), ball, pushing_stationary, light_contact)
    assert not _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    for _ in range(10):
        manager.update(0.1, autoref, autoref.snapshot(), ball, pushing_stationary, light_contact)
    assert _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    assert not _has_penalty(autoref, Side.AWAY, 2, "PUSHING")


def test_pushing_kicking_robot_and_stationary_exemptions():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)

    home_p = (Side.HOME, 3)
    away_p = (Side.AWAY, 3)
    pair = canonical_player_pair(home_p, away_p)
    ball = (0.15, 0.0, 0.07)

    # HOME #3 is kicking a nearby ball while stationary AWAY #3 stands beside it -> neither is penalized.
    kicking_states = {
        home_p: _make_state(side=Side.HOME, player=3, x=0.0, y=0.0, yaw=0.0, vx=0.05, leg_joint_speed=1.5),
        away_p: _make_state(side=Side.AWAY, player=3, x=0.25, y=0.1, yaw=math.pi, vx=0.0, tilt_angle=0.05),
    }
    for _ in range(60):
        manager.update(
            0.1, autoref, autoref.snapshot(), ball, kicking_states, StepContacts(opponent_contacts={pair: 35.0})
        )
    assert not _has_penalty(autoref, Side.HOME, 3, "PUSHING")
    assert not _has_penalty(autoref, Side.AWAY, 3, "PUSHING")


def _trigger_forceful_push(
    manager: PenaltyDetectorManager,
    autoref: Autoref,
    *,
    offender_x: float,
    offender_y: float,
    ball: tuple[float, float, float] = (0.0, 0.0, 0.07),
) -> None:
    home_p = (Side.HOME, 2)
    away_p = (Side.AWAY, 2)
    pair = canonical_player_pair(home_p, away_p)
    hit = {
        home_p: _make_state(side=Side.HOME, player=2, x=offender_x, y=offender_y, yaw=0.0, vx=0.25),
        away_p: _make_state(side=Side.AWAY, player=2, x=offender_x + 0.25, y=offender_y, yaw=0.0, vx=0.0),
    }
    fall = {
        home_p: _make_state(side=Side.HOME, player=2, x=offender_x + 0.05, y=offender_y, yaw=0.0, vx=0.10),
        away_p: _make_state(
            side=Side.AWAY, player=2, x=offender_x + 0.35, y=offender_y, yaw=0.0, vx=0.15, tilt_angle=0.70
        ),
    }
    manager.update(0.1, autoref, autoref.snapshot(), ball, hit, StepContacts(opponent_contacts={pair: 45.0}))
    manager.update(0.1, autoref, autoref.snapshot(), ball, fall, StepContacts())


def test_pushing_open_field_awards_direct_free_kick_and_resumes_play():
    dims = _kid_field()
    autoref = Autoref(dims, config=AutorefConfig(features=Features.PLACE_BALL, time_until_resume=0.5))
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)

    # As in the simulator, the Autoreferee has observed the running game before the foul.
    autoref.step(0.1, (0.0, 0.0, 0.07), {})
    _trigger_forceful_push(manager, autoref, offender_x=0.0, offender_y=0.0)
    snap = autoref.snapshot()
    assert _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    assert snap.state == "PLAYING"
    assert snap.set_play == "DIRECT_FREE_KICK"
    assert snap.kicking_side == Side.AWAY
    assert snap.stopped

    # Advance both Autoref and PenaltyDetectorManager past time_until_resume -> play resumes cleanly.
    poses = {(Side.AWAY, 2): PlayerPose(x=0.5, y=0.0, theta=math.pi, radius=0.15)}
    states = {(Side.AWAY, 2): _make_state(side=Side.AWAY, player=2, x=0.5, y=0.0, yaw=math.pi)}
    for _ in range(6):
        autoref.step(0.1, (0.0, 0.0, 0.07), poses)
        manager.update(0.1, autoref, autoref.snapshot(), (0.0, 0.0, 0.07), states, StepContacts())

    snap_after = autoref.snapshot()
    assert snap_after.state == "PLAYING"
    assert snap_after.set_play == "DIRECT_FREE_KICK"
    assert snap_after.kicking_side == Side.AWAY
    assert not snap_after.stopped


def test_pushing_free_kick_resumes_only_after_the_ball_is_placed():
    dims = _kid_field()
    autoref = Autoref(dims, config=AutorefConfig(features=Features.PLACE_BALL, time_until_resume=0.5))
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)
    autoref.step(0.1, (0.0, 0.0, 0.07), {})
    _trigger_forceful_push(manager, autoref, offender_x=0.0, offender_y=0.0)
    assert autoref.snapshot().stopped

    # A robot blocks the spot, so the Autoreferee waits before it places the ball next to it.
    ball = (0.0, 0.0, 0.07)
    poses = {(Side.AWAY, 2): PlayerPose(x=0.0, y=0.0, theta=0.0, radius=0.15)}
    placed = False
    for tick in range(60):
        placements = [c for c in autoref.step(0.1, ball, poses) if isinstance(c, Command.PlaceBall)]
        manager.update(0.1, autoref, autoref.snapshot(), ball, {}, StepContacts())
        if placements:
            assert tick > 10
            placed = True
            assert autoref.snapshot().stopped
            ball = (placements[-1].x, placements[-1].y, placements[-1].z)
        elif placed:
            break
        else:
            assert autoref.snapshot().stopped
    assert placed
    assert math.hypot(ball[0], ball[1]) > 0.15
    assert not autoref.snapshot().stopped


def test_pushing_in_own_penalty_area_awards_penalty_kick():
    dims = _kid_field()
    autoref = Autoref(dims)
    _enter_playing(autoref)
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)

    # HOME defends -x; HOME's penalty area is x in [-4.5, -2.5], |y| <= 2.0.
    _trigger_forceful_push(manager, autoref, offender_x=-3.5, offender_y=0.5)
    snap = autoref.snapshot()
    assert _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    assert snap.state == "READY"
    assert snap.set_play == "PENALTY_KICK"
    assert snap.kicking_side == Side.AWAY
    assert not snap.stopped


def test_pushing_during_active_free_kick_or_ready_does_not_award_new_restart():
    dims = _kid_field()
    # Case 1: Pushing during an existing THROW_IN (§ 13.3.2) -> removal penalty only, no new free kick.
    autoref = Autoref(dims)
    _enter_playing(autoref)
    assert autoref.apply(FinishSetPlay())
    assert autoref.apply(StartSetPlay(SetPlay.THROW_IN, side=Side.HOME))
    assert autoref.resume_play()
    manager = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)

    _trigger_forceful_push(manager, autoref, offender_x=0.0, offender_y=0.0)
    snap = autoref.snapshot()
    assert _has_penalty(autoref, Side.HOME, 2, "PUSHING")
    assert snap.set_play == "THROW_IN"
    assert snap.kicking_side == Side.HOME

    # Case 2: Pushing during READY -> removal penalty only, stays in READY without starting a Penalty Kick.
    autoref_ready = Autoref(dims)
    assert autoref_ready.start_kick_off()
    manager_ready = PenaltyDetectorManager(dims, features=SimAutorefFeatures.PENALIZE_PUSHING)
    _trigger_forceful_push(manager_ready, autoref_ready, offender_x=-3.5, offender_y=0.0)
    snap_ready = autoref_ready.snapshot()
    assert _has_penalty(autoref_ready, Side.HOME, 2, "PUSHING")
    assert snap_ready.state == "READY"
    assert snap_ready.set_play == "NONE"
