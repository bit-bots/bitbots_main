import math

import pytest
from bitbots_mujoco_sim.autoref import Autoref
from bitbots_mujoco_sim.autoref_penalties import (
    GETUP_GRACE_DURATION_S,
    BodyPart,
    PenaltyDetectorManager,
    RobotPhysicalState,
    SimAutorefFeatures,
    StepContacts,
    classify_body_part,
)
from game_controller import FieldDimensions, Side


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
