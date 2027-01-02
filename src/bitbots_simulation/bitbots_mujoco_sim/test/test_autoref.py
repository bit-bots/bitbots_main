import pytest
from bitbots_mujoco_sim.autoref import Autoref, AutorefConfig, load_competition_params
from bitbots_mujoco_sim.game_setup import compute_robot_metadata
from game_controller import Command, Features, FieldDimensions, PlayerPose, Side


def _kid_field_dimensions() -> FieldDimensions:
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


def _advance_to_playing(autoref: Autoref, players: dict[tuple[Side, int], PlayerPose]) -> list[Command]:
    """Drive the autoref from Initial through Ready and Set into Playing."""
    all_commands: list[Command] = []
    # Trigger initial walk-in and let it complete.
    for _ in range(40):
        all_commands.extend(autoref.step(0.1, (0.0, 0.0, 0.07), players))
    assert autoref.start_kick_off()
    assert autoref.snapshot().state == "READY"

    # In Ready, SWITCH_TO_SET triggers early once players have moved and then come to rest
    # for time_until_switch_to_set seconds. Nudge one player after the initial grace window.
    for step_idx in range(80):
        step_players = dict(players)
        if step_idx == 25:
            p = step_players[(Side.HOME, 1)]
            step_players[(Side.HOME, 1)] = PlayerPose(p.x + 0.05, p.y, p.theta, p.radius)
        cmds = autoref.step(0.1, (0.0, 0.0, 0.07), step_players)
        all_commands.extend(cmds)
        if autoref.snapshot().state == "PLAYING":
            break
    assert autoref.snapshot().state == "PLAYING"
    return all_commands


def test_load_competition_params_rejects_unknown():
    with pytest.raises(ValueError, match="Unknown GameController competition"):
        load_competition_params("nonexistent_competition")


def test_autoref_initialization_selects_goalkeepers_and_sides():
    metadata = compute_robot_metadata((2, 2), 9.0, 6.0)
    autoref = Autoref(_kid_field_dimensions(), robot_metadata=metadata)
    snap = autoref.snapshot()

    assert snap.phase == "NORMAL"
    assert snap.state == "INITIAL"
    assert snap.first_half is True
    assert snap.home_score == 0
    assert snap.away_score == 0
    # In world.py TEAM_ROLE_ORDER, goalie is bot_id 2 for both teams.
    assert snap.home_goalkeeper == 2
    assert snap.away_goalkeeper == 2
    # HOME_DEFENDS_RIGHT_GOAL means Home defends -x (not the +x "left" goal).
    assert snap.home_defends_left_goal is False


def test_autoref_kickoff_and_goal_scoring_alignment():
    metadata = compute_robot_metadata((2, 2), 9.0, 6.0)
    # Place players legally in their own halves: Home in x < 0, Away in x > 0.
    players = {
        (Side.HOME, 1): PlayerPose(-1.0, 0.0, 0.0, 0.2),
        (Side.HOME, 2): PlayerPose(-4.0, 0.0, 0.0, 0.2),
        (Side.AWAY, 1): PlayerPose(1.0, 0.0, 3.14, 0.2),
        (Side.AWAY, 2): PlayerPose(4.0, 0.0, 3.14, 0.2),
    }
    autoref = Autoref(
        _kid_field_dimensions(),
        robot_metadata=metadata,
        config=AutorefConfig(
            # Disable INVALID_GOAL so dragging the ball straight into the goal counts.
            features=Features.ALL & ~Features.INVALID_GOAL & ~Features.PICK_UP_ABSENT_PLAYERS,
        ),
    )

    commands = _advance_to_playing(autoref, players)
    assert any(isinstance(c, Command.Whistle) for c in commands)

    # Home attacks +x: ball entering +x goal awards a goal to Home.
    autoref.step(0.1, (4.7, 0.0, 0.07), players)
    snap = autoref.snapshot()
    assert snap.home_score == 1
    assert snap.away_score == 0
    assert snap.state == "READY"
    assert snap.kicking_side == Side.AWAY


def test_autoref_ball_out_over_touchline_places_ball_for_throw_in():
    metadata = compute_robot_metadata((2, 2), 9.0, 6.0)
    players = {
        (Side.HOME, 1): PlayerPose(-1.0, 0.0, 0.0, 0.2),
        (Side.HOME, 2): PlayerPose(-4.0, 0.0, 0.0, 0.2),
        (Side.AWAY, 1): PlayerPose(1.0, 0.0, 3.14, 0.2),
        (Side.AWAY, 2): PlayerPose(4.0, 0.0, 3.14, 0.2),
    }
    autoref = Autoref(
        _kid_field_dimensions(),
        robot_metadata=metadata,
        config=AutorefConfig(features=Features.ALL & ~Features.PICK_UP_ABSENT_PLAYERS),
    )
    _advance_to_playing(autoref, players)

    # Home touches the ball, then it crosses the +y touchline -> throw-in for Away.
    autoref.step(0.1, (0.5, 0.0, 0.07), players, ball_contacts=[(Side.HOME, 1)])
    commands = autoref.step(0.1, (0.5, 3.2, 0.07), players)

    snap = autoref.snapshot()
    assert snap.set_play == "THROW_IN"
    assert snap.kicking_side == Side.AWAY
    assert snap.stopped is True
    place_ball_cmds = [c for c in commands if isinstance(c, Command.PlaceBall)]
    assert len(place_ball_cmds) == 1
    assert place_ball_cmds[0].x == pytest.approx(0.5)
    assert place_ball_cmds[0].y == pytest.approx(2.975)


def test_autoref_stop_resume_and_feature_toggle():
    metadata = compute_robot_metadata((1, 1), 9.0, 6.0)
    players = {
        (Side.HOME, 1): PlayerPose(-1.0, 0.0, 0.0, 0.2),
        (Side.AWAY, 1): PlayerPose(1.0, 0.0, 3.14, 0.2),
    }
    autoref = Autoref(
        _kid_field_dimensions(),
        robot_metadata=metadata,
        config=AutorefConfig(features=Features.ALL & ~Features.PICK_UP_ABSENT_PLAYERS),
    )
    _advance_to_playing(autoref, players)

    assert autoref.stop_play()
    assert autoref.snapshot().stopped is True
    assert autoref.resume_play()
    assert autoref.snapshot().stopped is False

    new_features = Features.BALL_OUT | Features.PLACE_BALL
    autoref.features = new_features
    assert autoref.features == new_features
