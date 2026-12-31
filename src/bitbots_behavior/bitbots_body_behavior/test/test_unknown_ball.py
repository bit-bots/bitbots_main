"""Tests the behavior elements that are evaluated before we know if there is a ball."""

from unittest.mock import MagicMock

import pytest
from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_body_behavior import behavior_dsd
from bitbots_body_behavior.body_behavior import BodyDSD
from dynamic_stack_decider import DSD


@pytest.fixture
def blackboard():
    blackboard = MagicMock()
    blackboard.world_model.is_ball_position_known.return_value = False
    blackboard.world_model.get_ball_position_xy.side_effect = AssertionError
    blackboard.world_model.get_ball_position_uv.side_effect = AssertionError
    return blackboard


@pytest.fixture
def dsd():
    # Let the DSD load the elements. It uses other module names than a normal import, and mixing both breaks beartype.
    dsd = DSD(object())
    dsd.register_actions(behavior_dsd.actions.__path__[0])
    dsd.register_decisions(behavior_dsd.decisions.__path__[0])
    return dsd


def test_second_ball_touch_is_allowed_without_ball(blackboard, dsd):
    # Conditions under which the ball movement is checked
    blackboard.misc.no_second_ball_contact = True
    blackboard.misc.ball_movement_detection_start_ball_position = (0.0, 0.0)
    blackboard.team_data.get_number_of_active_field_players.return_value = 3
    blackboard.team_data.is_team_mate_kicking.return_value = False
    blackboard.gamestate.was_last_kicking_team.return_value = True
    assert dsd.decisions["SecondBallTouchAllowed"](blackboard, MagicMock(), {}).perform() == "YES"


def test_unknown_ball_is_not_dangerous(blackboard, dsd):
    assert dsd.decisions["BallDangerous"](blackboard, MagicMock(), {"radius": 1.3}).perform() == "NO"


def test_turn_uses_default_direction_without_ball(blackboard, dsd):
    assert dsd.actions["TurnLastSeenBallSide"](blackboard, MagicMock(), {"max_speed": 0.5}).max_speed == 0.5


def test_cache_is_cleared_after_failed_step():
    # Skip the constructor, as it needs a running parameter blackboard
    body = BodyDSD.__new__(BodyDSD)
    body.node = MagicMock()
    body.dsd = MagicMock()
    body.dsd.blackboard = MagicMock(spec=BodyBlackboard)
    body.dsd.update.side_effect = RuntimeError("failed step")
    body.loop()
    body.dsd.blackboard.clear_cache.assert_called_once()
