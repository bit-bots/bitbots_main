"""Tests which ball the world model reports, depending on what the ball filter and the teammates provide."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
import tf2_ros as tf2
from bitbots_blackboard.capsules import world_model_capsule
from bitbots_blackboard.capsules.world_model_capsule import WorldModelCapsule
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.time import Time
from tf2_geometry_msgs import PointStamped

TIMEOUT = 2.0
MAX_COVARIANCE = 2.0
PARAMETERS = {
    "base_footprint_frame": "base_footprint",
    "map_frame": "map",
    "ball_max_covariance": MAX_COVARIANCE,
    "ball_message_timeout": TIMEOUT,
    "map_margin": 1.0,
}


class World:
    """World model with a stubbed node, clock, transform and team."""

    def __init__(self):
        self.time = 100.0
        self.teammate_ball = None
        node = MagicMock()
        node.get_parameter.side_effect = lambda name: SimpleNamespace(value=PARAMETERS[name])
        node.get_clock.return_value.now.side_effect = lambda: Time(nanoseconds=int(self.time * 1e9))
        self.blackboard = MagicMock()
        # The filter frame and the map frame are identical in this test
        self.blackboard.tf_buffer.transform.side_effect = self._to_map
        self.blackboard.team_data.get_teammate_ball.side_effect = lambda: self.teammate_ball
        self.blackboard.team_data.teammate_ball_is_valid.side_effect = lambda: self.teammate_ball is not None
        self.capsule = WorldModelCapsule(node, self.blackboard)

    @staticmethod
    def _to_map(ball, frame):
        ball.header.frame_id = frame
        return ball

    def receive_ball(self, x, y, covariance):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "odom"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.covariance = (np.eye(6) * covariance).flatten()
        self.capsule.ball_filtered_callback(msg)
        self.capsule.clear_cache()

    def advance(self, seconds):
        self.time += seconds
        self.capsule.clear_cache()


@pytest.fixture
def world(monkeypatch):
    monkeypatch.setattr(
        world_model_capsule, "get_parameters_from_other_node", lambda _node, _name, keys: dict.fromkeys(keys, 1.0)
    )
    return World()


def test_no_ball_before_first_filter_message(world):
    assert not world.capsule.ball_seen_self()
    assert not world.capsule.ball_has_been_seen()
    assert not world.capsule.is_ball_position_known()
    assert world.capsule.get_best_ball_point_stamped() is None
    with pytest.raises(AssertionError):
        world.capsule.get_ball_position_xy()
    with pytest.raises(AssertionError):
        world.capsule.get_ball_position_uv()


def test_certain_ball_is_seen(world):
    world.receive_ball(3.0, 1.0, MAX_COVARIANCE / 2)
    assert world.capsule.ball_seen_self()
    assert world.capsule.get_ball_position_xy() == (3.0, 1.0)


def test_uncertain_ball_is_known_but_not_seen(world):
    world.receive_ball(3.0, 1.0, MAX_COVARIANCE * 2)
    assert not world.capsule.ball_seen_self()
    assert world.capsule.is_ball_position_known()


def test_outdated_ball_is_not_seen_until_filter_returns(world):
    world.receive_ball(3.0, 1.0, MAX_COVARIANCE / 2)
    world.advance(TIMEOUT / 2)
    assert world.capsule.ball_seen_self()

    world.advance(TIMEOUT)
    assert not world.capsule.ball_seen_self()
    # The last position is still available, e.g. to search in its direction
    assert world.capsule.get_ball_position_xy() == (3.0, 1.0)

    world.receive_ball(2.0, 0.0, MAX_COVARIANCE / 2)
    assert world.capsule.ball_seen_self()


def test_ball_that_can_not_be_transformed_is_not_used(world):
    world.blackboard.tf_buffer.transform.side_effect = tf2.LookupException("no map")
    world.receive_ball(3.0, 1.0, MAX_COVARIANCE / 2)
    assert not world.capsule.ball_seen_self()
    assert not world.capsule.is_ball_position_known()


@pytest.mark.parametrize("own_ball_outdated", [False, True])
def test_teammate_ball_is_used_without_trusted_own_ball(world, own_ball_outdated):
    if own_ball_outdated:
        world.receive_ball(3.0, 1.0, MAX_COVARIANCE / 2)
        world.advance(TIMEOUT * 2)
    world.teammate_ball = PointStamped()
    world.teammate_ball.header.frame_id = "map"
    world.teammate_ball.point.x = -1.0
    assert not world.capsule.ball_seen_self()
    assert world.capsule.ball_has_been_seen()
    assert world.capsule.get_ball_position_xy() == (-1.0, 0.0)
