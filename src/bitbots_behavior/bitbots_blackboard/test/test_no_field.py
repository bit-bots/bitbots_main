"""Checks that the capsules work without a field and say so if one is needed."""

from unittest.mock import MagicMock, Mock

import pytest
from bitbots_blackboard.capsules import costmap_capsule, positioning_capsule, world_model_capsule
from bitbots_blackboard.capsules.costmap_capsule import CostmapCapsule
from bitbots_blackboard.capsules.pathfinding_capsule import PathfindingCapsule
from bitbots_blackboard.capsules.positioning_capsule import PositioningCapsule
from bitbots_blackboard.capsules.world_model_capsule import NoFieldError, WorldModelCapsule
from soccer_vision_3d_msgs.msg import Robot, RobotArray

FIELD_PARAMETERS = {
    "field.size.x": 9.0,
    "field.size.y": 6.0,
    "field.goal.width": 1.8,
    "field.markings.penalty_area.size.x": 2.0,
}
FIELD_PROPERTIES = ["field_length", "field_width", "goal_width", "penalty_area_size_x"]
NO_ESTIMATE = 9999.0

COSTMAP_CONFIG = {
    "map_margin": 1.0,
    "obstacle_costmap_smoothing_sigma": 1.5,
    "obstacle_cost": 2.0,
    "goalpost_safety_distance": 0.05,
    "keep_out_border": 0.2,
    "in_field_value_our_side": 1.5,
    "corner_value": 1.0,
    "goalpost_value": 0.5,
    "goal_value": 0.0,
    "base_costmap_smoothing_sigma": 1.0,
}


@pytest.mark.parametrize("name", FIELD_PROPERTIES)
def test_field_dimensions(monkeypatch, name):
    assert getattr(make_blackboard(monkeypatch, field_available=True).world_model, name) in FIELD_PARAMETERS.values()

    with pytest.raises(NoFieldError):
        getattr(make_blackboard(monkeypatch, field_available=False).world_model, name)


@pytest.mark.parametrize("field_available", [True, False])
def test_costmap_is_only_published_on_a_field(monkeypatch, field_available):
    blackboard = make_blackboard(monkeypatch, field_available)
    costmap = CostmapCapsule(blackboard.node, blackboard)
    costmap.costmap_publisher = Mock()

    costmap.robot_callback(RobotArray(robots=[Robot()]))

    assert costmap.costmap_publisher.publish.called == field_available


def test_formation_needs_a_field(monkeypatch):
    blackboard = make_blackboard(monkeypatch, field_available=False)
    positioning = PositioningCapsule(blackboard.node, blackboard)

    with pytest.raises(NoFieldError):
        positioning.get_formation_assignment()


@pytest.mark.parametrize("field_available", [True, False])
def test_time_to_ball_is_only_estimated_on_a_field(monkeypatch, field_available):
    blackboard = make_blackboard(monkeypatch, field_available)
    # We are sure about the ball, so the field is the only thing that might be missing
    monkeypatch.setattr(blackboard.world_model, "ball_has_been_seen", lambda: True)
    monkeypatch.setattr(blackboard.world_model, "get_current_position_pose_stamped", Mock())
    # Skip the constructor, as it needs a running path planning
    pathfinding = PathfindingCapsule.__new__(PathfindingCapsule)
    pathfinding._blackboard = blackboard
    monkeypatch.setattr(pathfinding, "get_ball_goal", Mock())
    monkeypatch.setattr(pathfinding, "time_from_pose_to_pose", lambda _start, _goal: 5.0)

    pathfinding.calculate_time_to_ball()

    assert blackboard.team_data.own_time_to_ball == (5.0 if field_available else NO_ESTIMATE)


def make_blackboard(monkeypatch, field_available: bool) -> MagicMock:
    """Creates a mocked blackboard with a real world model"""

    def get_parameters(_node, _other_node_name, names):
        assert field_available, "There are no field dimensions to ask for"
        return {name: FIELD_PARAMETERS[name] for name in names}

    for module in (world_model_capsule, costmap_capsule, positioning_capsule):
        monkeypatch.setattr(module, "get_parameters_from_other_node", get_parameters)
    monkeypatch.setattr(world_model_capsule, "is_field_available", lambda _node: field_available)
    monkeypatch.setattr(costmap_capsule, "get_parameter_dict", lambda _node, _prefix: COSTMAP_CONFIG)
    # The formation parameters are not relevant here, any number will do
    monkeypatch.setattr(positioning_capsule, "get_parameter_dict", lambda _node, _prefix: MagicMock())
    monkeypatch.setattr(positioning_capsule, "fields", lambda _params: [])

    blackboard = MagicMock()
    blackboard.node.get_parameter = lambda name: Mock(value=name if name.endswith("_frame") else 1.0)
    blackboard.world_model = WorldModelCapsule(blackboard.node, blackboard)
    return blackboard
