from unittest.mock import Mock

import pytest
import tf2_ros as tf2
from bitbots_path_planning import NodeWithConfig, planner
from bitbots_path_planning.path_planning_parameters import bitbots_path_planning as gen_params
from bitbots_path_planning.planner import VisibilityPlanner
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.time import Time

FIELD_PARAMETERS = {"field.size.x": 9.0, "field.goal.width": 1.8, "field.goal.depth": 0.5}


def test_goals_are_obstacles_on_a_field(monkeypatch, node, tf2_buffer):
    visibility_planner = setup_planner(monkeypatch, node, tf2_buffer, field_available=True)

    assert len(visibility_planner.goal_obstacles) == 2
    assert len(plan_through_goal(visibility_planner)) > 3


def test_no_goal_obstacles_without_a_field(monkeypatch, node, tf2_buffer):
    visibility_planner = setup_planner(monkeypatch, node, tf2_buffer, field_available=False)

    assert visibility_planner.goal_obstacles == []
    # Only the start, the end of the planned path and the goal pose itself remain
    assert len(plan_through_goal(visibility_planner)) == 3


def plan_through_goal(visibility_planner: VisibilityPlanner) -> list[PoseStamped]:
    """Plans from the field center to a position behind the opponent goal"""
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x = FIELD_PARAMETERS["field.size.x"] / 2 + 3.0
    visibility_planner.set_goal(goal)
    return list(visibility_planner.step().poses)


def setup_planner(monkeypatch, node, buffer, field_available: bool) -> VisibilityPlanner:
    def get_parameters(_node, _other_node_name, names):
        assert field_available, "There are no field dimensions to ask for"
        return {name: FIELD_PARAMETERS[name] for name in names}

    monkeypatch.setattr(planner, "is_field_available", lambda _node: field_available)
    monkeypatch.setattr(planner, "get_parameters_from_other_node", get_parameters)
    return VisibilityPlanner(node, buffer)


@pytest.fixture
def tf2_buffer() -> tf2.BufferInterface:
    buffer = Mock(tf2.BufferInterface)
    # The robot stands in the field center
    buffer.lookup_transform = Mock(return_value=TransformStamped())
    return buffer


@pytest.fixture
def node() -> NodeWithConfig:
    node = Mock(NodeWithConfig)
    node.config = gen_params.Params()
    node.get_clock.return_value.now.return_value = Time(seconds=1)
    node.get_clock.return_value.clock_type = Time().clock_type
    return node
