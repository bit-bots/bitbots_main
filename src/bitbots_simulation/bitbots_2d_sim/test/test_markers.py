import math

import pytest
from bitbots_2d_sim.markers import build_dynamic_markers, build_field_markers
from bitbots_2d_sim.physics_2d import World2D
from bitbots_mujoco_sim.world import FieldConfig, load_field_config
from builtin_interfaces.msg import Time as TimeMsg
from visualization_msgs.msg import Marker


def test_build_field_markers_uses_map_generator_lines_and_goals():
    cfg = load_field_config("hsl_kid")
    arr = build_field_markers(cfg, TimeMsg(sec=1, nanosec=0))
    by_ns = {}
    for m in arr.markers:
        by_ns.setdefault(m.ns, []).append(m)

    assert "field_turf" in by_ns
    assert "field_lines" in by_ns
    assert "goals" in by_ns
    assert "goal_nets" in by_ns

    # Exact tessellated mesh from soccer_field_map_generator has triangle vertices in multiples of 3.
    lines_m = by_ns["field_lines"][0]
    assert lines_m.type == Marker.TRIANGLE_LIST
    assert len(lines_m.points) > 30
    assert len(lines_m.points) % 3 == 0

    # Two goals: 4 vertical posts + 2 crossbars = 6 goal frame markers, 2 translucent nets.
    assert len(by_ns["goals"]) == 6
    assert len(by_ns["goal_nets"]) == 2


def test_build_field_markers_fallback_without_map_generator_config():
    cfg = FieldConfig(
        name="bare",
        length=9.0,
        width=6.0,
        padding=1.0,
        goal_width=2.6,
        goal_depth=0.6,
        goal_height=1.25,
        map_generator_config_path=None,
    )
    arr = build_field_markers(cfg, TimeMsg())
    lines_m = next(m for m in arr.markers if m.ns == "field_lines")
    assert lines_m.type == Marker.LINE_LIST
    assert len(lines_m.points) == 10


def test_build_dynamic_markers_robots_fov_labels_ball_and_trail():
    cfg = load_field_config("hsl_kid")
    world = World2D(cfg, "2:1", timestep=0.02)
    world.robots[0].head_yaw = 0.4
    world.robots[0].head_pitch = 0.35

    # Moving ball with trail -> velocity arrow and trail are ADD
    arr = build_dynamic_markers(
        world.robots,
        world.robot_radius,
        (0.5, 0.2, world.ball.radius),
        (2.0, -1.0),
        world.ball.radius,
        [(0.0, 0.0), (0.25, 0.1), (0.5, 0.2)],
        TimeMsg(sec=2, nanosec=0),
    )
    by_ns = {}
    for m in arr.markers:
        by_ns.setdefault(m.ns, []).append(m)

    assert len(by_ns["robots"]) == 3
    assert len(by_ns["robot_headings"]) == 3
    assert len(by_ns["robot_fov"]) == 3
    assert len(by_ns["robot_labels"]) == 3
    labels = {m.text for m in by_ns["robot_labels"]}
    assert "B1" in labels
    assert "B2 (G)" in labels
    assert "R1" in labels

    vel_m = by_ns["ball_velocity"][0]
    assert vel_m.action == Marker.ADD
    assert len(vel_m.points) == 2

    trail_m = by_ns["ball_trail"][0]
    assert trail_m.action == Marker.ADD
    assert len(trail_m.points) == 3

    # Stationary ball without trail -> velocity arrow and trail use DELETE
    arr_still = build_dynamic_markers(
        world.robots,
        world.robot_radius,
        (0.0, 0.0, world.ball.radius),
        (0.0, 0.0),
        world.ball.radius,
        [],
        TimeMsg(sec=3, nanosec=0),
    )
    vel_still = next(m for m in arr_still.markers if m.ns == "ball_velocity")
    trail_still = next(m for m in arr_still.markers if m.ns == "ball_trail")
    assert vel_still.action == Marker.DELETE
    assert trail_still.action == Marker.DELETE


def test_world_set_ball_position_clamps_to_outer_bounds():
    cfg = load_field_config("hsl_kid")
    world = World2D(cfg, "1", timestep=0.02)
    world.ball.vx, world.ball.vy = 3.0, -2.0
    world.set_ball_position(99.0, -99.0)
    assert world.ball.x == pytest.approx(world.outer_half_x - world.ball.radius)
    assert world.ball.y == pytest.approx(-(world.outer_half_y - world.ball.radius))
    assert math.hypot(world.ball.vx, world.ball.vy) == 0.0
