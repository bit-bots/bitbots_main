import math

import pytest
from bitbots_2d_sim.physics_2d import World2D
from bitbots_mujoco_sim.world import FieldConfig


def _kid_field() -> FieldConfig:
    return FieldConfig(
        name="hsl_kid",
        length=9.0,
        width=6.0,
        padding=1.0,
        goal_width=2.6,
        goal_depth=0.6,
        goal_height=1.25,
    )


def test_robot_planar_kinematics_and_bounds():
    world = World2D(_kid_field(), "1", timestep=0.02)
    rob = world.robots[0]
    rob.x, rob.y, rob.yaw = 0.0, 0.0, 0.0
    world.set_robot_cmd_vel(0, 1.0, 0.0, 0.0)
    for _ in range(50):  # 1.0 s
        world.step()
    assert rob.x == pytest.approx(1.0, abs=1e-6)
    assert rob.y == pytest.approx(0.0, abs=1e-6)

    # Turning + walking forward rotates in world frame
    rob.x, rob.y, rob.yaw = 0.0, 0.0, math.pi / 2
    world.set_robot_cmd_vel(0, 1.0, 0.0, 0.0)
    for _ in range(25):  # 0.5 s
        world.step()
    assert rob.x == pytest.approx(0.0, abs=1e-6)
    assert rob.y == pytest.approx(0.5, abs=1e-6)


def test_robot_pairwise_collision_separation():
    world = World2D(_kid_field(), "1:1", timestep=0.02)
    world.robots[0].x, world.robots[0].y, world.robots[0].yaw = -0.2, 0.0, 0.0
    world.robots[1].x, world.robots[1].y, world.robots[1].yaw = 0.2, 0.0, math.pi
    world.set_robot_cmd_vel(0, 1.0, 0.0, 0.0)
    world.set_robot_cmd_vel(1, 1.0, 0.0, 0.0)
    for _ in range(20):
        world.step()
    dist = math.hypot(world.robots[1].x - world.robots[0].x, world.robots[1].y - world.robots[0].y)
    assert dist >= 2.0 * world.robot_radius - 1e-6


def test_kick_impulse_reach_and_ball_rolling_friction():
    world = World2D(_kid_field(), "1", timestep=0.02)
    rob = world.robots[0]
    rob.x, rob.y, rob.yaw = -2.0, 0.0, 0.0
    world.ball.x, world.ball.y = 0.0, 0.0
    # Too far to kick
    assert world.apply_kick(0, 4.0, 0.0) is False

    # Move within reach and kick along +x
    rob.x = -0.2
    assert world.apply_kick(0, 4.0, 0.0) is True
    assert world.ball.vx == pytest.approx(4.0)

    for _ in range(200):  # 4.0 s -> should roll and come to rest
        world.step()
    assert world.ball.x > 2.5
    assert math.hypot(world.ball.vx, world.ball.vy) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize("v0", [1.0, 3.0, 5.0])
def test_ball_rolling_friction_plus_linear_drag_matches_analytical_distance(v0):
    # Use a large field so the ball rolls freely to rest without hitting walls.
    large_field = FieldConfig(
        name="large",
        length=30.0,
        width=20.0,
        padding=2.0,
        goal_width=2.6,
        goal_depth=0.6,
        goal_height=1.25,
    )
    world = World2D(large_field, "1", timestep=0.02)
    world.robots[0].x, world.robots[0].y = -10.0, 5.0
    world.ball.x, world.ball.y = -10.0, 0.0
    world.ball.vx, world.ball.vy = v0, 0.0
    for _ in range(400):
        world.step()
        if math.hypot(world.ball.vx, world.ball.vy) < 1e-6:
            break
    a0 = world.ball_friction_decel
    c1 = world.ball_linear_drag
    expected_dist = v0 / c1 - (a0 / (c1 * c1)) * math.log(1.0 + c1 * v0 / a0)
    assert (world.ball.x - (-10.0)) == pytest.approx(expected_dist, abs=0.015)


def test_ball_caught_by_goal_back_net_and_reset():
    world = World2D(_kid_field(), "1", timestep=0.02)
    world.robots[0].x, world.robots[0].y = -3.0, 2.0  # out of the way
    world.ball.x, world.ball.y = 4.2, 0.0
    world.ball.vx, world.ball.vy = 5.0, 0.0
    for _ in range(60):
        world.step()
    # Caught inside +x goal net (between field_half_x=4.5 and back net=5.1)
    assert world.ball.x <= world.field_half_x + world.goal_depth - world.ball.radius + 1e-6
    assert abs(world.ball.y) <= world.goal_half_w

    world.move_ball(-1.0, 0.5)
    assert world.ball.vx == 0.0
    world.reset_ball()
    assert (world.ball.x, world.ball.y, world.ball.vx, world.ball.vy) == (0.0, 0.0, 0.0, 0.0)


def test_dual_foot_dribble_tap_and_head_on_duel_breakaway():
    world = World2D(_kid_field(), "1:1", timestep=0.02)
    world.place_robot(0, -0.5, 0.0, 0.0)
    world.place_robot(1, 0.5, 0.0, math.pi)
    world.place_ball(0.0, 0.0)
    world.set_robot_cmd_vel(0, 0.45, 0.0, 0.0)
    world.set_robot_cmd_vel(1, 0.45, 0.0, 0.0)

    max_ball_speed = 0.0
    broke_away = False
    for _ in range(150):  # 3.0 s
        world.step()
        max_ball_speed = max(max_ball_speed, math.hypot(world.ball.vx, world.ball.vy))
        d0 = math.hypot(world.robots[0].x - world.ball.x, world.robots[0].y - world.ball.y)
        d1 = math.hypot(world.robots[1].x - world.ball.x, world.robots[1].y - world.ball.y)
        if max(d0, d1) > 0.85:
            broke_away = True
            break

    assert max_ball_speed > 0.9
    assert broke_away
