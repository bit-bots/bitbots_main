import math
import socket
import threading
from unittest.mock import patch

import pytest
import rclpy
from bitbots_2d_sim.markers import build_dynamic_markers
from bitbots_2d_sim.sim_node import Sim2DNode
from bitbots_mujoco_sim.autoref import Autoref, AutorefConfig
from bitbots_mujoco_sim.game_setup import build_field_dimensions
from bitbots_mujoco_sim.world import BASE_TEAM_ID
from builtin_interfaces.msg import Time as TimeMsg
from game_controller import ActionSource, Penalize, PenaltyCall, Side
from game_controller_hsl.data.game_control_return_data import GameControlReturnDataStruct
from rclpy.parameter import Parameter


@pytest.fixture(scope="module", autouse=True)
def _rclpy_lifecycle():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _make_sim_2d(num_robots: str = "1:1", **extra_params) -> Sim2DNode:
    defaults = {
        "num_robots": num_robots,
        "fieldname": "hsl_kid",
        "use_namespace": True,
        "autoref": True,
        "autoref_auto_start": True,
        "autoref_auto_start_delay": 0.0,
        "autoref_auto_switch_half": False,
        "autoref_wait_for_robots": False,
        "autoref_broadcast_host": "127.0.0.1",
        "autoref_broadcast_port": 38380,
        "autoref_return_port": 0,
        "publish_markers": False,
    }
    defaults.update(extra_params)
    overrides = [Parameter(k, value=v) for k, v in defaults.items()]
    return Sim2DNode(parameter_overrides=overrides)


def _step_seconds(sim: Sim2DNode, seconds: float) -> None:
    steps = round(seconds / sim.world.timestep)
    for _ in range(steps):
        sim.step_once()


def _step_until_playing(sim: Sim2DNode, max_s: float = 15.0) -> None:
    steps = round(max_s / sim.world.timestep)
    ready_time: float | None = None
    nudged = False
    for _ in range(steps):
        sim.step_once()
        snap = sim._last_autoref_snapshot
        if snap is None:
            continue
        if snap.state == "READY":
            if ready_time is None:
                # Move robots from their touchline walk-in poses into legal kickoff positions.
                if len(sim.world.robots) >= 1:
                    sim.world.place_robot(0, -1.5, 0.0, 0.0)
                if len(sim.world.robots) >= 2:
                    sim.world.place_robot(1, 1.5, 0.0, math.pi)
                ready_time = sim.world.time
            elif not nudged and sim.world.time - ready_time >= 2.5:
                # Nudge after the initial READY grace window so SWITCH_TO_SET detects
                # movement followed by rest and transitions READY -> SET -> PLAYING.
                if len(sim.world.robots) >= 1:
                    r0 = sim.world.robots[0]
                    sim.world.place_robot(0, r0.x + 0.05, r0.y, r0.yaw)
                nudged = True
        if snap.state == "PLAYING":
            return
    raise AssertionError(f"Did not reach PLAYING within {max_s}s; state={sim._last_autoref_snapshot}")


def test_sim_2d_autoref_disabled():
    sim = _make_sim_2d("1", autoref=False)
    try:
        assert sim.autoref is None
        assert sim.autoref_broadcaster is None
        assert sim.autoref_return_receiver is None
        sim.step_once()
    finally:
        sim.destroy_node()


def test_sim_2d_walk_in_auto_kickoff_to_playing_and_whistle():
    sim = _make_sim_2d("1:1")
    whistles: list[TimeMsg] = []
    try:
        with patch.object(sim.whistle_publisher, "publish", side_effect=whistles.append):
            _step_until_playing(sim)
        assert sim._last_autoref_snapshot is not None
        assert sim._last_autoref_snapshot.state == "PLAYING"
        assert len(whistles) >= 1
    finally:
        sim.destroy_node()


def test_sim_2d_goal_scoring_updates_score_and_resets_ball():
    sim = _make_sim_2d("1:1")
    try:
        _step_until_playing(sim)
        # Complete kickoff cleanly (HOME touches ball out of center circle, AWAY touches it
        # so subsequent open-play goals are valid under competition rules).
        sim.world.place_robot(0, -0.25, 0.0, 0.0)
        assert sim.world.apply_kick(0, 2.0, 0.0)
        _step_seconds(sim, 1.5)
        sim.world.place_robot(1, sim.world.ball.x + 0.25, 0.0, math.pi)
        assert sim.world.apply_kick(1, 0.5, 0.0)
        _step_seconds(sim, 0.3)

        # Put HOME #1 behind the ball outside the goal area and kick it into the +x (AWAY) net.
        sim.world.place_robot(1, 2.0, 2.0, math.pi)
        sim.world.place_robot(0, 3.1, 0.0, 0.0)
        sim.world.place_ball(3.3, 0.0)
        assert sim.world.apply_kick(0, 4.5, 0.0)
        _step_seconds(sim, 1.5)
        snap = sim._last_autoref_snapshot
        assert snap is not None
        assert snap.home_score == 1
        assert snap.away_score == 0
        assert snap.state == "READY"
        assert snap.kicking_side == Side.AWAY

        # Transitioning READY -> SET emits PlaceBall to return the ball to the center spot.
        assert sim.autoref is not None
        assert sim.autoref.wait_for_set_play()
        _step_seconds(sim, 0.1)
        assert math.hypot(sim.world.ball.x, sim.world.ball.y) < 0.05
    finally:
        sim.destroy_node()


def test_sim_2d_ball_contact_attributes_throw_in_to_opponent():
    sim = _make_sim_2d("1:1")
    try:
        _step_until_playing(sim)
        # HOME #1 kicks the ball out over the +y touchline -> AWAY gets a throw-in.
        sim.world.place_robot(0, 0.0, 2.5, math.pi / 2)
        sim.world.place_ball(0.0, 2.7)
        assert sim.world.apply_kick(0, 3.0, 0.0)
        _step_seconds(sim, 1.5)
        snap = sim._last_autoref_snapshot
        assert snap is not None
        assert snap.set_play == "THROW_IN"
        assert snap.kicking_side == Side.AWAY
        # Ball placed back near the touchline (y ≈ field_width / 2 = 3.0)
        assert abs(sim.world.ball.y) == pytest.approx(3.0, abs=0.5)
    finally:
        sim.destroy_node()


def test_sim_2d_penalty_places_player_and_zeroes_cmd_vel():
    sim = _make_sim_2d("1:1")
    try:
        _step_until_playing(sim)
        sim.world.set_robot_cmd_vel(0, 1.0, 0.2, 0.5)
        assert sim.autoref is not None
        assert sim.autoref.apply(Penalize(Side.HOME, 1, PenaltyCall.PUSHING), source=ActionSource.USER)
        _step_seconds(sim, 0.1)
        rob = sim.world.robots[0]
        # Penalized robot is moved to the sideline (outside the playing field y = ±3.0 m)
        assert abs(rob.y) >= 3.0
        assert (rob.cmd_vx, rob.cmd_vy, rob.cmd_wz) == (0.0, 0.0, 0.0)
    finally:
        sim.destroy_node()


def test_sim_2d_waits_for_robot_return_packets_before_kickoff():
    sim = _make_sim_2d("1:1", autoref_wait_for_robots=True, autoref_return_port=0)
    try:
        assert sim.autoref_return_receiver is not None
        return_port = sim.autoref_return_receiver.port
        _step_seconds(sim, 1.0)
        assert sim._last_autoref_snapshot is not None
        assert sim._last_autoref_snapshot.state == "INITIAL"

        # Send valid return packets from both HOME #1 and AWAY #1
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            for team_num in (BASE_TEAM_ID, BASE_TEAM_ID + 1):
                pkt = GameControlReturnDataStruct.build(
                    {
                        "header": b"RGrt",
                        "version": 4,
                        "player_number": 1,
                        "team_number": team_num,
                        "fallen": 0,
                        "pose": [0.0, 0.0, 0.0],
                        "ball_age": -1.0,
                        "ball": [0.0, 0.0],
                    }
                )
                sock.sendto(pkt, ("127.0.0.1", return_port))
        finally:
            sock.close()

        _step_seconds(sim, 0.2)
        assert sim._last_autoref_snapshot.state == "READY"
    finally:
        sim.destroy_node()


def test_sim_2d_autoref_service_executes_on_sim_thread():
    sim = _make_sim_2d("1:1", autoref_auto_start=False)
    try:
        _step_seconds(sim, 0.5)
        assert sim._last_autoref_snapshot is not None
        assert sim._last_autoref_snapshot.state == "INITIAL"

        # Call service from a worker thread while stepping sim on main thread
        result = []

        def _worker():
            resp = sim._call_autoref_service("/autoref/start_kickoff", lambda ar: ar.start_kick_off(), timeout=1.0)
            result.append(resp)

        th = threading.Thread(target=_worker)
        th.start()
        for _ in range(20):
            sim.step_once()
            if not th.is_alive():
                break
        th.join(timeout=1.0)
        assert len(result) == 1 and result[0].success is True
        assert sim._last_autoref_snapshot.state == "READY"
    finally:
        sim.destroy_node()


def test_markers_render_autoref_hud_and_penalized_badge():
    sim = _make_sim_2d("1:1")
    try:
        _step_until_playing(sim)
        assert sim.autoref is not None
        assert sim.autoref.apply(Penalize(Side.HOME, 1, PenaltyCall.PUSHING), source=ActionSource.USER)
        _step_seconds(sim, 0.1)
        snap = sim._last_autoref_snapshot
        assert snap is not None

        arr = build_dynamic_markers(
            sim.world.robots,
            sim.world.robot_radius,
            (0.0, 0.0, sim.world.ball.radius),
            (0.0, 0.0),
            sim.world.ball.radius,
            [],
            TimeMsg(sec=5, nanosec=0),
            autoref_snapshot=snap,
        )
        hud = next(m for m in arr.markers if m.ns == "autoref_hud")
        assert "Home 0 : 0 Away" in hud.text
        labels = {m.id: m.text for m in arr.markers if m.ns == "robot_labels"}
        assert "[PEN]" in labels[0]
        assert "[PEN]" not in labels[1]
        bodies = {m.id: m.color.a for m in arr.markers if m.ns == "robots"}
        assert bodies[0] < 0.6
        assert bodies[1] == pytest.approx(1.0)
    finally:
        sim.destroy_node()


def test_build_field_dimensions_without_mujoco():
    dims = build_field_dimensions("hsl_kid", ball_radius=0.07, goal_height=1.25)
    ar = Autoref(dims, config=AutorefConfig())
    assert dims.length == pytest.approx(9.0)
    assert dims.width == pytest.approx(6.0)
    assert ar.snapshot().state == "INITIAL"
