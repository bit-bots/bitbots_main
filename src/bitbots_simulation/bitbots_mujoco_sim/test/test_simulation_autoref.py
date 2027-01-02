import math
import socket
import threading
import time
from unittest.mock import MagicMock, patch

import mujoco
import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.autoref_penalties import BodyPart
from bitbots_mujoco_sim.simulation import AUTOREF_STEP_FREQUENCY, Simulation, StepPacer
from bitbots_mujoco_sim.world import generate_world_xml
from game_controller import Features, FinishHalf, Penalize, PenaltyCall, Side, Unpenalize
from game_controller_hsl.data.game_control_return_data import GameControlReturnDataStruct
from transforms3d.euler import euler2quat, quat2euler


def _make_headless_sim(
    num_robots: str = "1:1",
    *,
    auto_start: bool = True,
    auto_start_delay: float = 0.0,
    auto_switch_half: bool = False,
    wait_for_robots: bool = False,
) -> Simulation:
    sim_share = get_package_share_directory("bitbots_mujoco_sim")
    world_file = generate_world_xml(num_robots, sim_share, "piplus", 9.0, 6.0)
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            f"world_file:={world_file}",
            "-p",
            f"num_robots:={num_robots}",
            "-p",
            f"autoref_auto_start:={str(auto_start).lower()}",
            "-p",
            f"autoref_auto_start_delay:={auto_start_delay}",
            "-p",
            f"autoref_auto_switch_half:={str(auto_switch_half).lower()}",
            "-p",
            f"autoref_wait_for_robots:={str(wait_for_robots).lower()}",
            "-p",
            "autoref_return_port:=0",
        ]
    )
    try:
        with patch("bitbots_mujoco_sim.simulation.mujoco.Renderer", return_value=MagicMock()):
            sim = Simulation()
    except Exception:
        rclpy.shutdown()
        raise
    sim.camera_active = False
    return sim


@pytest.fixture
def sim_1v1():
    sim = _make_headless_sim("1:1", auto_start=True)
    try:
        yield sim
    finally:
        sim.destroy_node()
        rclpy.shutdown()


def test_simulation_reads_ball_and_robot_poses(sim_1v1: Simulation):
    ball_pos = sim_1v1._get_ball_position()
    assert ball_pos[0] == pytest.approx(0.0, abs=1e-4)
    assert ball_pos[1] == pytest.approx(0.0, abs=1e-4)

    # Set Home player 1 to a known pose and verify get_pose_2d / _get_player_poses.
    home_robot = sim_1v1.robots[0].robot
    adr = home_robot.freejoint_qpos_adr
    sim_1v1.data.qpos[adr : adr + 2] = (-2.0, 1.0)
    sim_1v1.data.qpos[adr + 3 : adr + 7] = euler2quat(0.0, 0.0, 0.75)
    mujoco.mj_forward(sim_1v1.model, sim_1v1.data)

    poses = sim_1v1._get_player_poses()
    assert (Side.HOME, 1) in poses
    assert (Side.AWAY, 1) in poses
    assert poses[(Side.HOME, 1)].x == pytest.approx(-2.0, abs=1e-4)
    assert poses[(Side.HOME, 1)].y == pytest.approx(1.0, abs=1e-4)
    assert poses[(Side.HOME, 1)].theta == pytest.approx(0.75, abs=1e-4)


def test_simulation_autoref_place_ball_on_touchline_out(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    # Disable absent-player pickup and position/motion penalties so static test robots stay unpenalized.
    sim_1v1.autoref.features = (
        Features.SWITCH_TO_SET
        | Features.SWITCH_TO_PLAYING
        | Features.BALL_OUT
        | Features.PLACE_BALL
        | Features.PLACE_FOR_WALK_IN
    )

    # Place robots in legal positions inside their own halves.
    for robot_sim, x in zip(sim_1v1.robots, (-1.5, 1.5), strict=True):
        adr = robot_sim.robot.freejoint_qpos_adr
        sim_1v1.data.qpos[adr : adr + 2] = (x, 0.0)
    mujoco.mj_forward(sim_1v1.model, sim_1v1.data)

    # Drive past WalkInComplete -> auto_start triggers kick-off -> READY.
    for _ in range(200):
        sim_1v1.step_autoref_event()
        if sim_1v1.autoref.snapshot().state == "READY":
            break
    assert sim_1v1.autoref.snapshot().state == "READY"

    # Nudge Home player 1 after the grace window so SWITCH_TO_SET fires, then advance into PLAYING.
    for step_idx in range(350):
        if step_idx == 110:
            adr = sim_1v1.robots[0].robot.freejoint_qpos_adr
            sim_1v1.data.qpos[adr] += 0.05
        sim_1v1.step_autoref_event()
        if sim_1v1.autoref.snapshot().state == "PLAYING":
            break
    assert sim_1v1.autoref.snapshot().state == "PLAYING"

    # Move ball across the +y touchline with non-zero velocity; autoref should call THROW_IN and snap it back.
    sim_1v1.data.qpos[sim_1v1._ball_qpos_adr : sim_1v1._ball_qpos_adr + 3] = (1.2, 3.3, 0.07)
    sim_1v1.data.qvel[sim_1v1._ball_qvel_adr : sim_1v1._ball_qvel_adr + 6] = (2.0, 1.0, 0.0, 0.0, 0.0, 0.0)
    sim_1v1.step_autoref_event()

    snap = sim_1v1.autoref.snapshot()
    assert snap.set_play == "THROW_IN"
    assert snap.stopped is True
    x, y, z = sim_1v1._get_ball_position()
    assert x == pytest.approx(1.2, abs=1e-3)
    assert y == pytest.approx(2.975, abs=1e-3)
    assert z == pytest.approx(0.07, abs=1e-3)
    assert np.allclose(sim_1v1.data.qvel[sim_1v1._ball_qvel_adr : sim_1v1._ball_qvel_adr + 6], 0.0)


def test_simulation_step_runs_autoref_on_schedule(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    # Run AUTOREF_STEP_FREQUENCY physics steps and verify the autoref stepped without error.
    for _ in range(AUTOREF_STEP_FREQUENCY):
        sim_1v1.step()
    assert sim_1v1._last_autoref_snapshot is not None


def test_simulation_enqueued_autoref_action_runs_on_step(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    assert sim_1v1._last_autoref_snapshot is not None
    assert sim_1v1._last_autoref_snapshot.stopped is False

    sim_1v1.enqueue_autoref_action(lambda autoref: autoref.stop_play())
    sim_1v1.step()

    assert sim_1v1._last_autoref_snapshot.stopped is True


def test_simulation_logs_penalties_only_for_present_players(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    assert sim_1v1.autoref.start_kick_off()
    assert sim_1v1.autoref.wait_for_set_play()
    assert sim_1v1.autoref.free_set_play()
    sim_1v1._update_autoref_snapshot()

    logged: list[str] = []
    with patch.object(sim_1v1.get_logger(), "info", side_effect=logged.append):
        # Penalizing an absent player (slot 3 in a 1v1) should not produce a penalty log.
        assert sim_1v1.autoref.apply(Penalize(Side.HOME, 3, PenaltyCall.REQUEST_FOR_PICK_UP))
        sim_1v1._update_autoref_snapshot()
        assert not any("Penalized" in msg for msg in logged)

        # Penalizing and unpenalizing a present player (HOME #1) logs both transitions.
        assert sim_1v1.autoref.apply(Penalize(Side.HOME, 1, PenaltyCall.LEAVING_THE_FIELD))
        sim_1v1._update_autoref_snapshot()
        assert any("Penalized HOME #1: LEAVING_THE_FIELD" in msg for msg in logged)

        assert sim_1v1.autoref.apply(Unpenalize(Side.HOME, 1, force=True))
        sim_1v1._update_autoref_snapshot()
        assert any("Unpenalized HOME #1" in msg for msg in logged)


def test_place_upright_resets_fallen_robot_pose_and_velocities(sim_1v1: Simulation):
    robot = sim_1v1.robots[0].robot
    adr = robot.freejoint_qpos_adr
    vel_adr = robot.freejoint_qvel_adr

    # Simulate a tipped-over, fast-moving robot with non-zero joint angles.
    sim_1v1.data.qpos[adr : adr + 3] = (2.0, -1.0, 0.15)
    sim_1v1.data.qpos[adr + 3 : adr + 7] = euler2quat(1.2, 0.8, -0.5)
    sim_1v1.data.qvel[vel_adr : vel_adr + 6] = (1.5, -2.0, 0.5, 0.3, -0.4, 0.7)
    first_joint = robot.joints[0]
    sim_1v1.data.qpos[int(first_joint.joint_instance.qposadr[0])] = 0.9
    sim_1v1.data.qvel[int(first_joint.joint_instance.dofadr[0])] = 2.0

    robot.place_upright(-1.5, 2.0, 0.75)

    x, y, yaw = robot.get_pose_2d()
    roll, pitch, _ = quat2euler(sim_1v1.data.qpos[adr + 3 : adr + 7])
    assert x == pytest.approx(-1.5, abs=1e-5)
    assert y == pytest.approx(2.0, abs=1e-5)
    assert sim_1v1.data.qpos[adr + 2] == pytest.approx(float(sim_1v1.model.qpos0[adr + 2]), abs=1e-5)
    assert roll == pytest.approx(0.0, abs=1e-5)
    assert pitch == pytest.approx(0.0, abs=1e-5)
    assert yaw == pytest.approx(0.75, abs=1e-5)
    assert np.allclose(sim_1v1.data.qvel[vel_adr : vel_adr + 6], 0.0)
    assert sim_1v1.data.qpos[int(first_joint.joint_instance.qposadr[0])] == pytest.approx(
        float(sim_1v1.model.qpos0[int(first_joint.joint_instance.qposadr[0])]), abs=1e-5
    )
    assert sim_1v1.data.qvel[int(first_joint.joint_instance.dofadr[0])] == pytest.approx(0.0, abs=1e-5)


def test_simulation_executes_place_player_on_penalty(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    assert sim_1v1.autoref.start_kick_off()
    assert sim_1v1.autoref.wait_for_set_play()
    assert sim_1v1.autoref.free_set_play()

    # Put HOME #1 inside the field, then leave the field beyond the carpet to trigger a penalty + PlacePlayer.
    home_robot = sim_1v1.robots[0].robot
    home_robot.place_upright(-1.0, 0.5, 0.0)
    sim_1v1.step_autoref_event()

    # Move outside the carpet (+y > width/2 + border_strip_width = 4.0).
    home_robot.place_upright(-1.0, 4.5, 0.0)
    sim_1v1.step_autoref_event()

    snap = sim_1v1.autoref.snapshot()
    assert any(p.side == Side.HOME and p.player == 1 and p.penalty == "LEAVING_THE_FIELD" for p in snap.penalties)
    # Autoref places penalized HOME #1 just outside the touchline in HOME's half (x < 0), facing inward (-pi/2).
    x, y, yaw = home_robot.get_pose_2d()
    assert x < 0.0
    assert y == pytest.approx(3.2, abs=0.1)
    assert yaw == pytest.approx(-math.pi / 2.0, abs=1e-3)


def test_simulation_walk_in_placement_mirrors_after_switch_half(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    home_meta = sim_1v1.robots[0].metadata
    assert home_meta is not None
    expected_x, expected_y, expected_yaw = home_meta.walk_in_pose

    # 1st half: walk-in places HOME #1 at its initial walk_in_pose.
    sim_1v1._place_player_for_walk_in(Side.HOME, 1)
    x, y, yaw = sim_1v1.robots[0].robot.get_pose_2d()
    assert (x, y) == pytest.approx((expected_x, expected_y), abs=1e-4)
    assert yaw == pytest.approx(expected_yaw, abs=1e-4)

    # Enter PLAYING, finish 1st half, and switch to 2nd half (sides swap so HOME defends +x).
    assert sim_1v1.autoref.start_kick_off()
    assert sim_1v1.autoref.wait_for_set_play()
    assert sim_1v1.autoref.free_set_play()
    assert sim_1v1.autoref.apply(FinishHalf())
    assert sim_1v1.autoref.switch_half()

    sim_1v1._place_player_for_walk_in(Side.HOME, 1)
    x2, y2, yaw2 = sim_1v1.robots[0].robot.get_pose_2d()
    expected_yaw2 = math.atan2(math.sin(expected_yaw + math.pi), math.cos(expected_yaw + math.pi))
    assert (x2, y2) == pytest.approx((-expected_x, -expected_y), abs=1e-4)
    assert yaw2 == pytest.approx(expected_yaw2, abs=1e-4)


def test_simulation_detects_ball_robot_contact_in_mujoco(sim_1v1: Simulation):
    assert sim_1v1._ball_geom_ids
    assert sim_1v1._geom_to_player

    home_robot = sim_1v1.robots[0].robot
    away_robot = sim_1v1.robots[1].robot
    home_robot.place_upright(-1.0, 0.0, 0.0)
    away_robot.place_upright(3.0, 0.0, math.pi)

    # Put the ball right at HOME #1's foot height/location so MuJoCo generates a contact,
    # then at AWAY #1's foot on the next step and verify chronological order is preserved.
    home_foot = home_robot.sensors.get("right_foot_position").data
    sim_1v1._place_ball(float(home_foot[0]), float(home_foot[1]), 0.07)
    sim_1v1._pending_ball_contacts.clear()

    sim_1v1.step()
    sim_1v1.step()
    assert sim_1v1._pending_ball_contacts == [(Side.HOME, 1)]

    away_foot = away_robot.sensors.get("right_foot_position").data
    sim_1v1._place_ball(float(away_foot[0]), float(away_foot[1]), 0.07)
    sim_1v1.step()
    assert sim_1v1._pending_ball_contacts == [(Side.HOME, 1), (Side.AWAY, 1)]


def test_simulation_ball_contact_attributes_throw_in_to_opponent(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    sim_1v1.autoref.features = Features.BALL_OUT | Features.PLACE_BALL
    assert sim_1v1.autoref.start_kick_off()
    assert sim_1v1.autoref.wait_for_set_play()
    assert sim_1v1.autoref.free_set_play()

    home_robot = sim_1v1.robots[0].robot
    away_robot = sim_1v1.robots[1].robot
    home_robot.place_upright(-1.0, 0.0, 0.0)
    away_robot.place_upright(2.0, 0.0, math.pi)

    # Have HOME #1 physically touch the ball and step enough physics steps to deliver the contact to autoref.
    foot_pos = home_robot.sensors.get("right_foot_position").data
    sim_1v1._place_ball(float(foot_pos[0]), float(foot_pos[1]), 0.07)
    for _ in range(AUTOREF_STEP_FREQUENCY):
        sim_1v1.step()

    # Now send the ball out of bounds in HOME's own half: without last-contact attribution,
    # HOME (defending that half) would receive the throw-in; with HOME's contact, AWAY gets it.
    sim_1v1._place_ball(-1.0, 3.3, 0.07)
    sim_1v1.step_autoref_event()

    snap = sim_1v1.autoref.snapshot()
    assert snap.set_play == "THROW_IN"
    assert snap.kicking_side == Side.AWAY


def test_simulation_publishes_whistle_on_set_to_playing(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None
    sim_1v1.autoref.features = Features.SWITCH_TO_PLAYING | Features.PLACE_BALL
    assert sim_1v1.autoref.start_kick_off()
    assert sim_1v1.autoref.wait_for_set_play()

    published = []
    with patch.object(sim_1v1.whistle_publisher, "publish", side_effect=published.append):
        # Advance time in SET until SWITCH_TO_PLAYING triggers and emits Command.Whistle.
        for _ in range(100):
            sim_1v1.step_autoref_event()
            if sim_1v1.autoref.snapshot().state == "PLAYING":
                break

    assert sim_1v1.autoref.snapshot().state == "PLAYING"
    assert len(published) == 1
    assert published[0] == sim_1v1.time_message


def test_simulation_manual_start_stays_in_initial_after_walk_in():
    sim = _make_headless_sim("1:1", auto_start=False)
    try:
        assert sim.autoref is not None
        for _ in range(200):
            sim.time += AUTOREF_STEP_FREQUENCY * sim.timestep
            sim.step_autoref_event()
        assert not sim.autoref.walk_in_placement_pending
        assert sim.autoref.snapshot().state == "INITIAL"
    finally:
        sim.destroy_node()
        rclpy.shutdown()


def test_simulation_delayed_auto_start_waits_for_delay():
    sim = _make_headless_sim("1:1", auto_start=True, auto_start_delay=2.0)
    try:
        assert sim.autoref is not None
        dt = AUTOREF_STEP_FREQUENCY * sim.timestep
        # Run until walk-in completes and schedules the delayed kick-off.
        for _ in range(200):
            sim.time += dt
            sim.step_autoref_event()
            if sim._pending_auto_kickoff_at is not None:
                break
        assert sim._pending_auto_kickoff_at is not None
        assert sim.autoref.snapshot().state == "INITIAL"

        # Advance 1.0s (< 2.0s delay): still INITIAL.
        for _ in range(50):
            sim.time += dt
            sim.step_autoref_event()
        assert sim.autoref.snapshot().state == "INITIAL"

        # Advance past the remaining delay: should switch to READY.
        for _ in range(60):
            sim.time += dt
            sim.step_autoref_event()
        assert sim.autoref.snapshot().state == "READY"
    finally:
        sim.destroy_node()
        rclpy.shutdown()


def test_simulation_auto_switch_half_on_first_half_finished():
    sim = _make_headless_sim("1:1", auto_start=False, auto_switch_half=True)
    try:
        assert sim.autoref is not None
        assert sim.autoref.start_kick_off()
        assert sim.autoref.wait_for_set_play()
        assert sim.autoref.free_set_play()
        assert sim.autoref.apply(FinishHalf())

        sim.step_autoref_event()
        snap = sim.autoref.snapshot()
        assert snap.first_half is False
        assert snap.state == "INITIAL"
        assert snap.home_defends_left_goal is True
    finally:
        sim.destroy_node()
        rclpy.shutdown()


def test_simulation_rejects_negative_auto_start_delay():
    with pytest.raises(ValueError, match="autoref_auto_start_delay"):
        _make_headless_sim("1:1", auto_start_delay=-1.0)


def test_simulation_autoref_service_executes_on_sim_thread_and_handles_timeout(sim_1v1: Simulation):
    assert sim_1v1.autoref is not None

    # Timeout when simulation is not stepping (e.g. paused).
    timed_out = sim_1v1._call_autoref_service("/autoref/start_kickoff", lambda a: a.start_kick_off(), timeout=0.05)
    assert timed_out.success is False
    assert "Timed out" in timed_out.message
    # The caller was told that the action failed, so it must not be applied by a later step.
    sim_1v1._drain_autoref_actions()
    assert sim_1v1.autoref.snapshot().state == "INITIAL"

    # Reset back to a known state by testing stop_play (legal) then stop_play again (illegal)
    # from a background thread while the main thread steps the simulation.
    responses = []

    def worker() -> None:
        responses.append(sim_1v1._call_autoref_service("/autoref/stop_play", lambda a: a.stop_play(), timeout=1.0))
        responses.append(sim_1v1._call_autoref_service("/autoref/stop_play", lambda a: a.stop_play(), timeout=1.0))

    thread = threading.Thread(target=worker)
    thread.start()
    deadline = time.monotonic() + 2.0
    while thread.is_alive() and time.monotonic() < deadline:
        sim_1v1.step()
        time.sleep(0.002)
    thread.join(timeout=1.0)

    assert len(responses) == 2
    assert responses[0].success is True
    assert responses[1].success is False
    assert sim_1v1.autoref.snapshot().stopped is True


def test_simulation_waits_for_all_robots_to_respond_before_ready():
    sim = _make_headless_sim("1:1", auto_start=True, wait_for_robots=True)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        assert sim.autoref is not None
        assert sim.autoref_return_receiver is not None
        return_port = sim.autoref_return_receiver.port
        dt = AUTOREF_STEP_FREQUENCY * sim.timestep

        # Drive past WalkInComplete with no robot responses yet -> must stay INITIAL.
        for _ in range(200):
            sim.time += dt
            sim.step_autoref_event()
        assert not sim.autoref.walk_in_placement_pending
        assert sim.autoref.snapshot().state == "INITIAL"

        def _send_return(team: int, player: int) -> None:
            pkt = GameControlReturnDataStruct.build(
                dict(
                    player_number=player,
                    team_number=team,
                    fallen=False,
                    pose=[0.0, 0.0, 0.0],
                    ball_age=-1.0,
                    ball=[0.0, 0.0],
                )
            )
            sender.sendto(pkt, ("127.0.0.1", return_port))

        # Only HOME #1 (team 6) and an unknown team respond -> still waiting for AWAY #1 (team 7).
        _send_return(team=6, player=1)
        _send_return(team=99, player=1)
        sim.time += dt
        sim.step_autoref_event()
        assert sim._responded_players == {(Side.HOME, 1)}
        assert sim.autoref.snapshot().state == "INITIAL"

        # Once AWAY #1 (team 7) also responds, kick-off starts and state switches to READY.
        _send_return(team=7, player=1)
        sim.time += dt
        sim.step_autoref_event()
        assert sim._responded_players == {(Side.HOME, 1), (Side.AWAY, 1)}
        assert sim.autoref.snapshot().state == "READY"
    finally:
        sender.close()
        sim.destroy_node()
        rclpy.shutdown()


def test_simulation_extracts_robot_physical_state_and_contact_maps(sim_1v1: Simulation):
    assert sim_1v1.penalty_detectors is not None
    assert sim_1v1._goal_geom_ids
    assert set(sim_1v1._geom_to_body_part.values()) >= {
        BodyPart.ARM_HAND,
        BodyPart.LEG_FOOT,
        BodyPart.TORSO_HEAD,
    }

    home_robot = sim_1v1.robots[0].robot
    home_robot.place_upright(-1.5, 0.5, 0.25)
    state = home_robot.get_physical_state(Side.HOME, 1)
    assert state.x == pytest.approx(-1.5, abs=1e-4)
    assert state.y == pytest.approx(0.5, abs=1e-4)
    assert state.tilt_angle == pytest.approx(0.0, abs=1e-3)
    assert not state.is_fallen
    assert state.shoulder_width == pytest.approx(0.2168, abs=1e-3)
    assert len(state.footprint_xy) > 0


def test_simulation_200hz_timestep_and_aligned_event_rates(sim_1v1: Simulation):
    assert sim_1v1.timestep == pytest.approx(0.005)
    assert sim_1v1.model.opt.iterations == 5
    assert sim_1v1.model.opt.ls_iterations == 8
    assert sim_1v1._autoref_step_frequency == AUTOREF_STEP_FREQUENCY == 4
    assert sim_1v1._camera_step_frequency == 12
    assert sim_1v1._camera_slot_stride == 2
    assert len(sim_1v1._camera_schedule) == 6
    assert sum(len(slot) for slot in sim_1v1._camera_schedule) == len(sim_1v1.robots)
    assert max(len(slot) for slot in sim_1v1._camera_schedule) == 1

    freqs = {ev["handler"].__name__: ev["frequency"] for ev in sim_1v1.events}
    assert freqs["publish_clock_event"] == 2
    assert freqs["_publish_robot_states"] == 2
    assert freqs["_publish_cameras"] == 2
    assert freqs["_publish_ground_truth"] == 12
    assert freqs["step_autoref_event"] == 4


def test_staggered_camera_schedule_publishes_each_robot_once_per_period_on_clock_ticks(sim_1v1: Simulation):
    pub_steps: dict[int, list[int]] = {r.robot.index: [] for r in sim_1v1.robots}
    originals = {r.robot.index: r.publish_camera_event for r in sim_1v1.robots}
    try:
        for r in sim_1v1.robots:
            idx = r.robot.index

            def _record(_idx=idx):
                pub_steps[_idx].append(sim_1v1.step_number)

            r.publish_camera_event = _record  # type: ignore[method-assign]

        start_step = sim_1v1.step_number
        for _ in range(2 * sim_1v1._camera_step_frequency):
            sim_1v1.step()
    finally:
        for r in sim_1v1.robots:
            r.publish_camera_event = originals[r.robot.index]  # type: ignore[method-assign]

    for steps in pub_steps.values():
        assert len(steps) == 2
        assert steps[1] - steps[0] == sim_1v1._camera_step_frequency
        # Every camera publish must land on a /clock tick so TF timestamps align cleanly.
        assert all(s % sim_1v1._camera_slot_stride == 0 for s in steps)
        assert all(s > start_step for s in steps)
    # The two robots should not share the same step when more slots than robots exist.
    assert set(pub_steps[0]).isdisjoint(set(pub_steps[1]))


def test_step_pacer_caps_catchup_bursts_and_allows_steady_realtime():
    now = [10.0]
    sleeps: list[float] = []

    def fake_clock() -> float:
        return now[0]

    def fake_sleep(dt: float) -> None:
        sleeps.append(dt)
        now[0] += dt

    pacer = StepPacer(timestep=0.005, max_burst_factor=2.0, clock=fake_clock, sleep=fake_sleep)
    # First step never sleeps
    assert pacer.wait_if_needed(target_speed=1.0) == 0.0
    # Steady 1.0x pacing (5 ms wall between steps >= 2.5 ms min interval) never sleeps
    now[0] += 0.005
    assert pacer.wait_if_needed(target_speed=1.0) == 0.0
    assert sleeps == []

    # After a fast 0.5 ms step during catch-up, pacer sleeps 2.0 ms to cap burst at 2.0x
    now[0] += 0.0005
    slept = pacer.wait_if_needed(target_speed=1.0)
    assert slept == pytest.approx(0.0020, abs=1e-9)
    assert len(sleeps) == 1

    # Higher target_speed scales min_interval proportionally (2.0x * 2.0 = 4.0x -> 1.25 ms min interval)
    now[0] += 0.0005
    slept_fast = pacer.wait_if_needed(target_speed=2.0)
    assert slept_fast == pytest.approx(0.00075, abs=1e-9)

    with pytest.raises(ValueError):
        StepPacer(timestep=0.0)
    with pytest.raises(ValueError):
        StepPacer(timestep=0.005, max_burst_factor=0.0)


def test_headless_loop_runs_paced_and_uncapped_without_viewer(sim_1v1: Simulation):
    now = [100.0]
    sleeps: list[float] = []

    def fake_clock() -> float:
        return now[0]

    def fake_sleep(dt: float) -> None:
        sleeps.append(dt)
        now[0] += dt

    orig_step = sim_1v1.step

    def timed_step() -> None:
        orig_step()
        now[0] += 0.001  # simulate 1 ms step work

    sim_1v1.step = timed_step  # type: ignore[method-assign]
    try:
        # Paced at 1.0x (5 ms/step): 10 steps should advance fake wall clock by ~50 ms
        sim_1v1._target_rtf = 1.0
        start_step = sim_1v1.step_number
        t0 = now[0]
        sim_1v1._run_headless(max_steps=10, clock=fake_clock, sleep=fake_sleep)
        assert sim_1v1.step_number == start_step + 10
        assert now[0] - t0 == pytest.approx(10 * sim_1v1.timestep, abs=1e-6)
        assert len(sleeps) >= 10

        # Uncapped (real_time_factor <= 0): zero sleeps
        sleeps.clear()
        sim_1v1._target_rtf = 0.0
        sim_1v1._run_headless(max_steps=5, clock=fake_clock, sleep=fake_sleep)
        assert sim_1v1.step_number == start_step + 15
        assert sleeps == []
    finally:
        sim_1v1.step = orig_step  # type: ignore[method-assign]
        sim_1v1._target_rtf = 1.0
