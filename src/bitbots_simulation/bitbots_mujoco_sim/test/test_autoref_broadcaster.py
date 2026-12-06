import socket

import pytest
from bitbots_mujoco_sim.autoref import Autoref
from bitbots_mujoco_sim.autoref_broadcaster import GameControllerBroadcaster, GameControllerReturnReceiver
from bitbots_mujoco_sim.game_setup import compute_robot_metadata
from game_controller import FieldDimensions
from game_controller_hsl.data.game_control_data import GameControlDataStruct
from game_controller_hsl.data.game_control_return_data import GameControlReturnDataStruct


def _make_autoref() -> Autoref:
    dims = FieldDimensions(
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
    return Autoref(dims, robot_metadata=compute_robot_metadata((2, 2), 9.0, 6.0))


def _open_receiver_socket(port: int) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(1.0)
    return sock


def test_broadcaster_delivers_valid_packet_to_multiple_receivers():
    # Bind receiver 1 to an ephemeral port, then bind receiver 2 to the same port (mirroring game_controller_hsl).
    rx1 = _open_receiver_socket(0)
    port = rx1.getsockname()[1]
    rx2 = _open_receiver_socket(port)
    broadcaster = GameControllerBroadcaster(host="127.255.255.255", port=port)
    autoref = _make_autoref()
    autoref.start_kick_off()

    try:
        assert broadcaster.maybe_send(0.0, autoref, stopped=False)
        data1, _ = rx1.recvfrom(GameControlDataStruct.sizeof())
        data2, _ = rx2.recvfrom(GameControlDataStruct.sizeof())

        assert data1 == data2
        parsed = GameControlDataStruct.parse(data1)
        assert str(parsed.state) == "STATE_READY"
        assert parsed.packet_number == 0
        assert {int(t.team_number) for t in parsed.teams} == {6, 7}
        assert all(int(t.goalkeeper) == 2 for t in parsed.teams)
    finally:
        broadcaster.close()
        rx1.close()
        rx2.close()


def test_broadcaster_cadence_fast_burst_and_packet_wrap():
    rx = _open_receiver_socket(0)
    port = rx.getsockname()[1]
    broadcaster = GameControllerBroadcaster(
        host="127.255.255.255",
        port=port,
        send_interval=0.5,
        fast_send_interval=0.2,
        fast_send_count=2,
    )
    autoref = _make_autoref()

    try:
        # Initial send happens immediately.
        assert broadcaster.maybe_send(0.0, autoref, stopped=False) is True
        assert broadcaster.maybe_send(0.25, autoref, stopped=False) is False
        assert broadcaster.maybe_send(0.5, autoref, stopped=False) is True

        # Entering stopped triggers immediate send + 2 fast 0.2s bursts, then returns to 0.5s.
        assert broadcaster.maybe_send(0.6, autoref, stopped=True) is True
        assert broadcaster.maybe_send(0.7, autoref, stopped=True) is False
        assert broadcaster.maybe_send(0.8, autoref, stopped=True) is True
        assert broadcaster.maybe_send(1.0, autoref, stopped=True) is True
        # Fast burst exhausted: 0.2s is no longer enough, 0.5s is required.
        assert broadcaster.maybe_send(1.2, autoref, stopped=True) is False
        assert broadcaster.maybe_send(1.5, autoref, stopped=True) is True

        # Force flag bypasses interval.
        assert broadcaster.maybe_send(1.55, autoref, stopped=True, force=True) is True

        # Packet number wraps cleanly at 255 -> 0.
        broadcaster._packet_number = 255
        p1 = GameControlDataStruct.parse(broadcaster.send_now(2.0, autoref))
        p2 = GameControlDataStruct.parse(broadcaster.send_now(2.5, autoref))
        assert p1.packet_number == 255
        assert p2.packet_number == 0
    finally:
        broadcaster.close()
        rx.close()


def test_broadcaster_rejects_invalid_port():
    with pytest.raises(ValueError, match="Invalid UDP broadcast port"):
        GameControllerBroadcaster(port=0)


def test_return_receiver_parses_robot_responses_and_ignores_invalid():
    receiver = GameControllerReturnReceiver(host="127.0.0.1", port=0)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        assert receiver.poll() == []

        pkt1 = GameControlReturnDataStruct.build(
            dict(player_number=1, team_number=6, fallen=False, pose=[0.0, 0.0, 0.0], ball_age=-1.0, ball=[0.0, 0.0])
        )
        pkt2 = GameControlReturnDataStruct.build(
            dict(player_number=2, team_number=7, fallen=True, pose=[1.0, 2.0, 0.5], ball_age=0.1, ball=[0.0, 0.0])
        )
        sender.sendto(b"garbage", ("127.0.0.1", receiver.port))
        sender.sendto(pkt1, ("127.0.0.1", receiver.port))
        sender.sendto(pkt2, ("127.0.0.1", receiver.port))

        assert receiver.poll() == [(6, 1), (7, 2)]
        assert receiver.poll() == []
    finally:
        sender.close()
        receiver.close()
