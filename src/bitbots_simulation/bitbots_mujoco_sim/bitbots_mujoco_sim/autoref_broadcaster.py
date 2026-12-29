"""UDP broadcaster and return-packet receiver for simulated GameController communication."""

import socket

from construct import ConstructError
from game_controller_hsl.data.game_control_return_data import GameControlReturnDataStruct

from bitbots_mujoco_sim.autoref import Autoref

# Loopback broadcast delivers to all local game_controller_hsl receivers bound to 0.0.0.0:3838
# without leaking simulated game traffic onto the LAN.
DEFAULT_BROADCAST_HOST = "127.255.255.255"
DEFAULT_BROADCAST_PORT = 3838
DEFAULT_RETURN_PORT = 3939

# Match ControlMessageSender cadences from game_controller_net.
SEND_INTERVAL_S = 0.5
FAST_SEND_INTERVAL_S = 0.2
FAST_SEND_COUNT = 5


class GameControllerBroadcaster:
    """Broadcasts player-facing RoboCupGameControlData UDP packets on a sim-time schedule."""

    def __init__(
        self,
        host: str = DEFAULT_BROADCAST_HOST,
        port: int = DEFAULT_BROADCAST_PORT,
        send_interval: float = SEND_INTERVAL_S,
        fast_send_interval: float = FAST_SEND_INTERVAL_S,
        fast_send_count: int = FAST_SEND_COUNT,
    ):
        if port <= 0 or port > 65535:
            raise ValueError(f"Invalid UDP broadcast port {port}")
        self.host = host
        self.port = port
        self.send_interval = send_interval
        self.fast_send_interval = fast_send_interval
        self.fast_send_count = fast_send_count

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        self._packet_number: int = 0
        self._last_send_time: float | None = None
        self._last_stopped: bool = False
        self._fast_remaining: int = 0

    def send_now(self, sim_time: float, autoref: Autoref) -> bytes:
        """Build and broadcast one player-facing control message immediately."""
        payload = autoref.control_message(packet_number=self._packet_number, true_data=False)
        self._socket.sendto(payload, (self.host, self.port))
        self._packet_number = (self._packet_number + 1) & 0xFF
        self._last_send_time = sim_time
        return payload

    def maybe_send(self, sim_time: float, autoref: Autoref, *, stopped: bool, force: bool = False) -> bool:
        """Broadcast a packet if due by sim-time interval, stop transition, or forced update."""
        entered_stopped = stopped and not self._last_stopped
        self._last_stopped = stopped

        if entered_stopped:
            self._fast_remaining = self.fast_send_count
            self.send_now(sim_time, autoref)
            return True

        if force or self._last_send_time is None:
            self.send_now(sim_time, autoref)
            return True

        interval = self.fast_send_interval if self._fast_remaining > 0 else self.send_interval
        if sim_time - self._last_send_time + 1e-9 < interval:
            return False

        if self._fast_remaining > 0:
            self._fast_remaining -= 1
        self.send_now(sim_time, autoref)
        return True

    def close(self) -> None:
        """Close the underlying UDP socket."""
        self._socket.close()


class GameControllerReturnReceiver:
    """Non-blocking UDP receiver for GameControlReturnData packets sent back by robots."""

    def __init__(self, host: str = "0.0.0.0", port: int = DEFAULT_RETURN_PORT):
        if port < 0 or port > 65535:
            raise ValueError(f"Invalid UDP return port {port}")
        self.host = host
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._socket.bind((host, port))
        self._socket.setblocking(False)
        self.port: int = int(self._socket.getsockname()[1])

    def poll(self) -> list[tuple[int, int]]:
        """Drain all queued return packets and return valid (team_number, player_number) pairs."""
        responded: list[tuple[int, int]] = []
        while True:
            try:
                data, _ = self._socket.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                parsed = GameControlReturnDataStruct.parse(data)
            except ConstructError:
                continue
            responded.append((int(parsed.team_number), int(parsed.player_number)))
        return responded

    def close(self) -> None:
        """Close the underlying UDP socket."""
        self._socket.close()
