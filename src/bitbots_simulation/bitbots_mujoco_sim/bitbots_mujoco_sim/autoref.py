"""Automatic referee wrapper around the Rust GameController Python bindings."""

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from game_controller import (
    Action,
    ActionSource,
    Autoreferee,
    Color,
    Command,
    CompetitionParams,
    Features,
    FieldDimensions,
    FreeSetPlay,
    GameController,
    Params,
    PlayerPose,
    SelectGoalkeeper,
    SetPlay,
    Side,
    SideMapping,
    StartSetPlay,
    StopPlay,
    SwitchHalf,
    TeamParams,
    WaitForSetPlay,
)
from game_controller_hsl.data.game_control_data import (
    GAME_CONTROLLER_STRUCT_HEADER,
    GameControlDataStruct,
)

from bitbots_mujoco_sim.game_setup import RobotMetadata
from bitbots_mujoco_sim.world import BASE_TEAM_ID

# True-data (monitor) packets share the RoboCupGameControlData layout with a different 4-byte header.
_MONITOR_HEADER = b"RGTD"
_VALID_HEADERS = (GAME_CONTROLLER_STRUCT_HEADER, _MONITOR_HEADER)
_KICKING_TEAM_NONE = 255


@dataclass(frozen=True)
class AutorefConfig:
    """Configuration for the GameController and Autoreferee."""

    competition: str = "small_advanced"
    features: Features = Features.ALL
    kick_off_side: Side = Side.HOME
    # In world.py team 0 (HOME) defends -x and team 1 (AWAY) defends +x.
    # In game_controller_autoreferee, the "left" goal is at +x, so HOME_DEFENDS_RIGHT_GOAL
    # aligns the autoref coordinate frame 1:1 with MuJoCo world coordinates.
    side_mapping: SideMapping = SideMapping.HOME_DEFENDS_RIGHT_GOAL
    time_until_switch_to_set: float = 2.0
    time_until_switch_to_playing: float = 1.0
    time_until_resume: float = 3.0
    time_until_ball_free: float = 1.0
    penalty_placement_distance: float = 0.3
    home_team_number: int = BASE_TEAM_ID
    away_team_number: int = BASE_TEAM_ID + 1
    home_field_color: Color = Color.BLUE
    home_goalie_color: Color = Color.YELLOW
    away_field_color: Color = Color.RED
    away_goalie_color: Color = Color.GREEN


@dataclass(frozen=True)
class PlayerPenaltyStatus:
    """Active penalty status for one player."""

    side: Side
    player: int
    penalty: str
    secs_till_unpenalized: int
    cautions: int


@dataclass(frozen=True)
class GameStateSnapshot:
    """Decoded view of the current GameController state for logging, UI, and host logic."""

    phase: str
    state: str
    set_play: str
    stopped: bool
    first_half: bool
    kicking_team: int
    kicking_side: Side | None
    secs_remaining: int
    secondary_time: int
    home_team_number: int
    away_team_number: int
    home_score: int
    away_score: int
    home_goalkeeper: int
    away_goalkeeper: int
    home_defends_left_goal: bool
    penalties: tuple[PlayerPenaltyStatus, ...]


def load_competition_params(competition: str, vendor_share: str | Path | None = None) -> CompetitionParams:
    """Load competition rules YAML from game_controller_vendor."""
    share_dir = (
        Path(vendor_share) if vendor_share is not None else Path(get_package_share_directory("game_controller_vendor"))
    )
    config_dir = share_dir / "config"
    params_path = config_dir / competition / "params.yaml"
    if not params_path.is_file():
        available = sorted(p.name for p in config_dir.iterdir() if p.is_dir()) if config_dir.is_dir() else []
        raise ValueError(
            f"Unknown GameController competition '{competition}' (missing {params_path}). "
            f"Available competitions: {', '.join(available)}"
        )
    return CompetitionParams(params_path.read_text())


def decode_control_message(
    data: bytes,
    home_team_number: int,
    away_team_number: int,
) -> GameStateSnapshot:
    """Decode a RoboCupGameControlData packet into a GameStateSnapshot."""
    expected_size = GameControlDataStruct.sizeof()
    if len(data) != expected_size:
        raise ValueError(f"Expected {expected_size} bytes for control message, got {len(data)}")

    header_len = len(GAME_CONTROLLER_STRUCT_HEADER)
    header = data[:header_len]
    if header not in _VALID_HEADERS:
        raise ValueError(f"Unexpected GameController packet header {header!r}")

    # GameControlDataStruct enforces the player header; monitor packets share the identical layout.
    parse_bytes = GAME_CONTROLLER_STRUCT_HEADER + data[header_len:]
    parsed = GameControlDataStruct.parse(parse_bytes)

    team_order = [int(team.team_number) for team in parsed.teams]
    teams_by_number = {int(team.team_number): team for team in parsed.teams}
    if home_team_number not in teams_by_number or away_team_number not in teams_by_number:
        raise ValueError(
            f"Teams {home_team_number}/{away_team_number} not found in control message (found {team_order})"
        )

    home_team = teams_by_number[home_team_number]
    away_team = teams_by_number[away_team_number]

    penalties: list[PlayerPenaltyStatus] = []
    for side, team in ((Side.HOME, home_team), (Side.AWAY, away_team)):
        for idx, player in enumerate(team.players, start=1):
            penalty_name = str(player.penalty).removeprefix("PENALTY_")
            if penalty_name not in ("NONE", "SUBSTITUTE"):
                penalties.append(
                    PlayerPenaltyStatus(
                        side=side,
                        player=idx,
                        penalty=penalty_name,
                        secs_till_unpenalized=int(player.secs_till_unpenalized),
                        cautions=int(player.cautions),
                    )
                )

    kicking_team = int(parsed.kicking_team)
    if kicking_team == home_team_number:
        kicking_side: Side | None = Side.HOME
    elif kicking_team == away_team_number:
        kicking_side = Side.AWAY
    elif kicking_team == _KICKING_TEAM_NONE:
        kicking_side = None
    else:
        kicking_side = None

    return GameStateSnapshot(
        phase=str(parsed.game_phase).removeprefix("GAME_PHASE_"),
        state=str(parsed.state).removeprefix("STATE_"),
        set_play=str(parsed.set_play).removeprefix("SET_PLAY_"),
        stopped=bool(parsed.stopped),
        first_half=bool(parsed.first_half),
        kicking_team=kicking_team,
        kicking_side=kicking_side,
        secs_remaining=int(parsed.secs_remaining),
        secondary_time=int(parsed.secondary_time),
        home_team_number=home_team_number,
        away_team_number=away_team_number,
        home_score=int(home_team.score),
        away_score=int(away_team.score),
        home_goalkeeper=int(home_team.goalkeeper),
        away_goalkeeper=int(away_team.goalkeeper),
        home_defends_left_goal=(team_order[0] == home_team_number),
        penalties=tuple(penalties),
    )


class Autoref:
    """High-level automatic referee managing a GameController and Autoreferee pair."""

    def __init__(
        self,
        field_dimensions: FieldDimensions,
        robot_metadata: Sequence[RobotMetadata] = (),
        config: AutorefConfig | None = None,
        vendor_share: str | Path | None = None,
    ):
        self.config = config or AutorefConfig()
        competition = load_competition_params(self.config.competition, vendor_share=vendor_share)
        params = Params(
            competition,
            TeamParams(
                self.config.home_team_number,
                self.config.home_field_color,
                self.config.home_goalie_color,
            ),
            TeamParams(
                self.config.away_team_number,
                self.config.away_field_color,
                self.config.away_goalie_color,
            ),
            self.config.kick_off_side,
            self.config.side_mapping,
        )
        self.gc = GameController(params)
        self.autoreferee = Autoreferee(
            self.config.features,
            field_dimensions,
            time_until_switch_to_set=self.config.time_until_switch_to_set,
            time_until_switch_to_playing=self.config.time_until_switch_to_playing,
            time_until_resume=self.config.time_until_resume,
            time_until_ball_free=self.config.time_until_ball_free,
            penalty_placement_distance=self.config.penalty_placement_distance,
        )
        self._ball_radius = field_dimensions.ball_radius
        self._last_ball_placement: tuple[float, float] | None = None
        self._ball_placement_count = 0
        self._select_goalkeepers(robot_metadata)

    def _select_goalkeepers(self, robot_metadata: Sequence[RobotMetadata]) -> None:
        """Align GameController's designated goalkeepers with the simulated robot roles."""
        for meta in robot_metadata:
            if meta.role == "goalie":
                self.gc.apply(SelectGoalkeeper(meta.side, meta.bot_id), source=ActionSource.USER)

    @property
    def features(self) -> Features:
        return self.autoreferee.features

    @features.setter
    def features(self, value: Features) -> None:
        self.autoreferee.features = value

    @property
    def walk_in_placement_pending(self) -> bool:
        return self.autoreferee.walk_in_placement_pending

    def step(
        self,
        dt: float,
        ball_pos: tuple[float, float, float],
        players: dict[tuple[Side, int], PlayerPose],
        ball_contacts: Iterable[tuple[Side, int]] = (),
    ) -> list[Command]:
        """Advance GameController time, report ball contacts, and run one autoref update."""
        self.gc.seek(dt)
        for side, player in ball_contacts:
            self.autoreferee.ball_contact(self.gc, side, player)
        commands = list(self.autoreferee.update(self.gc, ball_pos, players))
        for command in commands:
            if isinstance(command, Command.PlaceBall):
                self._last_ball_placement = (command.x, command.y)
                self._ball_placement_count += 1
        return commands

    @property
    def ball_placement_count(self) -> int:
        """Number of ball placements the Autoreferee has commanded so far."""
        return self._ball_placement_count

    def is_ball_placed_since(self, placement_count: int, ball_pos: tuple[float, float, float]) -> bool:
        """Return whether a placement commanded after the given count has been observed.

        The Autoreferee delays a placement while a robot blocks the spot. Without the PLACE_BALL
        feature there is no placement to wait for.
        """
        if not self.features & Features.PLACE_BALL:
            return True
        if self._ball_placement_count <= placement_count or self._last_ball_placement is None:
            return False
        x, y = self._last_ball_placement
        return math.hypot(ball_pos[0] - x, ball_pos[1] - y) <= self._ball_radius

    def apply(self, action: Action, source: ActionSource = ActionSource.USER) -> bool:
        """Apply a GameController action if legal."""
        return self.gc.apply(action, source=source)

    def is_legal(self, action: Action) -> bool:
        """Return whether a GameController action is currently legal."""
        return self.gc.is_legal(action)

    def start_kick_off(self, side: Side | None = None) -> bool:
        """Start the scheduled kick-off (switching Initial/Timeout -> Ready)."""
        kick_side = side if side is not None else self.snapshot().kicking_side
        return self.gc.apply(StartSetPlay(SetPlay.KICK_OFF, side=kick_side), source=ActionSource.USER)

    def wait_for_set_play(self) -> bool:
        """Switch from Ready to Set."""
        return self.gc.apply(WaitForSetPlay(), source=ActionSource.USER)

    def free_set_play(self) -> bool:
        """Switch from Set to Playing."""
        return self.gc.apply(FreeSetPlay(), source=ActionSource.USER)

    def stop_play(self) -> bool:
        """Stop play (referee stop)."""
        return self.gc.apply(StopPlay(resume=False), source=ActionSource.USER)

    def resume_play(self) -> bool:
        """Resume play after a stop."""
        return self.gc.apply(StopPlay(resume=True), source=ActionSource.USER)

    def switch_half(self) -> bool:
        """Switch from the finished first half to the second half (swapping sides)."""
        return self.gc.apply(SwitchHalf(), source=ActionSource.USER)

    def control_message(self, packet_number: int = 0, true_data: bool = False) -> bytes:
        """Serialize the current GameController state as a RoboCupGameControlData packet."""
        return self.gc.control_message(packet_number=packet_number, true_data=true_data)

    def snapshot(self, true_data: bool = True) -> GameStateSnapshot:
        """Decode the current GameController state into a structured snapshot."""
        return decode_control_message(
            self.gc.control_message(packet_number=0, true_data=true_data),
            home_team_number=self.config.home_team_number,
            away_team_number=self.config.away_team_number,
        )
