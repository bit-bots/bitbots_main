from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from game_controller import (
    Color,
    CompetitionParams,
    GameController,
    Params,
    SetPlay,
    Side,
    SideMapping,
    StartSetPlay,
    TeamParams,
)


def test_game_controller_import_and_controller_creation():
    config_directory = Path(get_package_share_directory("game_controller_vendor")) / "config"
    competition = CompetitionParams((config_directory / "small_advanced" / "params.yaml").read_text())
    params = Params(
        competition,
        TeamParams(1, Color.BLUE, Color.YELLOW),
        TeamParams(2, Color.RED, Color.BLACK),
        Side.HOME,
        SideMapping.HOME_DEFENDS_LEFT_GOAL,
    )
    game_controller = GameController(params)

    assert game_controller.apply(StartSetPlay(SetPlay.KICK_OFF, side=Side.HOME))
    assert game_controller.control_message()
