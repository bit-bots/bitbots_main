from contextlib import contextmanager

from bitbots_mujoco_sim.autoref import Autoref, GameStateSnapshot, PlayerPenaltyStatus
from bitbots_mujoco_sim.autoref_gui import AutorefGui, format_clock, format_hud_text, format_status_markdown
from bitbots_mujoco_sim.autoref_penalties import SimAutorefFeatures
from game_controller import Features, FieldDimensions, Side


class _FakeWidget:
    def __init__(self, label: str, value=None):
        self.label = label
        self.value = value
        self.content = label
        self.disabled = False
        self._callbacks = []

    def on_click(self, fn):
        self._callbacks.append(fn)
        return fn

    def on_update(self, fn):
        self._callbacks.append(fn)
        return fn

    def trigger(self):
        for cb in self._callbacks:
            cb(None)


class _FakeGui:
    def __init__(self):
        self.buttons: dict[str, _FakeWidget] = {}
        self.checkboxes: dict[str, _FakeWidget] = {}
        self.markdowns: list[_FakeWidget] = []

    @contextmanager
    def add_folder(self, label: str, *, expand_by_default: bool = True):
        yield

    def add_markdown(self, content: str):
        widget = _FakeWidget(content)
        self.markdowns.append(widget)
        return widget

    def add_button(self, label: str):
        widget = _FakeWidget(label)
        self.buttons[label] = widget
        return widget

    def add_checkbox(self, label: str, initial_value: bool):
        widget = _FakeWidget(label, value=initial_value)
        self.checkboxes[label] = widget
        return widget


def _sample_snapshot(**overrides) -> GameStateSnapshot:
    defaults = dict(
        phase="NORMAL",
        state="PLAYING",
        set_play="THROW_IN",
        stopped=True,
        first_half=True,
        kicking_team=7,
        kicking_side=Side.AWAY,
        secs_remaining=582,
        secondary_time=45,
        home_team_number=6,
        away_team_number=7,
        home_score=2,
        away_score=1,
        home_goalkeeper=2,
        away_goalkeeper=2,
        home_defends_left_goal=False,
        penalties=(
            PlayerPenaltyStatus(
                side=Side.HOME,
                player=1,
                penalty="LEAVING_THE_FIELD",
                secs_till_unpenalized=40,
                cautions=0,
            ),
        ),
    )
    defaults.update(overrides)
    return GameStateSnapshot(**defaults)


def test_format_clock():
    assert format_clock(600) == "10:00"
    assert format_clock(65) == "01:05"
    assert format_clock(0) == "00:00"
    assert format_clock(-7) == "-00:07"


def test_format_status_markdown_and_hud():
    snap = _sample_snapshot(
        penalties=(
            PlayerPenaltyStatus(
                side=Side.HOME,
                player=1,
                penalty="LEAVING_THE_FIELD",
                secs_till_unpenalized=40,
                cautions=0,
            ),
            PlayerPenaltyStatus(
                side=Side.HOME,
                player=3,
                penalty="PICK_UP",
                secs_till_unpenalized=0,
                cautions=0,
            ),
        )
    )
    md = format_status_markdown(snap, present_players={(Side.HOME, 1), (Side.AWAY, 1)})
    assert "2 : 1" in md
    assert "STOPPED" in md
    assert "THROW_IN (AWAY)" in md
    assert "09:42" in md
    assert "HOME #1: LEAVING_THE_FIELD (40s)" in md
    assert "HOME #3" not in md

    hud = format_hud_text(snap)
    assert "Home 2 : 1 Away (1H 09:42)" in hud
    assert "PLAYING | THROW_IN [STOPPED]" in hud


def test_autoref_gui_buttons_and_feature_toggles():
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
    autoref = Autoref(dims)
    fake_gui = _FakeGui()
    queued = []

    sim_toggles: list[tuple[SimAutorefFeatures, bool]] = []

    panel = AutorefGui(
        fake_gui,
        initial_features=autoref.features,
        enqueue_action=queued.append,
        initial_snapshot=autoref.snapshot(),
        initial_sim_features=SimAutorefFeatures.ALL,
        on_sim_feature_toggle=lambda flag, enabled: sim_toggles.append((flag, enabled)),
    )

    assert not fake_gui.buttons["Start Kick-Off"].disabled
    assert fake_gui.buttons["Switch to Set"].disabled
    assert fake_gui.buttons["Resume Play"].disabled
    assert not fake_gui.buttons["Stop Play"].disabled

    # Trigger Start Kick-Off -> Switch to Set -> Start Playing -> Stop Play via queued actions.
    fake_gui.buttons["Start Kick-Off"].trigger()
    queued.pop()(autoref)
    assert autoref.snapshot().state == "READY"
    panel.update(autoref.snapshot())
    assert fake_gui.buttons["Start Kick-Off"].disabled
    assert not fake_gui.buttons["Switch to Set"].disabled

    fake_gui.buttons["Switch to Set"].trigger()
    queued.pop()(autoref)
    assert autoref.snapshot().state == "SET"
    panel.update(autoref.snapshot())
    assert not fake_gui.buttons["Start Playing"].disabled

    fake_gui.buttons["Start Playing"].trigger()
    queued.pop()(autoref)
    assert autoref.snapshot().state == "PLAYING"

    fake_gui.buttons["Stop Play"].trigger()
    queued.pop()(autoref)
    assert autoref.snapshot().stopped is True
    panel.update(autoref.snapshot())
    assert fake_gui.buttons["Stop Play"].disabled
    assert not fake_gui.buttons["Resume Play"].disabled

    # Toggle one autoref feature flag off and verify bit clears.
    ball_out_cb = fake_gui.checkboxes["Ball Out"]
    assert ball_out_cb.value is True
    ball_out_cb.value = False
    ball_out_cb.trigger()
    queued.pop()(autoref)
    assert not (autoref.features & Features.BALL_OUT)

    # Toggle a simulator-side penalty feature checkbox off and verify callback receives it.
    pushing_cb = fake_gui.checkboxes["Penalize Pushing"]
    assert pushing_cb.value is True
    pushing_cb.value = False
    pushing_cb.trigger()
    assert sim_toggles == [(SimAutorefFeatures.PENALIZE_PUSHING, False)]
