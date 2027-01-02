"""Status formatting and mjviser GUI controls for the automatic referee."""

from collections.abc import Callable, Collection

from game_controller import Features, Side

from bitbots_mujoco_sim.autoref import Autoref, GameStateSnapshot
from bitbots_mujoco_sim.autoref_penalties import SimAutorefFeatures


def _side_label(side: Side) -> str:
    return str(side).removeprefix("Side.")


def format_clock(seconds: int) -> str:
    """Format a signed duration in seconds as MM:SS (with leading '-' if negative)."""
    sign = "-" if seconds < 0 else ""
    mins, secs = divmod(abs(seconds), 60)
    return f"{sign}{mins:02d}:{secs:02d}"


def format_status_markdown(
    snapshot: GameStateSnapshot,
    present_players: Collection[tuple[Side, int]] | None = None,
) -> str:
    """Render a GameStateSnapshot as a compact Markdown status panel for viser."""
    half = "1st Half" if snapshot.first_half else "2nd Half"
    state_line = f"**{snapshot.state}**"
    if snapshot.stopped:
        state_line += " — **STOPPED**"

    set_play_text = snapshot.set_play
    if snapshot.kicking_side is not None:
        set_play_text += f" ({_side_label(snapshot.kicking_side)})"

    lines = [
        f"### Home (Blue #{snapshot.home_team_number}) `{snapshot.home_score} : {snapshot.away_score}` Away (Red #{snapshot.away_team_number})",
        f"- **Phase:** {half} ({snapshot.phase})",
        f"- **State:** {state_line}",
        f"- **Set Play:** {set_play_text}",
        f"- **Clock:** `{format_clock(snapshot.secs_remaining)}` | **Secondary:** `{format_clock(snapshot.secondary_time)}`",
    ]
    visible_penalties = (
        [p for p in snapshot.penalties if (p.side, p.player) in present_players]
        if present_players is not None
        else list(snapshot.penalties)
    )
    if visible_penalties:
        penalty_items = [
            f"{_side_label(p.side)} #{p.player}: {p.penalty} ({p.secs_till_unpenalized}s)" for p in visible_penalties
        ]
        lines.append("- **Penalties:** " + ", ".join(penalty_items))
    else:
        lines.append("- **Penalties:** None")
    return "\n".join(lines)


def format_hud_text(snapshot: GameStateSnapshot) -> str:
    """Render a compact multi-line HUD overlay for the native MuJoCo viewer."""
    half = "1H" if snapshot.first_half else "2H"
    stopped = " [STOPPED]" if snapshot.stopped else ""
    set_play = f" | {snapshot.set_play}" if snapshot.set_play != "NONE" else ""
    return (
        f"Home {snapshot.home_score} : {snapshot.away_score} Away ({half} {format_clock(snapshot.secs_remaining)})\n"
        f"{snapshot.state}{set_play}{stopped}"
    )


class AutorefGui:
    """Viser sidebar panel displaying live autoref status and referee controls.

    All actions are dispatched through ``enqueue_action`` so they execute on the
    simulation thread that owns the ``GameController`` instance (which is not
    thread-safe across threads).
    """

    def __init__(
        self,
        gui,
        initial_features: Features,
        enqueue_action: Callable[[Callable[[Autoref], None]], None],
        initial_snapshot: GameStateSnapshot | None = None,
        present_players: Collection[tuple[Side, int]] | None = None,
        initial_sim_features: SimAutorefFeatures | None = None,
        on_sim_feature_toggle: Callable[[SimAutorefFeatures, bool], None] | None = None,
    ):
        self._enqueue_action = enqueue_action
        self._present_players: set[tuple[Side, int]] | None = (
            set(present_players) if present_players is not None else None
        )
        self._last_snapshot: GameStateSnapshot | None = None
        self._feature_checkboxes: dict[Features, object] = {}
        self._sim_feature_checkboxes: dict[SimAutorefFeatures, object] = {}

        with gui.add_folder("Autoref", expand_by_default=True):
            initial_md = (
                format_status_markdown(initial_snapshot, present_players=self._present_players)
                if initial_snapshot is not None
                else "_Waiting..._"
            )
            self._status_md = gui.add_markdown(initial_md)

            self._start_kickoff_btn = gui.add_button("Start Kick-Off")
            self._wait_for_set_btn = gui.add_button("Switch to Set")
            self._start_playing_btn = gui.add_button("Start Playing")
            self._stop_play_btn = gui.add_button("Stop Play")
            self._resume_play_btn = gui.add_button("Resume Play")
            self._switch_half_btn = gui.add_button("Switch Half")

            @self._start_kickoff_btn.on_click
            def _(_event) -> None:
                self._enqueue_action(lambda autoref: autoref.start_kick_off())

            @self._wait_for_set_btn.on_click
            def _(_event) -> None:
                self._enqueue_action(lambda autoref: autoref.wait_for_set_play())

            @self._start_playing_btn.on_click
            def _(_event) -> None:
                self._enqueue_action(lambda autoref: autoref.free_set_play())

            @self._stop_play_btn.on_click
            def _(_event) -> None:
                self._enqueue_action(lambda autoref: autoref.stop_play())

            @self._resume_play_btn.on_click
            def _(_event) -> None:
                self._enqueue_action(lambda autoref: autoref.resume_play())

            @self._switch_half_btn.on_click
            def _(_event) -> None:
                self._enqueue_action(lambda autoref: autoref.switch_half())

            with gui.add_folder("Autoref Features", expand_by_default=False):
                for flag in Features:
                    label = flag.name.replace("_", " ").title()
                    checkbox = gui.add_checkbox(label, bool(initial_features & flag))
                    self._feature_checkboxes[flag] = checkbox

                    @checkbox.on_update
                    def _(_event, _flag=flag, _cb=checkbox) -> None:
                        enabled = bool(_cb.value)

                        def _toggle(autoref: Autoref, f=_flag, on=enabled) -> None:
                            autoref.features = (autoref.features | f) if on else (autoref.features & ~f)

                        self._enqueue_action(_toggle)

                if initial_sim_features is not None and on_sim_feature_toggle is not None:
                    for sim_flag in SimAutorefFeatures:
                        label = sim_flag.name.replace("_", " ").title()
                        checkbox = gui.add_checkbox(label, bool(initial_sim_features & sim_flag))
                        self._sim_feature_checkboxes[sim_flag] = checkbox

                        @checkbox.on_update
                        def _(_event, _flag=sim_flag, _cb=checkbox) -> None:
                            on_sim_feature_toggle(_flag, bool(_cb.value))

        if initial_snapshot is not None:
            self.update(initial_snapshot)

    def update(self, snapshot: GameStateSnapshot | None) -> None:
        """Refresh the status markdown and button enable states when the snapshot changes."""
        if snapshot is None or snapshot is self._last_snapshot:
            return
        self._last_snapshot = snapshot
        self._status_md.content = format_status_markdown(snapshot, present_players=self._present_players)

        self._start_kickoff_btn.disabled = snapshot.state not in ("INITIAL", "TIMEOUT")
        self._wait_for_set_btn.disabled = snapshot.state != "READY"
        self._start_playing_btn.disabled = snapshot.state != "SET"
        self._stop_play_btn.disabled = snapshot.stopped
        self._resume_play_btn.disabled = not snapshot.stopped
        self._switch_half_btn.disabled = not (snapshot.first_half and snapshot.state == "FINISHED")
