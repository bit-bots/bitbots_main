import importlib.util
import struct
import sys
from pathlib import Path

import pytest

_SCRIPT_PATH = Path(__file__).resolve().parents[1] / "joystick_service.py"
_SPEC = importlib.util.spec_from_file_location("joystick_service", _SCRIPT_PATH)
assert _SPEC is not None
assert _SPEC.loader is not None
js = importlib.util.module_from_spec(_SPEC)
sys.modules["joystick_service"] = js
_SPEC.loader.exec_module(js)


def _pack_js_event(value: int, event_type: int, number: int, time_ms: int = 0) -> bytes:
    return struct.pack(js.JS_EVENT_FORMAT, time_ms, value, event_type, number)


class TestButtonMappingAndEvents:
    def test_default_button_mapping_is_valid(self):
        mapping = js.ButtonMapping()
        assert (mapping.select, mapping.start, mapping.lb, mapping.rb) == (6, 7, 4, 5)

    def test_rejects_negative_button_index(self):
        with pytest.raises(ValueError, match="non-negative"):
            js.ButtonMapping(select=-1)

    def test_rejects_duplicate_button_indices(self):
        with pytest.raises(ValueError, match="distinct"):
            js.ButtonMapping(select=6, start=6, lb=4, rb=5)

    def test_parse_js_event_unpacks_correctly(self):
        raw = _pack_js_event(value=1, event_type=js.JS_EVENT_BUTTON | js.JS_EVENT_INIT, number=6, time_ms=42)
        assert js.parse_js_event(raw) == (42, 1, js.JS_EVENT_BUTTON | js.JS_EVENT_INIT, 6)

    def test_parse_js_event_rejects_wrong_size(self):
        with pytest.raises(ValueError, match="Expected 8 bytes"):
            js.parse_js_event(b"\x00\x01\x02")


class TestComboDetector:
    def test_start_combo_requires_full_hold_and_fires_once(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=3.0)
        detector.update_button(6, True)  # Select
        detector.update_button(7, True)  # Start
        detector.update_button(4, True)  # LB

        assert detector.evaluate(10.0) is None
        assert detector.time_until_trigger(10.5) == pytest.approx(2.5)
        assert detector.evaluate(12.99) is None
        assert detector.evaluate(13.0) is js.Action.START_JOYSTICK
        # Continued hold does not fire again.
        assert detector.time_until_trigger(13.5) is None
        assert detector.evaluate(20.0) is None

        # Releasing and holding again fires a second time.
        detector.update_button(4, False)
        assert detector.evaluate(20.1) is None
        detector.update_button(4, True)
        assert detector.evaluate(21.0) is None
        assert detector.evaluate(24.0) is js.Action.START_JOYSTICK

    def test_stop_combo_triggers_after_hold(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.5)
        for btn in (6, 7, 5):  # Select + Start + RB
            detector.update_button(btn, True)

        assert detector.evaluate(1.0) is None
        assert detector.evaluate(3.49) is None
        assert detector.evaluate(3.5) is js.Action.STOP_ALL

    def test_early_release_cancels_hold(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=3.0)
        for btn in (6, 7, 4):
            detector.update_button(btn, True)
        assert detector.evaluate(0.0) is None
        assert detector.evaluate(2.0) is None

        detector.update_button(7, False)
        assert detector.evaluate(2.1) is None
        assert detector.time_until_trigger(2.1) is None

        # Re-pressing starts a fresh 3-second hold.
        detector.update_button(7, True)
        assert detector.evaluate(2.2) is None
        assert detector.evaluate(4.5) is None
        assert detector.evaluate(5.2) is js.Action.START_JOYSTICK

    def test_both_lb_and_rb_pressed_is_ambiguous_and_cancels(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.0)
        for btn in (6, 7, 4):
            detector.update_button(btn, True)
        assert detector.evaluate(0.0) is None

        detector.update_button(5, True)  # Now Select + Start + LB + RB
        assert detector.active_combo() is None
        assert detector.evaluate(1.0) is None
        assert detector.evaluate(5.0) is None

    def test_switching_lb_to_rb_restarts_hold_timer(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.0)
        for btn in (6, 7, 4):
            detector.update_button(btn, True)
        assert detector.evaluate(0.0) is None
        assert detector.evaluate(1.5) is None

        # Swap LB -> RB before trigger
        detector.update_button(4, False)
        detector.update_button(5, True)
        assert detector.evaluate(1.6) is None
        assert detector.evaluate(3.5) is None
        assert detector.evaluate(3.6) is js.Action.STOP_ALL

    def test_unrelated_teleop_combos_do_not_trigger(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=1.0)
        # LB + RB + Y (HCM sit) and RB (kick)
        for btn in (4, 5, 3):
            detector.update_button(btn, True)
        assert detector.evaluate(0.0) is None
        assert detector.evaluate(5.0) is None

    def test_reset_clears_pressed_buttons_and_hold(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.0)
        for btn in (6, 7, 5):
            detector.update_button(btn, True)
        assert detector.evaluate(0.0) is None
        detector.reset()
        assert detector.pressed_buttons == set()
        assert detector.evaluate(10.0) is None
