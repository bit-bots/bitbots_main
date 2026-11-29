import errno
import importlib.util
import os
import select
import struct
import sys
from pathlib import Path
from unittest.mock import MagicMock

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


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, delta: float) -> float:
        self.now += delta
        return self.now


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

    def test_find_joystick_candidates_auto_sorts_numerically(self, tmp_path):
        for name in ("js10", "js2", "js0", "js1"):
            (tmp_path / name).touch()
        pattern = str(tmp_path / "js*")
        result = js.find_joystick_candidates("auto", js_glob=pattern)
        assert [Path(p).name for p in result] == ["js0", "js1", "js2", "js10"]

    def test_find_joystick_candidates_explicit_path(self, tmp_path):
        dev = tmp_path / "js0"
        assert js.find_joystick_candidates(str(dev)) == []
        dev.touch()
        assert js.find_joystick_candidates(str(dev)) == [str(dev)]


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


class TestJoystickReader:
    def test_reads_events_including_partial_chunks_and_detects_eof(self):
        read_fd, write_fd = os.pipe()
        os.set_blocking(read_fd, False)
        clock = FakeClock()
        reader = js.JoystickReader(device_spec="/dev/input/js0", clock=clock)
        poller = select.poll()
        poller.register(read_fd, select.POLLIN | select.POLLERR | select.POLLHUP | select.POLLNVAL)
        reader._fd = read_fd
        reader._device_path = "/dev/input/js0"
        reader._poller = poller

        try:
            ev1 = _pack_js_event(1, js.JS_EVENT_BUTTON, 6, time_ms=10)
            ev2 = _pack_js_event(0, js.JS_EVENT_BUTTON, 6, time_ms=20)
            # Write partial first event, then the remainder + second event.
            os.write(write_fd, ev1[:3])
            assert reader.read_events(0.05) == []

            os.write(write_fd, ev1[3:] + ev2)
            assert reader.read_events(0.05) == [
                (10, 1, js.JS_EVENT_BUTTON, 6),
                (20, 0, js.JS_EVENT_BUTTON, 6),
            ]

            # Closing writer simulates disconnect (POLLHUP / EOF).
            os.close(write_fd)
            write_fd = -1
            with pytest.raises(js.JoystickDisconnectedError):
                reader.read_events(0.05)
        finally:
            reader.close()
            if write_fd != -1:
                os.close(write_fd)

    def test_detects_enodev_on_read(self, monkeypatch):
        reader = js.JoystickReader(device_spec="/dev/input/js0")
        fake_poller = MagicMock()
        fake_poller.poll.return_value = [(42, select.POLLIN)]
        reader._fd = 42
        reader._device_path = "/dev/input/js0"
        reader._poller = fake_poller

        def _raise_enodev(_fd, _size):
            raise OSError(errno.ENODEV, "No such device")

        monkeypatch.setattr(os, "read", _raise_enodev)
        with pytest.raises(js.JoystickDisconnectedError, match="Read failed"):
            reader.read_events(0.05)
        reader._fd = None  # Avoid closing fake fd 42

    def test_detects_replaced_device_inode_on_idle_poll(self, tmp_path, monkeypatch):
        dev_path = tmp_path / "js0"
        dev_path.write_bytes(b"")
        clock = FakeClock(0.0)
        monkeypatch.setattr(js, "get_joystick_button_count", lambda _fd: 11)
        reader = js.JoystickReader(device_spec=str(dev_path), stat_check_interval=1.0, clock=clock)
        assert reader.connect()
        try:
            # Replace device node with a new file (different inode).
            dev_path.unlink()
            dev_path.write_bytes(b"")
            clock.advance(1.5)
            # Mock poll timeout (no input events)
            reader._poller = MagicMock()
            reader._poller.poll.return_value = []
            with pytest.raises(js.JoystickDisconnectedError, match="replaced"):
                reader.read_events(0.01)
        finally:
            reader.close()

    def test_connect_falls_back_to_next_candidate_on_enodev(self, tmp_path, monkeypatch):
        js0 = tmp_path / "js0"
        js1 = tmp_path / "js1"
        js0.touch()
        js1.touch()
        monkeypatch.setattr(js, "find_joystick_candidates", lambda _spec: [str(js0), str(js1)])
        monkeypatch.setattr(js, "get_joystick_button_count", lambda _fd: 11)

        real_open = os.open

        def _open(path, flags):
            if path == str(js0):
                raise OSError(errno.ENODEV, "No such device")
            return real_open(path, flags)

        monkeypatch.setattr(os, "open", _open)
        reader = js.JoystickReader(device_spec="auto")
        assert reader.connect()
        assert reader.device_path == str(js1)
        reader.close()

    def test_get_joystick_button_count_uses_jsiocgbuttons_ioctl(self, monkeypatch):
        assert js.JSIOCGBUTTONS == 0x80016A12

        def _fake_ioctl(fd: int, request: int, buf: bytearray):
            assert fd == 7
            assert request == js.JSIOCGBUTTONS
            buf[0] = 11
            return 0

        monkeypatch.setattr(js.fcntl, "ioctl", _fake_ioctl)
        assert js.get_joystick_button_count(7) == 11

    def test_connect_rejects_wrong_button_count_and_recovers_after_mode_switch(self, tmp_path, monkeypatch):
        dev = tmp_path / "js0"
        dev.touch()
        reported_buttons = [16]
        monkeypatch.setattr(js, "get_joystick_button_count", lambda _fd: reported_buttons[0])

        records: list[str] = []

        class _CaptureHandler(js.logging.Handler):
            def emit(self, record):
                records.append(record.getMessage())

        handler = _CaptureHandler()
        js.LOGGER.addHandler(handler)
        reader = js.JoystickReader(device_spec=str(dev), expected_buttons=11)
        try:
            # Wrong controller mode (16 buttons instead of 11): rejected, logged once.
            assert not reader.connect()
            assert not reader.connected
            assert not reader.connect()
            assert len(records) == 1
            assert "reports 16 buttons, expected 11" in records[0]

            # Controller switches mode and now reports 11 buttons: connects cleanly.
            reported_buttons[0] = 11
            assert reader.connect()
            assert reader.connected
            assert reader.device_path == str(dev)
        finally:
            reader.close()
            js.LOGGER.removeHandler(handler)

    def test_connect_auto_skips_device_with_wrong_button_count(self, tmp_path, monkeypatch):
        js0 = tmp_path / "js0"
        js1 = tmp_path / "js1"
        js0.touch()
        js1.touch()
        monkeypatch.setattr(js, "find_joystick_candidates", lambda _spec: [str(js0), str(js1)])

        # Map opened fd inode to simulated button count (js0 -> 13, js1 -> 11).
        js0_ino = js0.stat().st_ino

        def _button_count(fd: int) -> int:
            return 13 if os.fstat(fd).st_ino == js0_ino else 11

        monkeypatch.setattr(js, "get_joystick_button_count", _button_count)

        reader = js.JoystickReader(device_spec="auto", expected_buttons=11)
        assert reader.connect()
        assert reader.device_path == str(js1)
        reader.close()

    def test_connect_rejects_device_when_ioctl_fails(self, tmp_path, monkeypatch):
        dev = tmp_path / "js0"
        dev.touch()

        def _fail_ioctl(_fd: int) -> int:
            raise OSError(errno.ENOTTY, "Inappropriate ioctl for device")

        monkeypatch.setattr(js, "get_joystick_button_count", _fail_ioctl)
        reader = js.JoystickReader(device_spec=str(dev), expected_buttons=11)
        assert not reader.connect()
        assert not reader.connected

    def test_connect_logs_permission_denied_once(self, tmp_path, monkeypatch):
        dev = tmp_path / "js0"
        dev.touch()

        def _deny(_path, _flags):
            raise OSError(errno.EACCES, "Permission denied")

        monkeypatch.setattr(os, "open", _deny)
        records: list[str] = []

        class _CaptureHandler(js.logging.Handler):
            def emit(self, record):
                records.append(record.getMessage())

        handler = _CaptureHandler()
        js.LOGGER.addHandler(handler)
        try:
            reader = js.JoystickReader(device_spec=str(dev))
            assert not reader.connect()
            assert not reader.connect()
        finally:
            js.LOGGER.removeHandler(handler)

        assert len(records) == 1
        assert "Permission denied" in records[0]
