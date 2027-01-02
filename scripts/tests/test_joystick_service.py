import errno
import importlib.util
import os
import select
import signal
import struct
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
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

    def test_release_and_repress_resets_hold_timer_without_intermediate_evaluate(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.0)
        for btn in (6, 7, 4):
            detector.update_button(btn, True)
        assert detector.evaluate(0.0) is None
        assert detector.evaluate(1.9) is None

        # Release and repress LB before evaluate() is called again.
        detector.update_button(4, False)
        detector.update_button(4, True)
        assert detector.evaluate(2.25) is None
        assert detector.time_until_trigger(2.25) == pytest.approx(2.0)
        assert detector.evaluate(4.0) is None
        assert detector.evaluate(4.25) is js.Action.START_JOYSTICK

    def test_release_and_repress_after_trigger_rearms_detector(self):
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.0)
        for btn in (6, 7, 4):
            detector.update_button(btn, True)
        assert detector.evaluate(0.0) is None
        assert detector.evaluate(2.0) is js.Action.START_JOYSTICK

        # Release and repress LB within one batch must rearm the detector.
        detector.update_button(4, False)
        detector.update_button(4, True)
        assert detector.evaluate(2.5) is None
        assert detector.time_until_trigger(2.5) == pytest.approx(2.0)
        assert detector.evaluate(4.5) is js.Action.START_JOYSTICK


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


class TestRumble:
    def test_linux_ff_abi_constants_and_pack_rumble_effect(self):
        assert js.FF_EFFECT_SIZE == 48
        assert js.EVIOCSFF == 0x40304580
        assert js.EVIOCGBIT_FF == 0x80104535

        buf = js.pack_rumble_effect(effect_id=-1, duration_ms=150, strong_magnitude=0x3000, weak_magnitude=0x6000)
        assert len(buf) == 48
        assert struct.unpack_from("<Hh", buf, 0) == (js.FF_RUMBLE, -1)
        assert struct.unpack_from("<H", buf, 10) == (150,)
        assert struct.unpack_from("<HH", buf, 16) == (0x3000, 0x6000)

    def test_find_event_device_for_js_resolves_via_sysfs_and_symlinks(self, tmp_path):
        sys_input = tmp_path / "sys" / "class" / "input"
        dev_input = tmp_path / "dev" / "input"
        (sys_input / "js0" / "device" / "event9").mkdir(parents=True)
        dev_input.mkdir(parents=True)
        js0 = dev_input / "js0"
        js0.touch()
        event9 = dev_input / "event9"
        event9.touch()
        symlink = tmp_path / "by-id-gamepad"
        symlink.symlink_to(js0)

        assert js.find_event_device_for_js(str(symlink), sys_input_root=sys_input, dev_input_root=dev_input) == str(
            event9
        )
        assert (
            js.find_event_device_for_js(str(dev_input / "js9"), sys_input_root=sys_input, dev_input_root=dev_input)
            is None
        )

    def test_rumble_device_opens_uploads_reuses_effect_id_and_writes_play_event(self, tmp_path, monkeypatch):
        event_dev = tmp_path / "event9"
        event_dev.touch()
        monkeypatch.setattr(js, "find_event_device_for_js", lambda _p: str(event_dev))

        uploaded_ids: list[int] = []
        written_events: list[bytes] = []

        def _fake_ioctl(fd: int, request: int, buf: bytearray):
            if request == js.EVIOCGBIT_FF:
                buf[js.FF_RUMBLE // 8] |= 1 << (js.FF_RUMBLE % 8)
                return 0
            if request == js.EVIOCSFF:
                incoming_id = struct.unpack_from("<h", buf, 2)[0]
                uploaded_ids.append(incoming_id)
                if incoming_id == -1:
                    struct.pack_into("<h", buf, 2, 3)  # kernel assigns effect_id=3
                return 0
            raise AssertionError(f"Unexpected ioctl {request:#x}")

        def _fake_write(_fd: int, data: bytes) -> int:
            written_events.append(data)
            return len(data)

        monkeypatch.setattr(js.fcntl, "ioctl", _fake_ioctl)
        monkeypatch.setattr(os, "write", _fake_write)

        rumble = js.RumbleDevice()
        assert rumble.open_for_js("/dev/input/js0") is True
        assert rumble.available is True
        try:
            assert rumble.play(*js.RUMBLE_HOLD_START) is True
            assert rumble.play(*js.RUMBLE_TRIGGERED) is True
            assert uploaded_ids == [-1, 3]
            assert len(written_events) == 2
            for raw in written_events:
                _, _, ev_type, code, value = struct.unpack(js.INPUT_EVENT_FORMAT, raw)
                assert (ev_type, code, value) == (js.EV_FF, 3, 1)
        finally:
            rumble.close()
        assert rumble.available is False

    def test_rumble_device_disables_cleanly_when_ff_rumble_unsupported(self, tmp_path, monkeypatch):
        event_dev = tmp_path / "event9"
        event_dev.touch()
        monkeypatch.setattr(js, "find_event_device_for_js", lambda _p: str(event_dev))
        # Return all-zero FF capability bitmask (no FF_RUMBLE)
        monkeypatch.setattr(js.fcntl, "ioctl", lambda _fd, _req, _buf: 0)

        rumble = js.RumbleDevice()
        assert rumble.open_for_js("/dev/input/js0") is False
        assert rumble.available is False
        assert rumble.play(*js.RUMBLE_HOLD_START) is False

    def test_rumble_device_handles_play_error_without_crashing(self, tmp_path, monkeypatch):
        event_dev = tmp_path / "event9"
        event_dev.touch()
        monkeypatch.setattr(js, "find_event_device_for_js", lambda _p: str(event_dev))

        def _fake_ioctl(_fd: int, request: int, buf: bytearray):
            if request == js.EVIOCGBIT_FF:
                buf[js.FF_RUMBLE // 8] |= 1 << (js.FF_RUMBLE % 8)
                return 0
            raise OSError(errno.ENODEV, "No such device")

        monkeypatch.setattr(js.fcntl, "ioctl", _fake_ioctl)
        rumble = js.RumbleDevice()
        assert rumble.open_for_js("/dev/input/js0") is True
        assert rumble.play(*js.RUMBLE_HOLD_START) is False
        assert rumble.available is False


class TestProcessDetection:
    @pytest.mark.parametrize(
        "cmdline",
        [
            ["/env/bin/python3", "/env/bin/ros2", "launch", "bitbots_bringup", "teamplayer.launch"],
            ["ros2", "launch", "bitbots_bringup", "joystick_standalone.launch"],
            ["/env/bin/python3", "/env/bin/ros2", "run", "bitbots_teleop", "joy_node"],
            ["ros2", "bag", "record", "-a"],
            ["/env/lib/joy_linux/joy_linux_node", "--ros-args", "-r", "__node:=joy_node"],
            ["/ws/install/bitbots_hcm/lib/bitbots_hcm/hcm"],
            ["/env/bin/python3", "/ws/install/bitbots_teleop/lib/bitbots_teleop/joy_node"],
        ],
    )
    def test_identifies_ros_software_cmdlines(self, cmdline):
        assert js.is_ros_software_cmdline(cmdline, Path("/ws")) is True

    @pytest.mark.parametrize(
        "cmdline",
        [
            [],
            ["/env/lib/rmw_zenoh_cpp/rmw_zenohd"],
            ["/env/bin/python3", "/env/bin/ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"],
            ["/env/bin/python3", "-c", "from ros2cli.daemon.daemonize import main; # _ros2_daemon"],
            ["/env/bin/python3", "/env/bin/ros2", "topic", "list"],
            ["/usr/bin/python3", "/ws/scripts/joystick_service.py", "--device", "auto"],
            ["/bin/bash"],
            ["tmux", "new-session"],
        ],
    )
    def test_excludes_zenoh_daemon_self_and_non_ros_processes(self, cmdline):
        assert js.is_ros_software_cmdline(cmdline, Path("/ws")) is False

    def test_find_ros_software_pids_scans_proc(self, tmp_path):
        ws = tmp_path / "ws"
        ws.mkdir()
        proc = tmp_path / "proc"
        proc.mkdir()

        def _add_proc(pid: int, argv: list[str]) -> None:
            pdir = proc / str(pid)
            pdir.mkdir()
            (pdir / "cmdline").write_bytes(b"\x00".join(a.encode() for a in argv) + (b"\x00" if argv else b""))

        _add_proc(100, ["/bin/bash"])
        _add_proc(200, ["/env/lib/rmw_zenoh_cpp/rmw_zenohd"])
        _add_proc(300, ["/env/bin/python3", "/env/bin/ros2", "launch", "bitbots_bringup", "teamplayer.launch"])
        _add_proc(400, ["/env/lib/joy_linux/joy_linux_node", "--ros-args"])
        _add_proc(500, ["/usr/bin/python3", str(ws / "scripts" / "joystick_service.py")])
        _add_proc(600, [])  # zombie/kernel thread
        _add_proc(
            700,
            [
                "/env/bin/python3",
                str(ws / "install" / "bitbots_mujoco_sim" / "lib" / "bitbots_mujoco_sim" / "sim"),
                "--ros-args",
                "-r",
                "__node:=sim_interface",
            ],
        )
        _add_proc(
            800,
            ["/env/lib/bitbots_zenoh_domain_bridge/zenoh_domain_bridge", "/tmp/zenoh_domain_bridge.yaml", "--ros-args"],
        )
        (proc / "self").mkdir()  # non-numeric dir ignored

        assert js.find_ros_software_pids(ws, proc_root=proc, own_pid=300) == [400, 700, 800]
        assert js.find_ros_software_pids(ws, proc_root=proc, own_pid=999) == [300, 400, 700, 800]
        assert js.find_ros_software_pids(ws, proc_root=proc, own_pid=999, exclude_sim=True) == [300, 400]

    @pytest.mark.parametrize(
        "cmdline",
        [
            ["/env/bin/python3", "/env/bin/ros2", "launch", "bitbots_mujoco_sim", "simulator.launch"],
            ["/env/bin/python3", "/env/bin/ros2", "run", "bitbots_mujoco_sim", "sim"],
            ["/ws/install/bitbots_mujoco_sim/lib/bitbots_mujoco_sim/sim", "--ros-args", "-r", "__node:=sim_interface"],
            ["/env/bin/python3", "/env/bin/ros2", "launch", "bitbots_bringup", "mujoco_simulation.launch.py"],
            [
                "/ws/install/bitbots_zenoh_domain_bridge/lib/bitbots_zenoh_domain_bridge/zenoh_domain_bridge",
                "/tmp/zenoh_domain_bridge.yaml",
                "--ros-args",
            ],
        ],
    )
    def test_excludes_simulator_processes_only_in_sim_mode(self, cmdline):
        assert js.is_ros_software_cmdline(cmdline, Path("/ws"), exclude_sim=False) is True
        assert js.is_ros_software_cmdline(cmdline, Path("/ws"), exclude_sim=True) is False

    @pytest.mark.parametrize(
        "cmdline",
        [
            [
                "/env/bin/python3",
                "/env/bin/ros2",
                "launch",
                "bitbots_bringup",
                "joystick_standalone.launch",
                "sim:=true",
            ],
            ["/env/bin/python3", "/env/bin/ros2", "launch", "bitbots_bringup", "teamplayer.launch", "sim:=true"],
            ["/ws/install/bitbots_hcm/lib/bitbots_hcm/hcm", "--ros-args", "-p", "use_sim_time:=true"],
            ["/env/lib/joy_linux/joy_linux_node", "--ros-args", "-r", "__node:=joy_node"],
        ],
    )
    def test_still_matches_sim_robot_software_when_excluding_simulators(self, cmdline):
        assert js.is_ros_software_cmdline(cmdline, Path("/ws"), exclude_sim=True) is True


class TestSoftwareController:
    def test_start_launches_standalone_and_teleop_in_tmux(self, tmp_path, monkeypatch):
        calls: list[list[str]] = []

        def _fake_run(cmd, **_kwargs):
            calls.append(cmd)
            if cmd[1] == "list-sessions":
                return SimpleNamespace(returncode=1, stdout="", stderr="no server running on /tmp/tmux-1000/default")
            return SimpleNamespace(returncode=0, stdout="", stderr="")

        monkeypatch.setattr(subprocess, "run", _fake_run)
        monkeypatch.setattr(js, "find_ros_software_pids", lambda _ws, **_kw: [])

        controller = js.SoftwareController(
            workspace=tmp_path,
            pixi_bin="/usr/local/bin/pixi",
            pixi_env="robot",
            tmux_bin="/usr/bin/tmux",
            tmux_session="joystick",
            controller_type="xbox",
        )
        monkeypatch.setattr(os, "access", lambda _p, _m: True)
        monkeypatch.setattr(js.shutil, "which", lambda p: p)

        assert controller.start_joystick_software() is True
        tmux_cmds = [c for c in calls if c[1] != "list-sessions"]
        assert tmux_cmds[0][:5] == ["/usr/bin/tmux", "new-session", "-d", "-s", "joystick"]
        assert tmux_cmds[1][:4] == ["/usr/bin/tmux", "send-keys", "-t", "joystick:standalone"]
        assert "joystick_standalone.launch" in tmux_cmds[1][4]
        assert "sim:=true" not in tmux_cmds[1][4]
        assert "--environment robot" in tmux_cmds[1][4]
        assert tmux_cmds[2][:5] == ["/usr/bin/tmux", "new-window", "-d", "-t", "joystick"]
        assert tmux_cmds[3][:4] == ["/usr/bin/tmux", "send-keys", "-t", "joystick:teleop"]
        assert "robot_teleop.launch" in tmux_cmds[3][4]
        assert "type:=xbox" in tmux_cmds[3][4]

    def test_start_sim_mode_uses_sim_true_default_env_and_ignores_running_simulator(self, tmp_path, monkeypatch):
        calls: list[list[str]] = []
        exclude_sim_flags: list[bool] = []

        def _fake_run(cmd, **_kwargs):
            calls.append(cmd)
            if cmd[1] == "list-sessions":
                return SimpleNamespace(returncode=1, stdout="", stderr="no server running")
            return SimpleNamespace(returncode=0, stdout="", stderr="")

        def _fake_find_pids(_ws, exclude_sim: bool = False):
            exclude_sim_flags.append(exclude_sim)
            # Simulator PID 777 is running; only hidden when exclude_sim=True.
            return [] if exclude_sim else [777]

        monkeypatch.setattr(subprocess, "run", _fake_run)
        monkeypatch.setattr(js, "find_ros_software_pids", _fake_find_pids)
        monkeypatch.setattr(os, "access", lambda _p, _m: True)
        monkeypatch.setattr(js.shutil, "which", lambda p: p)

        controller = js.SoftwareController(
            workspace=tmp_path,
            pixi_bin="/usr/local/bin/pixi",
            tmux_bin="/usr/bin/tmux",
            sim=True,
        )
        assert controller.pixi_env == "default"
        assert controller.start_joystick_software() is True
        assert exclude_sim_flags == [True]

        tmux_cmds = [c for c in calls if c[1] != "list-sessions"]
        assert len(tmux_cmds) == 4  # Only standalone + teleop windows, never starts a simulator
        assert "joystick_standalone.launch sim:=true" in tmux_cmds[1][4]
        assert "--environment default" in tmux_cmds[1][4]
        assert "robot_teleop.launch" in tmux_cmds[3][4]
        assert "mujoco" not in tmux_cmds[1][4]
        assert "mujoco" not in tmux_cmds[3][4]

    def test_sim_mode_respects_explicit_pixi_env_override(self, tmp_path):
        controller = js.SoftwareController(workspace=tmp_path, pixi_env="robot", sim=True)
        assert controller.pixi_env == "robot"

    def test_start_skips_when_tmux_session_already_running(self, tmp_path, monkeypatch):
        def _fake_run(cmd, **_kwargs):
            if cmd[1] == "list-sessions":
                return SimpleNamespace(returncode=0, stdout="teamplayer\n", stderr="")
            raise AssertionError(f"Unexpected command {cmd}")

        monkeypatch.setattr(subprocess, "run", _fake_run)
        monkeypatch.setattr(js, "find_ros_software_pids", lambda _ws, **_kw: [])
        monkeypatch.setattr(js.shutil, "which", lambda p: p)

        controller = js.SoftwareController(workspace=tmp_path, pixi_bin="/bin/pixi", tmux_bin="/usr/bin/tmux")
        assert controller.start_joystick_software() is False

    def test_start_skips_when_ros_pids_already_running(self, tmp_path, monkeypatch):
        def _fake_run(cmd, **_kwargs):
            if cmd[1] == "list-sessions":
                return SimpleNamespace(returncode=1, stdout="", stderr="no server running")
            raise AssertionError(f"Unexpected command {cmd}")

        monkeypatch.setattr(subprocess, "run", _fake_run)
        monkeypatch.setattr(js, "find_ros_software_pids", lambda _ws, **_kw: [1234])
        monkeypatch.setattr(js.shutil, "which", lambda p: p)

        controller = js.SoftwareController(workspace=tmp_path, pixi_bin="/bin/pixi", tmux_bin="/usr/bin/tmux")
        assert controller.start_joystick_software() is False

    def test_start_cleans_up_partial_session_on_failure(self, tmp_path, monkeypatch):
        calls: list[list[str]] = []

        def _fake_run(cmd, **kwargs):
            calls.append(cmd)
            if cmd[1] == "list-sessions":
                return SimpleNamespace(returncode=1, stdout="", stderr="no server running")
            if cmd[1] == "new-window":
                raise subprocess.CalledProcessError(1, cmd, stderr="boom")
            return SimpleNamespace(returncode=0, stdout="", stderr="")

        monkeypatch.setattr(subprocess, "run", _fake_run)
        monkeypatch.setattr(js, "find_ros_software_pids", lambda _ws, **_kw: [])
        monkeypatch.setattr(js.shutil, "which", lambda p: p)

        controller = js.SoftwareController(workspace=tmp_path, pixi_bin="/bin/pixi", tmux_bin="/usr/bin/tmux")
        assert controller.start_joystick_software() is False
        assert any(c[1] == "kill-session" and "joystick" in c for c in calls)

    def test_stop_all_software_escalates_signals_and_kills_tmux(self, tmp_path, monkeypatch):
        clock = FakeClock(0.0)
        sent_signals: list[tuple[int, signal.Signals]] = []
        tmux_calls: list[list[str]] = []
        sessions_alive = {"teamplayer", "joystick", "unrelated"}
        # PID 101 exits after SIGINT, PID 102 exits after SIGTERM, PID 103 needs SIGKILL.
        alive_pids = {101, 102, 103}

        def _fake_run(cmd, **_kwargs):
            tmux_calls.append(cmd)
            subcmd = cmd[1]
            if subcmd == "list-sessions":
                return SimpleNamespace(returncode=0, stdout="\n".join(sorted(sessions_alive)) + "\n", stderr="")
            if subcmd == "list-panes":
                return SimpleNamespace(returncode=0, stdout="%1\n", stderr="")
            if subcmd == "kill-session":
                sessions_alive.discard(cmd[3])
                return SimpleNamespace(returncode=0, stdout="", stderr="")
            return SimpleNamespace(returncode=0, stdout="", stderr="")

        def _fake_kill(pid: int, sig: signal.Signals):
            sent_signals.append((pid, sig))
            if pid == 101 and sig == signal.SIGINT:
                alive_pids.discard(101)
            elif pid == 102 and sig == signal.SIGTERM:
                alive_pids.discard(102)
            elif pid == 103 and sig == signal.SIGKILL:
                alive_pids.discard(103)

        monkeypatch.setattr(subprocess, "run", _fake_run)
        monkeypatch.setattr(os, "kill", _fake_kill)
        monkeypatch.setattr(js, "find_ros_software_pids", lambda _ws, **_kw: sorted(alive_pids))
        monkeypatch.setattr(js.shutil, "which", lambda p: p)

        controller = js.SoftwareController(
            workspace=tmp_path,
            pixi_bin="/bin/pixi",
            tmux_bin="/usr/bin/tmux",
            graceful_timeout=1.0,
            term_timeout=1.0,
            clock=clock,
            sleep=clock.advance,
        )
        assert controller.stop_all_software() is True
        assert (101, signal.SIGINT) in sent_signals
        assert (102, signal.SIGTERM) in sent_signals
        assert (103, signal.SIGKILL) in sent_signals
        assert sessions_alive == {"unrelated"}

    def test_stop_sim_mode_preserves_simulator_pids(self, tmp_path, monkeypatch):
        clock = FakeClock(0.0)
        sent_signals: list[tuple[int, signal.Signals]] = []
        robot_pids = {201}
        sim_pids = {777}

        def _fake_run(cmd, **_kwargs):
            if cmd[1] == "list-sessions":
                return SimpleNamespace(returncode=1, stdout="", stderr="no server running")
            return SimpleNamespace(returncode=0, stdout="", stderr="")

        def _fake_find_pids(_ws, exclude_sim: bool = False):
            return sorted(robot_pids) if exclude_sim else sorted(robot_pids | sim_pids)

        def _fake_kill(pid: int, sig: signal.Signals):
            sent_signals.append((pid, sig))
            robot_pids.discard(pid)
            sim_pids.discard(pid)

        monkeypatch.setattr(subprocess, "run", _fake_run)
        monkeypatch.setattr(os, "kill", _fake_kill)
        monkeypatch.setattr(js, "find_ros_software_pids", _fake_find_pids)
        monkeypatch.setattr(js.shutil, "which", lambda p: p)

        controller = js.SoftwareController(
            workspace=tmp_path,
            pixi_bin="/bin/pixi",
            tmux_bin="/usr/bin/tmux",
            sim=True,
            graceful_timeout=1.0,
            term_timeout=1.0,
            clock=clock,
            sleep=clock.advance,
        )
        assert controller.stop_all_software() is True
        assert sent_signals == [(201, signal.SIGINT)]
        assert sim_pids == {777}


class TestJoystickServiceLoop:
    def test_reconnects_after_disconnect_without_spurious_trigger(self):
        clock = FakeClock(0.0)
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.0)
        controller = MagicMock()

        class ScriptedReader:
            device_spec = "auto"

            def __init__(self) -> None:
                self.connected = False
                self.connect_attempts = 0
                self.step_idx = 0
                self.rumbles: list[tuple[int, int, int]] = []

            def connect(self) -> bool:
                self.connect_attempts += 1
                if self.connect_attempts == 1:
                    return False  # Initially unavailable
                self.connected = True
                return True

            def close(self) -> None:
                self.connected = False

            def rumble(self, duration_ms: int, strong_magnitude: int, weak_magnitude: int) -> bool:
                self.rumbles.append((duration_ms, strong_magnitude, weak_magnitude))
                return True

            def read_events(self, _timeout: float):
                self.step_idx += 1
                if self.step_idx == 1:
                    # Press Select + Start + LB
                    return [
                        (1, 1, js.JS_EVENT_BUTTON, 6),
                        (2, 1, js.JS_EVENT_BUTTON, 7),
                        (3, 1, js.JS_EVENT_BUTTON, 4),
                        (4, 12345, js.JS_EVENT_AXIS, 0),  # Axis event ignored
                    ]
                if self.step_idx == 2:
                    # Disconnect mid-hold!
                    clock.advance(1.0)
                    raise js.JoystickDisconnectedError("unplugged")
                if self.step_idx == 3:
                    # Reconnected: no buttons pressed, plenty of time elapsed -> must NOT trigger!
                    clock.advance(5.0)
                    return []
                if self.step_idx == 4:
                    # Now press and hold Select + Start + LB cleanly
                    return [
                        (10, 1, js.JS_EVENT_BUTTON, 6),
                        (11, 1, js.JS_EVENT_BUTTON, 7),
                        (12, 1, js.JS_EVENT_BUTTON, 4),
                    ]
                if self.step_idx == 5:
                    clock.advance(2.1)
                    return []
                if self.step_idx == 6:
                    # Switch to Select + Start + RB (Stop)
                    return [
                        (20, 0, js.JS_EVENT_BUTTON, 4),
                        (21, 1, js.JS_EVENT_BUTTON, 5),
                    ]
                clock.advance(2.1)
                return []

        reader = ScriptedReader()
        service = js.JoystickService(
            reader=reader,  # type: ignore[arg-type]
            detector=detector,
            controller=controller,
            reconnect_interval=0.5,
            poll_interval=0.1,
            clock=clock,
            sleep=clock.advance,
        )

        # Step 1: initial connect fails
        service.step()
        assert not reader.connected
        # Step 2: connects, presses Start combo -> light hold-start rumble
        service.step()
        assert reader.connected
        controller.start_joystick_software.assert_not_called()
        assert reader.rumbles == [js.RUMBLE_HOLD_START]
        # Step 3: disconnects mid-hold
        service.step()
        assert not reader.connected
        assert detector.pressed_buttons == set()
        # Step 4: reconnects after long time -> must NOT spuriously trigger start or rumble
        service.step()
        controller.start_joystick_software.assert_not_called()
        assert reader.rumbles == [js.RUMBLE_HOLD_START]
        # Step 5: presses Start combo -> light hold-start rumble
        service.step()
        controller.start_joystick_software.assert_not_called()
        assert reader.rumbles == [js.RUMBLE_HOLD_START, js.RUMBLE_HOLD_START]
        # Step 6: hold completes -> strong trigger rumble & triggers start
        service.step()
        controller.start_joystick_software.assert_called_once()
        assert reader.rumbles == [js.RUMBLE_HOLD_START, js.RUMBLE_HOLD_START, js.RUMBLE_TRIGGERED]
        # Step 7: switch to Stop combo -> light hold-start rumble
        service.step()
        controller.stop_all_software.assert_not_called()
        assert reader.rumbles == [
            js.RUMBLE_HOLD_START,
            js.RUMBLE_HOLD_START,
            js.RUMBLE_TRIGGERED,
            js.RUMBLE_HOLD_START,
        ]
        # Step 8: hold completes -> strong trigger rumble & triggers stop
        service.step()
        controller.stop_all_software.assert_called_once()
        assert reader.rumbles == [
            js.RUMBLE_HOLD_START,
            js.RUMBLE_HOLD_START,
            js.RUMBLE_TRIGGERED,
            js.RUMBLE_HOLD_START,
            js.RUMBLE_TRIGGERED,
        ]

    def test_action_exception_does_not_crash_service(self):
        clock = FakeClock(0.0)
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=1.0)
        controller = MagicMock()
        controller.start_joystick_software.side_effect = RuntimeError("unexpected failure")

        reader = MagicMock()
        reader.device_spec = "auto"
        reader.connected = True
        reader.read_events.side_effect = [
            [(1, 1, js.JS_EVENT_BUTTON, 6), (2, 1, js.JS_EVENT_BUTTON, 7), (3, 1, js.JS_EVENT_BUTTON, 4)],
            [],
        ]

        service = js.JoystickService(
            reader=reader,
            detector=detector,
            controller=controller,
            clock=clock,
            sleep=clock.advance,
        )
        service.step()
        clock.advance(1.5)
        service.step()  # Should log exception and return normally, not raise.
        controller.start_joystick_software.assert_called_once()

    def test_release_and_repress_in_single_batch_resets_hold_and_rearms(self):
        clock = FakeClock(0.0)
        detector = js.ComboDetector(js.ButtonMapping(), hold_seconds=2.0)
        controller = MagicMock()
        rumbles: list[tuple[int, int, int]] = []

        reader = MagicMock()
        reader.device_spec = "auto"
        reader.connected = True
        reader.rumble.side_effect = lambda d, s, w: rumbles.append((d, s, w)) or True
        reader.read_events.side_effect = [
            # Step 1 (t=0.0): press Select + Start + LB
            [(1, 1, js.JS_EVENT_BUTTON, 6), (2, 1, js.JS_EVENT_BUTTON, 7), (3, 1, js.JS_EVENT_BUTTON, 4)],
            # Step 2 (t=2.05): release and repress LB within one read batch
            [(10, 0, js.JS_EVENT_BUTTON, 4), (11, 1, js.JS_EVENT_BUTTON, 4)],
            # Step 3 (t=3.9): still holding, not yet 2.0s since repress at 2.05
            [],
            # Step 4 (t=4.1): 2.05s since repress -> triggers first start
            [],
            # Step 5 (t=5.0): release and repress LB in one batch after trigger -> rearms
            [(20, 0, js.JS_EVENT_BUTTON, 4), (21, 1, js.JS_EVENT_BUTTON, 4)],
            # Step 6 (t=7.1): 2.1s since rearm -> triggers second start
            [],
        ]

        service = js.JoystickService(
            reader=reader,
            detector=detector,
            controller=controller,
            clock=clock,
            sleep=clock.advance,
        )

        # Step 1: start holding at t=0.0
        service.step()
        assert controller.start_joystick_software.call_count == 0
        assert rumbles == [js.RUMBLE_HOLD_START]

        # Step 2: release+repress in one batch at t=2.05 must NOT trigger; restarts hold
        clock.advance(2.05)
        service.step()
        assert controller.start_joystick_software.call_count == 0
        assert rumbles == [js.RUMBLE_HOLD_START, js.RUMBLE_HOLD_START]

        # Step 3: t=3.9 (< 4.05) still does not trigger
        clock.now = 3.9
        service.step()
        assert controller.start_joystick_software.call_count == 0

        # Step 4: t=4.1 (>= 4.05) triggers start
        clock.now = 4.1
        service.step()
        assert controller.start_joystick_software.call_count == 1
        assert rumbles == [js.RUMBLE_HOLD_START, js.RUMBLE_HOLD_START, js.RUMBLE_TRIGGERED]

        # Step 5: release+repress in one batch at t=5.0 rearms and starts a fresh hold
        clock.now = 5.0
        service.step()
        assert controller.start_joystick_software.call_count == 1
        assert rumbles == [js.RUMBLE_HOLD_START, js.RUMBLE_HOLD_START, js.RUMBLE_TRIGGERED, js.RUMBLE_HOLD_START]

        # Step 6: t=7.1 (>= 7.0) triggers start a second time
        clock.now = 7.1
        service.step()
        assert controller.start_joystick_software.call_count == 2
        assert rumbles == [
            js.RUMBLE_HOLD_START,
            js.RUMBLE_HOLD_START,
            js.RUMBLE_TRIGGERED,
            js.RUMBLE_HOLD_START,
            js.RUMBLE_TRIGGERED,
        ]


class TestCliValidation:
    def test_rejects_duplicate_buttons(self, tmp_path):
        (tmp_path / "pixi.toml").write_text("")
        rc = js.main(["--workspace", str(tmp_path), "--btn-lb", "6", "--btn-select", "6"])
        assert rc == 2

    def test_rejects_missing_pixi_toml(self, tmp_path):
        rc = js.main(["--workspace", str(tmp_path)])
        assert rc == 2

    def test_rejects_non_positive_hold_seconds(self, tmp_path):
        (tmp_path / "pixi.toml").write_text("")
        rc = js.main(["--workspace", str(tmp_path), "--hold-seconds", "0"])
        assert rc == 2

    def test_rejects_negative_expected_buttons(self, tmp_path):
        (tmp_path / "pixi.toml").write_text("")
        rc = js.main(["--workspace", str(tmp_path), "--expected-buttons", "-1"])
        assert rc == 2

    def test_rejects_button_index_exceeding_expected_buttons(self, tmp_path):
        (tmp_path / "pixi.toml").write_text("")
        rc = js.main(["--workspace", str(tmp_path), "--expected-buttons", "7"])
        assert rc == 2

    def test_parse_args_sim_flag(self):
        default_args = js.parse_args([])
        assert default_args.sim is False
        assert default_args.pixi_env is None

        sim_args = js.parse_args(["--sim"])
        assert sim_args.sim is True
        assert sim_args.pixi_env is None
