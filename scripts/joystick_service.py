#!/usr/bin/env python3
"""Standalone Linux joystick service to start/stop Bit-Bots robot software.

Designed to run as a systemd service with zero third-party Python dependencies.
Reads directly from the Linux joydev interface (/dev/input/js*) so it can run
with the system Python interpreter and coexist with ROS 2's ``joy_linux_node``.

Default button combinations (Xbox layout, matching ``bitbots_teleop``):
  - Hold Select + Start + LB: start ``joystick_standalone.launch`` and
    ``robot_teleop.launch`` in a detached ``tmux`` session (skipped if software
    is already running).
  - Hold Select + Start + RB: stop managed ``tmux`` sessions and running ROS 2
    software processes (leaving ``rmw_zenohd`` untouched).
"""

from __future__ import annotations

import argparse
import errno
import fcntl
import glob
import logging
import os
import re
import select
import shlex
import shutil
import signal
import struct
import subprocess
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

LOGGER = logging.getLogger("joystick_service")

# Linux <linux/joystick.h> struct js_event: uint32 time, int16 value, uint8 type, uint8 number
JS_EVENT_FORMAT = "<IhBB"
JS_EVENT_SIZE = struct.calcsize(JS_EVENT_FORMAT)
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

# Linux <linux/joystick.h> JSIOCGBUTTONS = _IOR('j', 0x12, __u8)
JSIOCGBUTTONS = (2 << 30) | (1 << 16) | (ord("j") << 8) | 0x12

# Linux <linux/input.h> force-feedback (evdev rumble) constants & structs (64-bit Linux ABI)
EV_FF = 0x15
FF_RUMBLE = 0x50
FF_EFFECT_FORMAT = "<HhHHHHH2xHH28x"
FF_EFFECT_SIZE = struct.calcsize(FF_EFFECT_FORMAT)
INPUT_EVENT_FORMAT = "llHHi"
EVIOCSFF = (1 << 30) | (FF_EFFECT_SIZE << 16) | (ord("E") << 8) | 0x80
EVIOCGBIT_FF_LEN = 16
EVIOCGBIT_FF = (2 << 30) | (EVIOCGBIT_FF_LEN << 16) | (ord("E") << 8) | (0x20 + EV_FF)

# Rumble feedback presets: (duration_ms, strong_magnitude, weak_magnitude)
RUMBLE_HOLD_START = (200, 0x6000, 0xA000)
RUMBLE_TRIGGERED = (400, 0xC000, 0xFFFF)

# Default Linux joydev button indices for Xbox-style controllers
# (matching bitbots_teleop/config/controller.yaml)
DEFAULT_BTN_LB = 4
DEFAULT_BTN_RB = 5
DEFAULT_BTN_SELECT = 6
DEFAULT_BTN_START = 7
DEFAULT_EXPECTED_BUTTONS = 11

DEFAULT_HOLD_SECONDS = 3.0
DEFAULT_RECONNECT_INTERVAL = 1.0
DEFAULT_POLL_INTERVAL = 0.1
DEFAULT_STAT_CHECK_INTERVAL = 1.0
DEFAULT_GRACEFUL_STOP_TIMEOUT = 5.0
DEFAULT_TERM_STOP_TIMEOUT = 3.0
DEFAULT_TMUX_SESSION = "joystick"
DEFAULT_STOP_TMUX_SESSIONS = ("teamplayer", "joystick")
DEFAULT_PIXI_ENV = "robot"
DEFAULT_SIM_PIXI_ENV = "default"

_DISCONNECT_ERRNOS = frozenset({errno.ENODEV, errno.EIO, errno.EBADF, errno.ENXIO, errno.ENOENT})
_JS_INDEX_RE = re.compile(r"js(\d+)$")


class Action(Enum):
    """Actions triggered by sustained controller button combinations."""

    START_JOYSTICK = "start_joystick"
    STOP_ALL = "stop_all"


class JoystickDisconnectedError(Exception):
    """Raised when the active joystick device disconnects or disappears."""


@dataclass(frozen=True)
class ButtonMapping:
    """Button indices for the start and stop combinations."""

    select: int = DEFAULT_BTN_SELECT
    start: int = DEFAULT_BTN_START
    lb: int = DEFAULT_BTN_LB
    rb: int = DEFAULT_BTN_RB

    def __post_init__(self) -> None:
        values = (self.select, self.start, self.lb, self.rb)
        if any(btn < 0 for btn in values):
            raise ValueError(f"Button indices must be non-negative, got {self}")
        if len(set(values)) != len(values):
            raise ValueError(f"Button indices must be distinct, got {self}")


def parse_js_event(raw: bytes) -> tuple[int, int, int, int]:
    """Unpack a single Linux ``struct js_event`` record.

    Returns ``(time_ms, value, event_type, number)``.
    """
    if len(raw) != JS_EVENT_SIZE:
        raise ValueError(f"Expected {JS_EVENT_SIZE} bytes for js_event, got {len(raw)}")
    return struct.unpack(JS_EVENT_FORMAT, raw)


def get_joystick_button_count(fd: int) -> int:
    """Query the total number of buttons on an open ``joydev`` fd via ``JSIOCGBUTTONS``."""
    buf = bytearray(1)
    fcntl.ioctl(fd, JSIOCGBUTTONS, buf)
    return buf[0]


def find_event_device_for_js(
    js_device_path: str,
    sys_input_root: Path = Path("/sys/class/input"),
    dev_input_root: Path = Path("/dev/input"),
) -> str | None:
    """Resolve the companion ``/dev/input/event*`` device for a ``/dev/input/js*`` node via sysfs."""
    real_js = os.path.realpath(js_device_path)
    js_name = os.path.basename(real_js)
    device_dir = sys_input_root / js_name / "device"
    try:
        entries = sorted(entry.name for entry in device_dir.iterdir() if entry.name.startswith("event"))
    except OSError:
        return None
    for event_name in entries:
        event_path = dev_input_root / event_name
        if event_path.exists():
            return str(event_path)
    return None


def pack_rumble_effect(effect_id: int, duration_ms: int, strong_magnitude: int, weak_magnitude: int) -> bytearray:
    """Pack a Linux ``struct ff_effect`` for ``FF_RUMBLE``."""
    if not (0 <= duration_ms <= 0xFFFF):
        raise ValueError(f"duration_ms out of uint16 range: {duration_ms}")
    if not (0 <= strong_magnitude <= 0xFFFF and 0 <= weak_magnitude <= 0xFFFF):
        raise ValueError(f"rumble magnitudes out of uint16 range: ({strong_magnitude}, {weak_magnitude})")
    return bytearray(
        struct.pack(
            FF_EFFECT_FORMAT,
            FF_RUMBLE,
            effect_id,
            0,  # direction
            0,  # trigger.button
            0,  # trigger.interval
            duration_ms,
            0,  # replay.delay
            strong_magnitude,
            weak_magnitude,
        )
    )


class RumbleDevice:
    """Optional Linux ``evdev`` force-feedback handle for rumble confirmation pulses."""

    def __init__(self) -> None:
        self._fd: int | None = None
        self._event_path: str | None = None
        self._effect_id: int = -1

    @property
    def available(self) -> bool:
        return self._fd is not None

    def open_for_js(self, js_device_path: str) -> bool:
        """Open the companion ``evdev`` node for ``js_device_path`` if rumble is supported."""
        self.close()
        event_path = find_event_device_for_js(js_device_path)
        if event_path is None:
            LOGGER.warning("Rumble unavailable: could not find companion evdev device for %s", js_device_path)
            return False

        try:
            fd = os.open(event_path, os.O_RDWR | os.O_NONBLOCK)
        except OSError as exc:
            LOGGER.warning("Rumble unavailable: could not open %s for writing (%s)", event_path, exc)
            return False

        try:
            ff_bits = bytearray(EVIOCGBIT_FF_LEN)
            fcntl.ioctl(fd, EVIOCGBIT_FF, ff_bits)
            if not (ff_bits[FF_RUMBLE // 8] & (1 << (FF_RUMBLE % 8))):
                os.close(fd)
                LOGGER.warning("Rumble unavailable: %s does not report FF_RUMBLE support", event_path)
                return False
        except OSError as exc:
            try:
                os.close(fd)
            except OSError:
                pass
            LOGGER.warning("Rumble unavailable: failed to query FF capabilities on %s (%s)", event_path, exc)
            return False

        self._fd = fd
        self._event_path = event_path
        self._effect_id = -1
        LOGGER.info("Rumble feedback enabled via %s", event_path)
        return True

    def play(self, duration_ms: int, strong_magnitude: int, weak_magnitude: int) -> bool:
        """Upload/update the rumble effect and trigger playback."""
        if self._fd is None:
            return False

        effect_buf = pack_rumble_effect(self._effect_id, duration_ms, strong_magnitude, weak_magnitude)
        try:
            fcntl.ioctl(self._fd, EVIOCSFF, effect_buf)
            self._effect_id = struct.unpack_from("<h", effect_buf, 2)[0]
            play_event = struct.pack(INPUT_EVENT_FORMAT, 0, 0, EV_FF, self._effect_id, 1)
            os.write(self._fd, play_event)
        except OSError as exc:
            LOGGER.warning("Rumble playback failed on %s (%s); disabling until reconnect", self._event_path, exc)
            self.close()
            return False
        return True

    def close(self) -> None:
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
        self._fd = None
        self._event_path = None
        self._effect_id = -1


def find_joystick_candidates(device_spec: str, js_glob: str = "/dev/input/js*") -> list[str]:
    """Return candidate joystick paths in preference order for ``'auto'`` or an explicit path."""
    if device_spec == "auto":
        candidates = glob.glob(js_glob)

        def _sort_key(path: str) -> tuple[int, str]:
            match = _JS_INDEX_RE.search(os.path.basename(path))
            return (int(match.group(1)) if match else sys.maxsize, path)

        candidates.sort(key=_sort_key)
        return candidates

    return [device_spec] if os.path.exists(device_spec) else []


class ComboDetector:
    """Detects sustained button holds for start/stop combos without repeat triggers."""

    def __init__(self, buttons: ButtonMapping, hold_seconds: float) -> None:
        if hold_seconds <= 0.0:
            raise ValueError(f"hold_seconds must be positive, got {hold_seconds}")
        self.buttons = buttons
        self.hold_seconds = hold_seconds
        self.pressed_buttons: set[int] = set()
        self._pending_action: Action | None = None
        self._hold_start: float | None = None
        self._triggered: bool = False
        self._hold_generation: int = 0

    @property
    def pending_action(self) -> Action | None:
        return self._pending_action

    @property
    def hold_generation(self) -> int:
        return self._hold_generation

    def _clear_hold(self, log_cancel: bool) -> None:
        if log_cancel and self._pending_action is not None and not self._triggered:
            LOGGER.info("Cancelled %s hold before %.1fs elapsed", self._pending_action.value, self.hold_seconds)
        self._pending_action = None
        self._hold_start = None
        self._triggered = False

    def reset(self) -> None:
        """Clear all tracked button and hold state (e.g. on controller disconnect)."""
        self.pressed_buttons.clear()
        self._clear_hold(log_cancel=False)

    def active_combo(self) -> Action | None:
        """Return the currently held combo, or ``None`` if inactive or ambiguous."""
        b = self.buttons
        if b.select not in self.pressed_buttons or b.start not in self.pressed_buttons:
            return None

        lb_pressed = b.lb in self.pressed_buttons
        rb_pressed = b.rb in self.pressed_buttons
        if lb_pressed and not rb_pressed:
            return Action.START_JOYSTICK
        if rb_pressed and not lb_pressed:
            return Action.STOP_ALL
        return None

    def update_button(self, button: int, pressed: bool) -> None:
        """Update the pressed state of a single button index.

        Immediately resets any active or already-triggered hold if the
        transition leaves the tracked combo, so a release-and-repress within a
        single read batch cannot preserve a stale hold timer or skip rearming.
        """
        if pressed:
            self.pressed_buttons.add(button)
        else:
            self.pressed_buttons.discard(button)

        if self._pending_action is not None and self.active_combo() != self._pending_action:
            self._clear_hold(log_cancel=True)

    def evaluate(self, now: float) -> Action | None:
        """Advance hold tracking for ``now`` and return an ``Action`` once ready."""
        combo = self.active_combo()

        if combo is None:
            self._clear_hold(log_cancel=True)
            return None

        if combo != self._pending_action:
            self._pending_action = combo
            self._hold_start = now
            self._triggered = False
            self._hold_generation += 1
            LOGGER.info("Detected %s combo; hold for %.1fs to trigger", combo.value, self.hold_seconds)
            return None

        if self._triggered:
            return None

        assert self._hold_start is not None
        if now - self._hold_start >= self.hold_seconds:
            self._triggered = True
            return combo

        return None

    def time_until_trigger(self, now: float) -> float | None:
        """Return seconds remaining until the active hold fires, or ``None``."""
        if self._pending_action is None or self._triggered or self._hold_start is None:
            return None
        return max(0.0, self.hold_seconds - (now - self._hold_start))


class JoystickReader:
    """Non-blocking Linux ``/dev/input/js*`` reader with disconnect detection."""

    def __init__(
        self,
        device_spec: str = "auto",
        expected_buttons: int | None = DEFAULT_EXPECTED_BUTTONS,
        enable_rumble: bool = True,
        stat_check_interval: float = DEFAULT_STAT_CHECK_INTERVAL,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if expected_buttons is not None and expected_buttons <= 0:
            raise ValueError(f"expected_buttons must be positive or None, got {expected_buttons}")
        self.device_spec = device_spec
        self.expected_buttons = expected_buttons
        self.enable_rumble = enable_rumble
        self.stat_check_interval = stat_check_interval
        self._clock = clock
        self._fd: int | None = None
        self._device_path: str | None = None
        self._device_identity: tuple[int, int] | None = None
        self._poller: select.poll | None = None
        self._buffer = bytearray()
        self._last_stat_check: float = 0.0
        self._last_error_state: str | None = None
        self._rumble = RumbleDevice()

    @property
    def connected(self) -> bool:
        return self._fd is not None

    @property
    def device_path(self) -> str | None:
        return self._device_path

    def rumble(self, duration_ms: int, strong_magnitude: int, weak_magnitude: int) -> bool:
        """Play a rumble pulse on the connected controller if supported."""
        if not self.enable_rumble:
            return False
        return self._rumble.play(duration_ms, strong_magnitude, weak_magnitude)

    def connect(self) -> bool:
        """Attempt to open the configured joystick device. Returns True on success."""
        if self._fd is not None:
            return True

        candidates = find_joystick_candidates(self.device_spec)
        if not candidates:
            if self._last_error_state != "missing":
                LOGGER.info("Waiting for joystick device (%s)...", self.device_spec)
                self._last_error_state = "missing"
            return False

        last_exc: tuple[str, OSError] | None = None
        last_wrong_buttons: tuple[str, int] | None = None
        for resolved in candidates:
            try:
                fd = os.open(resolved, os.O_RDONLY | os.O_NONBLOCK)
            except OSError as exc:
                last_exc = (resolved, exc)
                continue

            try:
                st = os.fstat(fd)
                button_count: int | None = None
                if self.expected_buttons is not None:
                    button_count = get_joystick_button_count(fd)
                    if button_count != self.expected_buttons:
                        os.close(fd)
                        last_wrong_buttons = (resolved, button_count)
                        continue
            except OSError as exc:
                try:
                    os.close(fd)
                except OSError:
                    pass
                last_exc = (resolved, exc)
                continue

            poller = select.poll()
            poller.register(fd, select.POLLIN | select.POLLERR | select.POLLHUP | select.POLLNVAL)

            self._fd = fd
            self._device_path = resolved
            self._device_identity = (st.st_rdev, st.st_ino)
            self._poller = poller
            self._buffer.clear()
            self._last_stat_check = self._clock()
            self._last_error_state = None
            if button_count is not None:
                LOGGER.info("Connected to joystick device %s (%d buttons)", resolved, button_count)
            else:
                LOGGER.info("Connected to joystick device %s", resolved)
            if self.enable_rumble:
                self._rumble.open_for_js(resolved)
            return True

        if last_wrong_buttons is not None:
            wrong_path, actual_buttons = last_wrong_buttons
            state_key = f"wrong_buttons:{wrong_path}:{actual_buttons}"
            if self._last_error_state != state_key:
                LOGGER.error(
                    "Joystick device %s reports %d buttons, expected %d (controller may be in the wrong mode — "
                    "hold the Mode button to switch); ignoring device",
                    wrong_path,
                    actual_buttons,
                    self.expected_buttons,
                )
                self._last_error_state = state_key
            return False

        assert last_exc is not None
        failed_path, last_err = last_exc
        if last_err.errno in (errno.ENOENT, errno.ENODEV):
            if self._last_error_state != "missing":
                LOGGER.info("Waiting for joystick device (%s)...", failed_path)
                self._last_error_state = "missing"
        elif last_err.errno == errno.EACCES:
            state_key = f"eacces:{failed_path}"
            if self._last_error_state != state_key:
                LOGGER.error(
                    "Permission denied opening joystick device %s (ensure service user is in the 'input' group)",
                    failed_path,
                )
                self._last_error_state = state_key
        else:
            state_key = f"err:{last_err.errno}:{failed_path}"
            if self._last_error_state != state_key:
                LOGGER.warning("Could not open joystick device %s: %s", failed_path, last_err)
                self._last_error_state = state_key
        return False

    def close(self) -> None:
        """Close the currently open device file descriptor if any."""
        self._rumble.close()
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
        self._fd = None
        self._device_path = None
        self._device_identity = None
        self._poller = None
        self._buffer.clear()

    def _check_device_still_valid(self) -> None:
        if self._device_path is None or self._device_identity is None:
            return
        now = self._clock()
        if now - self._last_stat_check < self.stat_check_interval:
            return
        self._last_stat_check = now
        try:
            st = os.stat(self._device_path)
        except OSError as exc:
            raise JoystickDisconnectedError(f"Device node {self._device_path} disappeared: {exc}") from exc
        if (st.st_rdev, st.st_ino) != self._device_identity:
            raise JoystickDisconnectedError(f"Device node {self._device_path} was replaced")

    def read_events(self, timeout_s: float) -> list[tuple[int, int, int, int]]:
        """Wait up to ``timeout_s`` seconds and drain all pending ``js_event`` records.

        Raises ``JoystickDisconnectedError`` if the controller disconnects.
        """
        if self._fd is None or self._poller is None:
            raise JoystickDisconnectedError("Joystick device is not connected")

        timeout_ms = max(0, int(timeout_s * 1000))
        try:
            ready = self._poller.poll(timeout_ms)
        except InterruptedError:
            return []

        if not ready:
            self._check_device_still_valid()
            return []

        events: list[tuple[int, int, int, int]] = []
        for _, mask in ready:
            if mask & (select.POLLERR | select.POLLHUP | select.POLLNVAL):
                raise JoystickDisconnectedError(f"Poll indicated disconnect on {self._device_path} (mask={mask})")

            if mask & select.POLLIN:
                while True:
                    try:
                        chunk = os.read(self._fd, JS_EVENT_SIZE * 64)
                    except BlockingIOError:
                        break
                    except OSError as exc:
                        if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                            break
                        if exc.errno in _DISCONNECT_ERRNOS:
                            raise JoystickDisconnectedError(f"Read failed on {self._device_path}: {exc}") from exc
                        raise JoystickDisconnectedError(f"Unexpected read error on {self._device_path}: {exc}") from exc

                    if not chunk:
                        raise JoystickDisconnectedError(f"EOF while reading {self._device_path}")

                    self._buffer.extend(chunk)
                    while len(self._buffer) >= JS_EVENT_SIZE:
                        raw = bytes(self._buffer[:JS_EVENT_SIZE])
                        del self._buffer[:JS_EVENT_SIZE]
                        events.append(parse_js_event(raw))

        return events


def is_simulator_cmdline(cmdline: list[str]) -> bool:
    """Return True if a process ``cmdline`` belongs to a simulator or its domain bridge."""
    for arg in cmdline:
        if (
            "bitbots_mujoco_sim" in arg
            or "mujoco_simulation" in arg
            or "domain_bridge" in arg
            or "__node:=sim_interface" in arg
        ):
            return True
    return False


def is_ros_software_cmdline(cmdline: list[str], workspace: Path, exclude_sim: bool = False) -> bool:
    """Return True if a process ``cmdline`` belongs to running ROS 2 robot software.

    Explicitly excludes ``rmw_zenohd``, the ROS 2 CLI daemon (``_ros2_daemon``),
    and this monitor script itself. When ``exclude_sim`` is True, running
    simulator processes (such as ``bitbots_mujoco_sim`` and ``zenoh_domain_bridge``)
    are also excluded.
    """
    if not cmdline:
        return False

    # Never stop Zenoh router, the ROS 2 CLI daemon, or this service script.
    for arg in cmdline:
        base = os.path.basename(arg)
        if base == "rmw_zenohd" or arg == "rmw_zenoh_cpp" or "rmw_zenohd" in arg:
            return False
        if "_ros2_daemon" in arg or base == "joystick_service.py":
            return False

    if exclude_sim and is_simulator_cmdline(cmdline):
        return False

    # Match any ROS 2 node started with --ros-args.
    if "--ros-args" in cmdline:
        return True

    # Match ros2 launch / ros2 run / ros2 bag commands (invoked directly or via python).
    for idx in (0, 1):
        if idx < len(cmdline) and os.path.basename(cmdline[idx]) == "ros2":
            if idx + 1 < len(cmdline) and cmdline[idx + 1] in {"launch", "run", "bag"}:
                return True

    # Match executables or scripts invoked directly from this workspace's install tree.
    install_prefix = str(workspace.resolve() / "install") + os.sep
    for idx in (0, 1):
        if idx < len(cmdline) and cmdline[idx].startswith(install_prefix):
            return True

    return False


def find_ros_software_pids(
    workspace: Path,
    proc_root: Path = Path("/proc"),
    own_pid: int | None = None,
    exclude_sim: bool = False,
) -> list[int]:
    """Scan ``/proc`` and return PIDs of running ROS 2 software processes."""
    self_pid = os.getpid() if own_pid is None else own_pid
    pids: list[int] = []

    try:
        entries = list(proc_root.iterdir())
    except OSError as exc:
        LOGGER.error("Failed to inspect %s for running ROS processes: %s", proc_root, exc)
        return []

    for entry in entries:
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == self_pid:
            continue
        try:
            raw_cmdline = (entry / "cmdline").read_bytes()
        except OSError:
            continue
        if not raw_cmdline:
            continue
        cmdline = [part.decode("utf-8", errors="replace") for part in raw_cmdline.split(b"\x00") if part]
        if is_ros_software_cmdline(cmdline, workspace, exclude_sim=exclude_sim):
            pids.append(pid)

    pids.sort()
    return pids


def resolve_pixi_binary(explicit_path: str | None = None) -> str | None:
    """Locate the ``pixi`` executable, checking common systemd-omitted user locations."""
    if explicit_path:
        resolved = shutil.which(explicit_path)
        return resolved if resolved is not None else (explicit_path if os.access(explicit_path, os.X_OK) else None)

    found = shutil.which("pixi")
    if found:
        return found

    for candidate in (Path.home() / ".pixi" / "bin" / "pixi", Path("/usr/local/bin/pixi")):
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)

    return None


def list_tmux_sessions(tmux_bin: str) -> list[str]:
    """Return names of currently active tmux sessions, or ``[]`` if no server is running."""
    result = subprocess.run(
        [tmux_bin, "list-sessions", "-F", "#{session_name}"],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        stderr = result.stderr.strip().lower()
        if "no server running" in stderr or "no such file or directory" in stderr or "error connecting to" in stderr:
            return []
        LOGGER.warning("tmux list-sessions failed (rc=%d): %s", result.returncode, result.stderr.strip())
        return []
    return [line.strip() for line in result.stdout.splitlines() if line.strip()]


class SoftwareController:
    """Starts joystick teleop software in tmux and stops all ROS software."""

    def __init__(
        self,
        workspace: Path,
        pixi_bin: str | None = None,
        pixi_env: str | None = None,
        tmux_bin: str | None = None,
        tmux_session: str = DEFAULT_TMUX_SESSION,
        stop_tmux_sessions: tuple[str, ...] = DEFAULT_STOP_TMUX_SESSIONS,
        controller_type: str | None = None,
        sim: bool = False,
        graceful_timeout: float = DEFAULT_GRACEFUL_STOP_TIMEOUT,
        term_timeout: float = DEFAULT_TERM_STOP_TIMEOUT,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.workspace = workspace.resolve()
        self.pixi_bin = pixi_bin
        self.sim = sim
        self.pixi_env = pixi_env if pixi_env is not None else (DEFAULT_SIM_PIXI_ENV if sim else DEFAULT_PIXI_ENV)
        self.tmux_bin = tmux_bin
        self.tmux_session = tmux_session
        # Always include the configured joystick tmux session in the managed set.
        managed = list(stop_tmux_sessions)
        if tmux_session not in managed:
            managed.append(tmux_session)
        self.managed_tmux_sessions = tuple(managed)
        self.controller_type = controller_type
        self.graceful_timeout = graceful_timeout
        self.term_timeout = term_timeout
        self._clock = clock
        self._sleep = sleep

    def _get_tmux(self) -> str | None:
        if self.tmux_bin:
            return shutil.which(self.tmux_bin) or (self.tmux_bin if os.access(self.tmux_bin, os.X_OK) else None)
        return shutil.which("tmux")

    def _get_pixi(self) -> str | None:
        return resolve_pixi_binary(self.pixi_bin)

    def find_running_software(self) -> tuple[list[str], list[int]]:
        """Return ``(running_managed_tmux_sessions, running_ros_pids)``."""
        tmux = self._get_tmux()
        running_sessions: list[str] = []
        if tmux is not None:
            active_sessions = set(list_tmux_sessions(tmux))
            running_sessions = [name for name in self.managed_tmux_sessions if name in active_sessions]

        ros_pids = find_ros_software_pids(self.workspace, exclude_sim=self.sim)
        return running_sessions, ros_pids

    def _build_launch_command(self, pixi: str, package: str, launch_file: str, extra_args: list[str]) -> str:
        parts = [
            pixi,
            "run",
            "--environment",
            self.pixi_env,
            "ros2",
            "launch",
            package,
            launch_file,
            *extra_args,
        ]
        quoted_cmd = " ".join(shlex.quote(part) for part in parts)
        return f"cd {shlex.quote(str(self.workspace))} && {quoted_cmd}"

    def start_joystick_software(self) -> bool:
        """Start ``joystick_standalone.launch`` and ``robot_teleop.launch`` in tmux.

        Skips launching if any managed tmux session or ROS 2 software process is
        already running.
        """
        running_sessions, ros_pids = self.find_running_software()
        if running_sessions or ros_pids:
            LOGGER.warning(
                "Skipping joystick software start because software is already running "
                "(tmux sessions: %s, ROS PIDs: %s). Hold Stop combo first.",
                running_sessions,
                ros_pids,
            )
            return False

        tmux = self._get_tmux()
        if tmux is None:
            LOGGER.error("Cannot start joystick software: 'tmux' executable not found")
            return False

        pixi = self._get_pixi()
        if pixi is None:
            LOGGER.error("Cannot start joystick software: 'pixi' executable not found")
            return False

        if not self.workspace.is_dir():
            LOGGER.error("Cannot start joystick software: workspace directory does not exist: %s", self.workspace)
            return False

        standalone_args = ["sim:=true"] if self.sim else []
        standalone_cmd = self._build_launch_command(
            pixi, "bitbots_bringup", "joystick_standalone.launch", standalone_args
        )
        teleop_args = [f"type:={self.controller_type}"] if self.controller_type else []
        teleop_cmd = self._build_launch_command(pixi, "bitbots_teleop", "robot_teleop.launch", teleop_args)

        LOGGER.info("Starting joystick software in tmux session '%s'", self.tmux_session)
        session_created = False
        try:
            subprocess.run(
                [tmux, "new-session", "-d", "-s", self.tmux_session, "-n", "standalone", "-c", str(self.workspace)],
                check=True,
                capture_output=True,
                text=True,
            )
            session_created = True
            subprocess.run(
                [tmux, "send-keys", "-t", f"{self.tmux_session}:standalone", standalone_cmd, "Enter"],
                check=True,
                capture_output=True,
                text=True,
            )
            subprocess.run(
                [tmux, "new-window", "-d", "-t", self.tmux_session, "-n", "teleop", "-c", str(self.workspace)],
                check=True,
                capture_output=True,
                text=True,
            )
            subprocess.run(
                [tmux, "send-keys", "-t", f"{self.tmux_session}:teleop", teleop_cmd, "Enter"],
                check=True,
                capture_output=True,
                text=True,
            )
        except subprocess.CalledProcessError as exc:
            LOGGER.error(
                "Failed to launch joystick software in tmux session '%s' (rc=%d): %s",
                self.tmux_session,
                exc.returncode,
                exc.stderr.strip(),
            )
            if session_created:
                subprocess.run(
                    [tmux, "kill-session", "-t", self.tmux_session],
                    check=False,
                    capture_output=True,
                    text=True,
                )
            return False

        LOGGER.info(
            "Joystick software started in tmux session '%s' (attach with: tmux attach-session -t %s)",
            self.tmux_session,
            self.tmux_session,
        )
        return True

    def _send_ctrl_c_to_tmux_session(self, tmux: str, session_name: str) -> None:
        panes_result = subprocess.run(
            [tmux, "list-panes", "-s", "-t", session_name, "-F", "#{pane_id}"],
            capture_output=True,
            text=True,
            check=False,
        )
        if panes_result.returncode != 0:
            return
        for pane_id in panes_result.stdout.splitlines():
            pane_id = pane_id.strip()
            if pane_id:
                subprocess.run(
                    [tmux, "send-keys", "-t", pane_id, "C-c"],
                    capture_output=True,
                    text=True,
                    check=False,
                )

    def _signal_pids(self, pids: list[int], sig: signal.Signals) -> None:
        for pid in pids:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                continue
            except PermissionError:
                LOGGER.warning("Permission denied sending %s to PID %d", sig.name, pid)

    def _wait_for_ros_pids_to_exit(self, timeout_s: float) -> list[int]:
        deadline = self._clock() + timeout_s
        while True:
            remaining = find_ros_software_pids(self.workspace, exclude_sim=self.sim)
            if not remaining:
                return []
            now = self._clock()
            if now >= deadline:
                return remaining
            self._sleep(min(0.2, deadline - now))

    def stop_all_software(self) -> bool:
        """Gracefully stop managed tmux sessions and all ROS 2 software processes."""
        tmux = self._get_tmux()
        running_sessions: list[str] = []
        if tmux is not None:
            active = set(list_tmux_sessions(tmux))
            running_sessions = [name for name in self.managed_tmux_sessions if name in active]

        ros_pids = find_ros_software_pids(self.workspace, exclude_sim=self.sim)
        if not running_sessions and not ros_pids:
            LOGGER.info("Stop requested, but no managed tmux sessions or ROS 2 software processes are running")
            return True

        LOGGER.info(
            "Stopping all software (tmux sessions: %s, ROS PIDs: %s)",
            running_sessions,
            ros_pids,
        )

        # 1. Request graceful shutdown via Ctrl-C in managed tmux panes and SIGINT to ROS processes.
        if tmux is not None:
            for session_name in running_sessions:
                self._send_ctrl_c_to_tmux_session(tmux, session_name)

        if ros_pids:
            self._signal_pids(ros_pids, signal.SIGINT)
            remaining = self._wait_for_ros_pids_to_exit(self.graceful_timeout)

            # 2. Escalate survivors to SIGTERM.
            if remaining:
                LOGGER.warning("ROS PIDs %s did not exit after SIGINT; sending SIGTERM", remaining)
                self._signal_pids(remaining, signal.SIGTERM)
                remaining = self._wait_for_ros_pids_to_exit(self.term_timeout)

            # 3. Force-kill anything still alive.
            if remaining:
                LOGGER.warning("ROS PIDs %s did not exit after SIGTERM; sending SIGKILL", remaining)
                self._signal_pids(remaining, signal.SIGKILL)
                remaining = self._wait_for_ros_pids_to_exit(1.0)
                if remaining:
                    LOGGER.error("ROS PIDs %s still alive after SIGKILL", remaining)

        # 4. Clean up managed tmux sessions.
        if tmux is not None:
            still_active = set(list_tmux_sessions(tmux))
            for session_name in running_sessions:
                if session_name in still_active:
                    kill_res = subprocess.run(
                        [tmux, "kill-session", "-t", session_name],
                        capture_output=True,
                        text=True,
                        check=False,
                    )
                    if kill_res.returncode != 0:
                        LOGGER.warning(
                            "Failed to kill tmux session '%s': %s",
                            session_name,
                            kill_res.stderr.strip(),
                        )

        leftover_sessions, leftover_pids = self.find_running_software()
        if leftover_sessions or leftover_pids:
            LOGGER.error(
                "Some software remained running after stop (tmux sessions: %s, ROS PIDs: %s)",
                leftover_sessions,
                leftover_pids,
            )
            return False

        LOGGER.info("All robot software stopped cleanly")
        return True


class JoystickService:
    """Main event loop connecting joystick monitoring to software start/stop actions."""

    def __init__(
        self,
        reader: JoystickReader,
        detector: ComboDetector,
        controller: SoftwareController,
        reconnect_interval: float = DEFAULT_RECONNECT_INTERVAL,
        poll_interval: float = DEFAULT_POLL_INTERVAL,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        if reconnect_interval <= 0.0:
            raise ValueError(f"reconnect_interval must be positive, got {reconnect_interval}")
        if poll_interval <= 0.0:
            raise ValueError(f"poll_interval must be positive, got {poll_interval}")
        self.reader = reader
        self.detector = detector
        self.controller = controller
        self.reconnect_interval = reconnect_interval
        self.poll_interval = poll_interval
        self._clock = clock
        self._sleep = sleep
        self._stop_requested = False

    def request_stop(self) -> None:
        """Signal the service loop to exit cleanly."""
        self._stop_requested = True

    def _sleep_interruptible(self, duration_s: float) -> None:
        deadline = self._clock() + duration_s
        while not self._stop_requested:
            remaining = deadline - self._clock()
            if remaining <= 0.0:
                break
            self._sleep(min(self.poll_interval, remaining))

    def _handle_action(self, action: Action) -> None:
        try:
            if action is Action.START_JOYSTICK:
                self.controller.start_joystick_software()
            elif action is Action.STOP_ALL:
                self.controller.stop_all_software()
        except Exception:
            LOGGER.exception("Unhandled error while executing action %s", action.value)

    def step(self) -> None:
        """Execute a single iteration of the monitor loop."""
        if not self.reader.connected:
            if not self.reader.connect():
                self._sleep_interruptible(self.reconnect_interval)
                return
            self.detector.reset()

        now = self._clock()
        remaining = self.detector.time_until_trigger(now)
        timeout = self.poll_interval if remaining is None else min(self.poll_interval, remaining)

        try:
            events = self.reader.read_events(timeout)
        except JoystickDisconnectedError as exc:
            LOGGER.warning("Joystick disconnected (%s); resetting button state and waiting to reconnect", exc)
            self.reader.close()
            self.detector.reset()
            self._sleep_interruptible(self.reconnect_interval)
            return

        prev_hold_generation = self.detector.hold_generation
        for _, value, event_type, number in events:
            if (event_type & ~JS_EVENT_INIT) == JS_EVENT_BUTTON:
                self.detector.update_button(number, value != 0)

        action = self.detector.evaluate(self._clock())
        if action is not None:
            self.reader.rumble(*RUMBLE_TRIGGERED)
            self._handle_action(action)
        elif self.detector.hold_generation != prev_hold_generation:
            self.reader.rumble(*RUMBLE_HOLD_START)

    def run(self) -> None:
        """Run the service until ``request_stop()`` is called."""
        LOGGER.info(
            "Starting joystick monitor service (device=%s, hold=%.1fs, start=Select(%d)+Start(%d)+LB(%d), "
            "stop=Select(%d)+Start(%d)+RB(%d), sim=%s, workspace=%s)",
            self.reader.device_spec,
            self.detector.hold_seconds,
            self.detector.buttons.select,
            self.detector.buttons.start,
            self.detector.buttons.lb,
            self.detector.buttons.select,
            self.detector.buttons.start,
            self.detector.buttons.rb,
            self.controller.sim,
            self.controller.workspace,
        )
        try:
            while not self._stop_requested:
                self.step()
        finally:
            self.reader.close()
            self.detector.reset()
            LOGGER.info("Joystick monitor service stopped")


def _default_workspace() -> Path:
    return Path(__file__).resolve().parents[1]


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Monitor a Linux joystick (/dev/input/js*) for Select+Start+LB (start joystick software) "
            "and Select+Start+RB (stop all robot software) held for several seconds."
        )
    )
    parser.add_argument(
        "--device",
        default="auto",
        help="Joystick device path (e.g. /dev/input/js0) or 'auto' to pick the lowest available /dev/input/js* (default: auto).",
    )
    parser.add_argument(
        "--hold-seconds",
        type=float,
        default=DEFAULT_HOLD_SECONDS,
        help=f"Seconds the button combo must be held continuously (default: {DEFAULT_HOLD_SECONDS}).",
    )
    parser.add_argument(
        "--reconnect-interval",
        type=float,
        default=DEFAULT_RECONNECT_INTERVAL,
        help=f"Seconds between reconnection attempts when disconnected (default: {DEFAULT_RECONNECT_INTERVAL}).",
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=_default_workspace(),
        help="Path to the bitbots_main workspace (default: parent of scripts/).",
    )
    parser.add_argument(
        "--pixi",
        default=None,
        help="Path to the pixi executable (default: auto-detected via PATH or ~/.pixi/bin/pixi).",
    )
    parser.add_argument(
        "--pixi-env",
        default=None,
        help=(
            f"Pixi environment name used to launch ROS 2 "
            f"(default: '{DEFAULT_PIXI_ENV}', or '{DEFAULT_SIM_PIXI_ENV}' when --sim is set)."
        ),
    )
    parser.add_argument(
        "--sim",
        action="store_true",
        help=(
            "Run in simulation mode: pass sim:=true to joystick_standalone.launch, default --pixi-env to "
            f"'{DEFAULT_SIM_PIXI_ENV}', and preserve any running simulator processes without starting one."
        ),
    )
    parser.add_argument(
        "--tmux-session",
        default=DEFAULT_TMUX_SESSION,
        help=f"Name of the tmux session created for joystick software (default: {DEFAULT_TMUX_SESSION}).",
    )
    parser.add_argument(
        "--stop-tmux-sessions",
        nargs="+",
        default=list(DEFAULT_STOP_TMUX_SESSIONS),
        help=f"Managed tmux session names stopped on Stop combo and checked on Start (default: {' '.join(DEFAULT_STOP_TMUX_SESSIONS)}).",
    )
    parser.add_argument(
        "--controller-type",
        default=None,
        help="Optional controller profile passed as type:=<value> to bitbots_teleop/robot_teleop.launch.",
    )
    parser.add_argument(
        "--btn-select",
        type=int,
        default=DEFAULT_BTN_SELECT,
        help=f"Select button index (default: {DEFAULT_BTN_SELECT}).",
    )
    parser.add_argument(
        "--btn-start", type=int, default=DEFAULT_BTN_START, help=f"Start button index (default: {DEFAULT_BTN_START})."
    )
    parser.add_argument(
        "--btn-lb", type=int, default=DEFAULT_BTN_LB, help=f"LB button index (default: {DEFAULT_BTN_LB})."
    )
    parser.add_argument(
        "--btn-rb", type=int, default=DEFAULT_BTN_RB, help=f"RB button index (default: {DEFAULT_BTN_RB})."
    )
    parser.add_argument(
        "--expected-buttons",
        type=int,
        default=DEFAULT_EXPECTED_BUTTONS,
        help=(
            f"Expected total number of controller buttons queried via JSIOCGBUTTONS to reject wrong controller modes "
            f"(default: {DEFAULT_EXPECTED_BUTTONS}; set to 0 to disable)."
        ),
    )
    parser.add_argument(
        "--no-rumble",
        action="store_true",
        help="Disable controller rumble feedback on combo hold start and trigger.",
    )
    parser.add_argument(
        "--graceful-timeout",
        type=float,
        default=DEFAULT_GRACEFUL_STOP_TIMEOUT,
        help=f"Seconds to wait after SIGINT before sending SIGTERM (default: {DEFAULT_GRACEFUL_STOP_TIMEOUT}).",
    )
    parser.add_argument(
        "--term-timeout",
        type=float,
        default=DEFAULT_TERM_STOP_TIMEOUT,
        help=f"Seconds to wait after SIGTERM before sending SIGKILL (default: {DEFAULT_TERM_STOP_TIMEOUT}).",
    )
    parser.add_argument(
        "--log-level",
        default="INFO",
        choices=("DEBUG", "INFO", "WARNING", "ERROR"),
        help="Logging verbosity (default: INFO).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(levelname)s [%(name)s]: %(message)s",
    )

    try:
        buttons = ButtonMapping(
            select=args.btn_select,
            start=args.btn_start,
            lb=args.btn_lb,
            rb=args.btn_rb,
        )
        detector = ComboDetector(buttons=buttons, hold_seconds=args.hold_seconds)
    except ValueError as exc:
        LOGGER.error("Invalid configuration: %s", exc)
        return 2

    if args.expected_buttons < 0:
        LOGGER.error("--expected-buttons must be non-negative (use 0 to disable)")
        return 2
    expected_buttons: int | None = args.expected_buttons if args.expected_buttons > 0 else None
    if expected_buttons is not None and max(buttons.select, buttons.start, buttons.lb, buttons.rb) >= expected_buttons:
        LOGGER.error(
            "Configured button indices %s exceed --expected-buttons (%d)",
            (buttons.select, buttons.start, buttons.lb, buttons.rb),
            expected_buttons,
        )
        return 2

    if args.graceful_timeout < 0.0 or args.term_timeout < 0.0:
        LOGGER.error("Stop timeouts must be non-negative")
        return 2

    workspace = args.workspace.resolve()
    if not (workspace / "pixi.toml").is_file():
        LOGGER.error("Workspace %s does not contain pixi.toml", workspace)
        return 2

    reader = JoystickReader(
        device_spec=args.device,
        expected_buttons=expected_buttons,
        enable_rumble=not args.no_rumble,
    )
    controller = SoftwareController(
        workspace=workspace,
        pixi_bin=args.pixi,
        pixi_env=args.pixi_env,
        tmux_session=args.tmux_session,
        stop_tmux_sessions=tuple(args.stop_tmux_sessions),
        controller_type=args.controller_type,
        sim=args.sim,
        graceful_timeout=args.graceful_timeout,
        term_timeout=args.term_timeout,
    )
    try:
        service = JoystickService(
            reader=reader,
            detector=detector,
            controller=controller,
            reconnect_interval=args.reconnect_interval,
        )
    except ValueError as exc:
        LOGGER.error("Invalid configuration: %s", exc)
        return 2

    def _on_signal(signum: int, _frame: object) -> None:
        LOGGER.info("Received signal %s; shutting down", signal.Signals(signum).name)
        service.request_stop()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    service.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
