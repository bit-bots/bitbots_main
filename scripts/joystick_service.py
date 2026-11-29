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

import errno
import fcntl
import glob
import logging
import os
import re
import select
import struct
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum

LOGGER = logging.getLogger("joystick_service")

# Linux <linux/joystick.h> struct js_event: uint32 time, int16 value, uint8 type, uint8 number
JS_EVENT_FORMAT = "<IhBB"
JS_EVENT_SIZE = struct.calcsize(JS_EVENT_FORMAT)
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

# Linux <linux/joystick.h> JSIOCGBUTTONS = _IOR('j', 0x12, __u8)
JSIOCGBUTTONS = (2 << 30) | (1 << 16) | (ord("j") << 8) | 0x12

# Default Linux joydev button indices for Xbox-style controllers
# (matching bitbots_teleop/config/controller.yaml)
DEFAULT_BTN_LB = 4
DEFAULT_BTN_RB = 5
DEFAULT_BTN_SELECT = 6
DEFAULT_BTN_START = 7
DEFAULT_EXPECTED_BUTTONS = 11

DEFAULT_HOLD_SECONDS = 3.0
DEFAULT_STAT_CHECK_INTERVAL = 1.0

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

    @property
    def pending_action(self) -> Action | None:
        return self._pending_action

    def reset(self) -> None:
        """Clear all tracked button and hold state (e.g. on controller disconnect)."""
        self.pressed_buttons.clear()
        self._pending_action = None
        self._hold_start = None
        self._triggered = False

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
        """Update the pressed state of a single button index."""
        if pressed:
            self.pressed_buttons.add(button)
        else:
            self.pressed_buttons.discard(button)

    def evaluate(self, now: float) -> Action | None:
        """Advance hold tracking for ``now`` and return an ``Action`` once ready."""
        combo = self.active_combo()

        if combo is None:
            if self._pending_action is not None and not self._triggered:
                LOGGER.info("Cancelled %s hold before %.1fs elapsed", self._pending_action.value, self.hold_seconds)
            self._pending_action = None
            self._hold_start = None
            self._triggered = False
            return None

        if combo != self._pending_action:
            self._pending_action = combo
            self._hold_start = now
            self._triggered = False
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
        stat_check_interval: float = DEFAULT_STAT_CHECK_INTERVAL,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if expected_buttons is not None and expected_buttons <= 0:
            raise ValueError(f"expected_buttons must be positive or None, got {expected_buttons}")
        self.device_spec = device_spec
        self.expected_buttons = expected_buttons
        self.stat_check_interval = stat_check_interval
        self._clock = clock
        self._fd: int | None = None
        self._device_path: str | None = None
        self._device_identity: tuple[int, int] | None = None
        self._poller: select.poll | None = None
        self._buffer = bytearray()
        self._last_stat_check: float = 0.0
        self._last_error_state: str | None = None

    @property
    def connected(self) -> bool:
        return self._fd is not None

    @property
    def device_path(self) -> str | None:
        return self._device_path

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
