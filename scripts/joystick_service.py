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

import logging
import struct
from dataclasses import dataclass
from enum import Enum

LOGGER = logging.getLogger("joystick_service")

# Linux <linux/joystick.h> struct js_event: uint32 time, int16 value, uint8 type, uint8 number
JS_EVENT_FORMAT = "<IhBB"
JS_EVENT_SIZE = struct.calcsize(JS_EVENT_FORMAT)
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

# Default Linux joydev button indices for Xbox-style controllers
# (matching bitbots_teleop/config/controller.yaml)
DEFAULT_BTN_LB = 4
DEFAULT_BTN_RB = 5
DEFAULT_BTN_SELECT = 6
DEFAULT_BTN_START = 7

DEFAULT_HOLD_SECONDS = 3.0


class Action(Enum):
    """Actions triggered by sustained controller button combinations."""

    START_JOYSTICK = "start_joystick"
    STOP_ALL = "stop_all"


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
