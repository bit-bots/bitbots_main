"""Time and duration types of the node clock (simulation time aware)."""

from __future__ import annotations

from dataclasses import dataclass
from functools import total_ordering
from typing import Any


@total_ordering
@dataclass(frozen=True, slots=True)
class Duration:
    """A signed time span."""

    nanoseconds: int = 0

    @classmethod
    def from_seconds(cls, seconds: float) -> Duration:
        return cls(int(round(seconds * 1e9)))

    @property
    def seconds(self) -> float:
        return self.nanoseconds * 1e-9

    def __add__(self, other: Duration) -> Duration:
        return Duration(self.nanoseconds + other.nanoseconds)

    def __sub__(self, other: Duration) -> Duration:
        return Duration(self.nanoseconds - other.nanoseconds)

    def __mul__(self, factor: float) -> Duration:
        return Duration(int(self.nanoseconds * factor))

    def __neg__(self) -> Duration:
        return Duration(-self.nanoseconds)

    def __lt__(self, other: Duration) -> bool:
        return self.nanoseconds < other.nanoseconds

    def to_msg(self) -> Any:
        from bitbots_core.msgs.builtin_interfaces import Duration as DurationMsg

        sec, nanosec = divmod(self.nanoseconds, 1_000_000_000)
        return DurationMsg(sec=sec, nanosec=nanosec)


@total_ordering
@dataclass(frozen=True, slots=True)
class Time:
    """A point in time of the node clock (nanoseconds since the epoch or since the simulation start)."""

    nanoseconds: int = 0

    @classmethod
    def from_seconds(cls, seconds: float) -> Time:
        return cls(int(round(seconds * 1e9)))

    @classmethod
    def from_msg(cls, msg: Any) -> Time:
        """From a ``builtin_interfaces.Time`` or ``google.protobuf.Timestamp`` message."""
        if hasattr(msg, "nanosec"):
            return cls(msg.sec * 1_000_000_000 + msg.nanosec)
        return cls(msg.seconds * 1_000_000_000 + msg.nanos)

    @property
    def seconds(self) -> float:
        return self.nanoseconds * 1e-9

    def seconds_nanoseconds(self) -> tuple[int, int]:
        return divmod(self.nanoseconds, 1_000_000_000)

    def to_msg(self) -> Any:
        """As ``builtin_interfaces.Time`` (header stamps)."""
        from bitbots_core.msgs.builtin_interfaces import Time as TimeMsg

        sec, nanosec = divmod(self.nanoseconds, 1_000_000_000)
        return TimeMsg(sec=sec, nanosec=nanosec)

    def to_timestamp(self) -> Any:
        """As ``google.protobuf.Timestamp`` (Foxglove messages)."""
        from bitbots_core.msgs.google_protobuf import Timestamp

        seconds, nanos = divmod(self.nanoseconds, 1_000_000_000)
        return Timestamp(seconds=seconds, nanos=nanos)

    def __add__(self, other: Duration) -> Time:
        return Time(self.nanoseconds + other.nanoseconds)

    def __sub__(self, other: Time | Duration) -> Any:
        if isinstance(other, Time):
            return Duration(self.nanoseconds - other.nanoseconds)
        return Time(self.nanoseconds - other.nanoseconds)

    def __lt__(self, other: Time) -> bool:
        return self.nanoseconds < other.nanoseconds


class Clock:
    """Clock of a node. Use it for all time related logic (it follows simulation time)."""

    def __init__(self, native: Any) -> None:
        self._native = native

    def now(self) -> Time:
        return Time(self._native.now_ns())

    @property
    def is_sim_time(self) -> bool:
        return self._native.is_sim_time()

    def sleep(self, seconds: float) -> None:
        """Blocks for ``seconds`` of clock time (do not call from callbacks of a single threaded spin)."""
        self._native.sleep(seconds)

    def sleep_until(self, time: Time) -> None:
        self.sleep((time - self.now()).seconds)

    async def asleep(self, seconds: float) -> None:
        """Awaitable sleep in clock time (does not block the event loop)."""
        import asyncio

        await asyncio.get_running_loop().run_in_executor(None, self._native.sleep, seconds)

    async def arate(self, hz: float):  # noqa: ANN201
        """Async generator ticking with ``hz`` in clock time (missed ticks are skipped): ``async for t in clock.arate(10)``."""
        period = Duration.from_seconds(1.0 / hz)
        next_tick = self.now()
        while True:
            now = self.now()
            if next_tick < now:
                next_tick = now
            await self.asleep((next_tick - now).seconds)
            yield self.now()
            next_tick = next_tick + period
