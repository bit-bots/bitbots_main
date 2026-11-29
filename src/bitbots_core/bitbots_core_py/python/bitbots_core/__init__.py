"""
Bit-Bots core runtime for Python: nodes, topics, timers, services, actions, parameters, tf and logging.

The middleware is implemented in Rust (``bitbots_core._native``). Messages are Rust structs with Python
bindings (``bitbots_core.msgs``). A minimal node:

.. code-block:: python

    from bitbots_core import Node, Qos
    from bitbots_core.msgs.geometry_msgs import Twist

    node = Node("teleop")
    pub = node.publisher("cmd_vel", Twist, Qos.control())
    node.timer(0.1, lambda: pub.publish(Twist(linear=Vector3(x=0.1))))
    node.spin()

Execution modes (``Node(name, mode=...)``):

- ``"threaded"`` (default): every subscription, timer and service has its own thread. Callbacks of one entity run
  sequentially, different entities concurrently, so e.g. tf and sensor data keep arriving while a long service or
  action callback runs. :meth:`Node.spin` only waits (and re-raises the first callback error).
- ``"single"``: all callbacks run on the thread calling :meth:`Node.spin` (like the rclpy single threaded executor),
  so node code needs no locks.
- ``"async"``: callbacks run on the asyncio loop (callbacks may be coroutine functions). Create the node inside the
  running loop and ``await node.run()``. Awaitable APIs: :meth:`Node.subscription`, ``TfBuffer.*_async``,
  ``ServiceClient.acall``, ``ActionClient.asend_goal``, ``ClientGoal.aresult``, ``Clock.asleep``/``arate`` and
  awaiting :class:`Future`. These also work in the other modes when called from an asyncio loop.
"""

from __future__ import annotations

import asyncio
import functools
import inspect
import logging
import sys
import threading
from collections.abc import AsyncIterator, Callable, Coroutine
from dataclasses import dataclass
from typing import Any, Generic, Literal, TypeVar

from bitbots_core import _native
from bitbots_core.params import ParamHandle, RemoteParams, param
from bitbots_core.time import Clock, Duration, Time

M = TypeVar("M")
T = TypeVar("T")

BLACKBOARD = "/parameter_blackboard"

__all__ = [
    "BLACKBOARD",
    "ActionClient",
    "GoalResult",
    "Clock",
    "Duration",
    "GoalHandle",
    "GoalStatus",
    "LookupError",
    "Node",
    "ParamHandle",
    "Publisher",
    "Qos",
    "Subscription",
    "RemoteParams",
    "ServiceClient",
    "TfBuffer",
    "Time",
    "param",
    "run_async",
    "spin",
]

LookupError = _native.LookupError  # noqa: A001


@dataclass(frozen=True)
class Qos:
    """Quality of service (see the Rust ``Qos`` for details)."""

    depth: int = 10
    reliable: bool = True
    latched: bool = False
    #: Transport priority 1 (real time) .. 7 (background), 5 is the default for data
    priority: int = 5
    express: bool = False

    @staticmethod
    def sensor() -> Qos:
        """High rate sensor data: only the newest sample matters."""
        return Qos(depth=1, reliable=False, express=True)

    @staticmethod
    def control() -> Qos:
        """Commands for the control loop: lowest latency, highest priority."""
        return Qos(depth=1, priority=1, express=True)

    @staticmethod
    def latched_qos(depth: int = 1) -> Qos:
        """State that late joiners need (maps, static transforms)."""
        return Qos(depth=depth, latched=True)

    def with_depth(self, depth: int) -> Qos:
        return Qos(depth, self.reliable, self.latched, self.priority, self.express)


def _qos(qos: Qos | int | None) -> Qos:
    if qos is None:
        return Qos()
    if isinstance(qos, int):
        return Qos(depth=qos)
    return qos


class Publisher(Generic[M]):
    def __init__(self, native: Any, msg_type: type[M]) -> None:
        self._native = native
        self.msg_type = msg_type

    @property
    def topic(self) -> str:
        return self._native.topic

    def publish(self, msg: M) -> None:
        """Publishes a message (serialized in Rust)."""
        self._native.publish(msg)

    def has_subscribers(self) -> bool:
        """Whether any subscriber currently matches (e.g. to skip expensive debug messages)."""
        return self._native.has_subscribers()

    def get_subscription_count(self) -> int:
        """1 if any subscriber matches, else 0 (rclpy compatible check for ``!= 0``)."""
        return int(self._native.has_subscribers())


class Future(Generic[T]):
    """Result of an asynchronous call. Callbacks are run by ``spin``."""

    def __init__(self) -> None:
        self._done = threading.Event()
        self._lock = threading.Lock()
        self._result: Any = None
        self._exception: BaseException | None = None
        self._callbacks: list[Callable[[Future[T]], None]] = []

    def _set(self, value: Any) -> None:
        with self._lock:
            if isinstance(value, BaseException):
                self._exception = value
            else:
                self._result = value
            self._done.set()
            callbacks, self._callbacks = self._callbacks, []
        for cb in callbacks:
            cb(self)

    def done(self) -> bool:
        return self._done.is_set()

    def cancel(self) -> None:
        """Marks the future as cancelled (like rclpy; does not cancel the remote call or goal)."""
        self._cancelled = True

    def cancelled(self) -> bool:
        return getattr(self, "_cancelled", False)

    def result(self, timeout: float | None = None) -> T:
        """Waits for the result (do not wait inside callbacks of a single threaded spin)."""
        if not self._done.wait(timeout):
            raise TimeoutError("Future did not complete in time")
        if self._exception is not None:
            raise self._exception
        return self._result

    def exception(self) -> BaseException | None:
        return self._exception

    def add_done_callback(self, callback: Callable[[Future[T]], None]) -> None:
        with self._lock:
            if not self._done.is_set():
                self._callbacks.append(callback)
                return
        callback(self)

    def __await__(self) -> Any:
        loop = asyncio.get_running_loop()
        aio: asyncio.Future[T] = loop.create_future()

        def transfer(f: Future[T]) -> None:
            def apply() -> None:
                if aio.done():
                    return
                if f._exception is not None:
                    aio.set_exception(f._exception)
                else:
                    aio.set_result(f._result)

            loop.call_soon_threadsafe(apply)

        self.add_done_callback(transfer)
        return aio.__await__()


async def _in_thread(func: Callable[..., T], *args: Any, **kwargs: Any) -> T:
    """Runs a blocking (GIL releasing) native call without blocking the event loop."""
    return await asyncio.get_running_loop().run_in_executor(None, functools.partial(func, *args, **kwargs))


class ServiceClient(Generic[T]):
    def __init__(self, node: Node, name: str, srv_type: Any) -> None:
        self._node = node
        self.name = node.resolve(name)
        self.srv_type = srv_type

    def call(self, request: Any, timeout: float = 10.0) -> Any:
        """Calls the service and blocks until the response arrives (releases the GIL; safe in callbacks)."""
        return self._node._native.call_service(self.name, self.srv_type.TYPE_NAME, request, timeout)

    def call_async(self, request: Any, timeout: float = 10.0) -> Future[Any]:
        """Calls the service. The returned future completes when ``spin`` processes the response."""
        future: Future[Any] = Future()
        self._node._native.call_service_async(self.name, self.srv_type.TYPE_NAME, request, future._set, timeout)
        return future

    async def acall(self, request: Any, timeout: float = 10.0) -> Any:
        """Awaitable service call."""
        return await _in_thread(self.call, request, timeout)

    def service_is_ready(self) -> bool:
        return self._node._native.graph_has("srv", self.name)

    def wait_for_service(self, timeout: float = 5.0) -> bool:
        return self._node._native.wait_for_graph("srv", self.name, timeout)


class GoalStatus:
    """Status of a goal (see :attr:`ClientGoal.status`)."""

    EXECUTING = 1
    SUCCEEDED = 2
    ABORTED = 3
    CANCELED = 4
    REJECTED = 5


@dataclass
class GoalResult:
    """Final status (see :class:`GoalStatus`) and result of a goal (like the result of rclpy's ``get_result_async``)."""

    status: int
    result: Any


class ClientGoal:
    """A goal sent by an :class:`ActionClient`."""

    def __init__(self, native: Any, node: Node | None = None) -> None:
        self._native = native
        self._node = node

    @property
    def accepted(self) -> bool:
        return self._native.accepted

    @property
    def status(self) -> int:
        """Current :class:`GoalStatus` (``EXECUTING`` until the goal finished)."""
        if not self._native.accepted:
            return GoalStatus.REJECTED
        if not self._native.done():
            return GoalStatus.EXECUTING
        try:
            return self._native.result(0.0)[0]
        except Exception:  # noqa: BLE001
            return GoalStatus.ABORTED

    def done(self) -> bool:
        return self._native.done()

    def result(self, timeout: float | None = None) -> tuple[int, Any]:
        """Waits for ``(status, result)`` (status see :class:`GoalStatus`)."""
        return self._native.result(timeout)

    def cancel(self) -> bool:
        return self._native.cancel()

    def get_result_async(self) -> Future[GoalResult]:
        """Waits for the result in a background thread. The future (run by ``spin``) yields a :class:`GoalResult`."""
        if self._node is None:
            raise RuntimeError("get_result_async needs a goal sent by an ActionClient")
        future: Future[GoalResult] = Future()
        node = self._node

        def wait() -> None:
            try:
                value: Any = GoalResult(*self._native.result(None))
            except Exception as e:  # noqa: BLE001
                value = e
            node._native.call_soon(future._set, value)

        threading.Thread(target=wait, daemon=True).start()
        return future

    async def aresult(self, timeout: float | None = None) -> tuple[int, Any]:
        """Awaitable :meth:`result`."""
        return await _in_thread(self._native.result, timeout)

    async def acancel(self) -> bool:
        return await _in_thread(self._native.cancel)


class ActionClient:
    def __init__(self, node: Node, name: str, action_type: Any) -> None:
        self._node = node
        self.name = node.resolve(name)
        self.action_type = action_type

    def send_goal(
        self, goal: Any, feedback_callback: Callable[[Any], None] | None = None, timeout: float = 3600.0
    ) -> ClientGoal:
        """Sends a goal and blocks until it is accepted or rejected. Feedback callbacks are run by ``spin``."""
        native = self._node._native.send_goal(self.name, self.action_type.TYPE_NAME, goal, feedback_callback, timeout)
        return ClientGoal(native, self._node)

    def send_goal_async(self, goal: Any, feedback_callback: Callable[[Any], None] | None = None) -> Future[ClientGoal]:
        """Sends a goal from a background thread. The future (run by ``spin``) yields the :class:`ClientGoal`."""
        future: Future[ClientGoal] = Future()

        def send() -> None:
            try:
                result: Any = self.send_goal(goal, feedback_callback)
            except Exception as e:  # noqa: BLE001
                result = e
            self._node._native.call_soon(future._set, result)

        threading.Thread(target=send, daemon=True).start()
        return future

    async def asend_goal(
        self, goal: Any, feedback_callback: Callable[[Any], None] | None = None, timeout: float = 3600.0
    ) -> ClientGoal:
        """Awaitable :meth:`send_goal`."""
        return await _in_thread(self.send_goal, goal, feedback_callback, timeout)

    def server_is_ready(self) -> bool:
        return self._node._native.graph_has("act", self.name)

    def wait_for_server(self, timeout: float = 5.0) -> bool:
        return self._node._native.wait_for_graph("act", self.name, timeout)


class GoalHandle:
    """Server side goal (see :meth:`Node.action_server`).

    Two styles are supported: finish the goal with ``succeed(result)``/``abort(result)``/``canceled(result)``, or
    (like rclpy) call ``abort()``/``canceled()``/``succeed()`` without a result and return the result from the execute
    callback.
    """

    def __init__(self, native: Any) -> None:
        self._native = native
        self._status: str | None = None

    @property
    def goal(self) -> Any:
        return self._native.goal

    @property
    def request(self) -> Any:
        """Alias of :attr:`goal` (rclpy naming)."""
        return self._native.goal

    @property
    def id(self) -> int:
        """Unique id of the goal."""
        return self._native.id

    @property
    def is_cancel_requested(self) -> bool:
        return self._native.is_cancel_requested

    @property
    def is_active(self) -> bool:
        return self._native.is_active and self._status is None

    def publish_feedback(self, feedback: Any) -> None:
        self._native.publish_feedback(feedback)

    def succeed(self, result: Any = None) -> None:
        self._finish("succeed", result)

    def abort(self, result: Any = None) -> None:
        self._finish("abort", result)

    def canceled(self, result: Any = None) -> None:
        self._finish("canceled", result)

    def _finish(self, status: str, result: Any) -> None:
        if result is None:
            self._status = status  # sent with the result returned by the execute callback
        else:
            getattr(self._native, status)(result)

    def _complete(self, returned: Any) -> None:
        """Sends the result returned by the execute callback (if the goal is not finished yet)."""
        if returned is not None and self._native.is_active:
            getattr(self._native, self._status or "succeed")(returned)


class TfBuffer:
    """Transform buffer (shared by all nodes of the process), filled from ``/tf`` and ``/tf_static``."""

    def __init__(self, native: Any) -> None:
        self._native = native

    def lookup_transform(self, target: str, source: str, time: Time | None = None, timeout: float = 0.0) -> Any:
        """``geometry_msgs.TransformStamped`` mapping ``source`` into ``target``. ``time=None`` is the latest.
        Raises :class:`bitbots_core.LookupError` if not available within ``timeout`` (clock time)."""
        return self._native.lookup_transform(target, source, 0 if time is None else time.nanoseconds, timeout)

    def can_transform(self, target: str, source: str, time: Time | None = None) -> bool:
        return self._native.can_transform(target, source, 0 if time is None else time.nanoseconds)

    def transform(self, msg: M, target: str, timeout: float = 0.0) -> M:
        """Transforms a ``PoseStamped``, ``PointStamped`` or ``PoseWithCovarianceStamped`` into ``target``
        (at the stamp of its header, zero stamp = latest)."""
        return self._native.transform(msg, target, timeout)

    async def lookup_transform_async(
        self, target: str, source: str, time: Time | None = None, timeout: float = 0.0
    ) -> Any:
        """Awaitable :meth:`lookup_transform` (waits up to ``timeout`` seconds of clock time)."""
        return await _in_thread(self.lookup_transform, target, source, time, timeout)

    async def transform_async(self, msg: M, target: str, timeout: float = 0.0) -> M:
        """Awaitable :meth:`transform`."""
        return await _in_thread(self.transform, msg, target, timeout)


class TfBroadcaster:
    def __init__(self, native: Any) -> None:
        self._native = native

    def send_transform(self, transforms: Any) -> None:
        """Sends a ``geometry_msgs.TransformStamped`` or a list of them."""
        self._native.send_transform(transforms)


class _Logger:
    """Logger of a node: messages go to stderr and to the ``/log`` topic.

    ``throttle_duration_sec`` limits how often a log call (per call site) is emitted, in node clock time.
    """

    def __init__(self, native: Any) -> None:
        self._native = native
        self._last: dict[tuple[str, int], int] = {}

    def _log(self, level: int, msg: Any, *args: Any, throttle_duration_sec: float | None = None, **_: Any) -> None:
        frame = inspect.currentframe()
        caller = frame.f_back.f_back if frame and frame.f_back else None
        file, line = (caller.f_code.co_filename, caller.f_lineno) if caller else ("", 0)
        if throttle_duration_sec:
            now = self._native.now_ns()
            last = self._last.get((file, line))
            if last is not None and 0 <= now - last < throttle_duration_sec * 1e9:
                return
            self._last[(file, line)] = now
        text = str(msg) % args if args else str(msg)
        self._native.log(level, text, file, line)

    def debug(self, msg: Any, *args: Any, **kwargs: Any) -> None:
        self._log(logging.DEBUG, msg, *args, **kwargs)

    def info(self, msg: Any, *args: Any, **kwargs: Any) -> None:
        self._log(logging.INFO, msg, *args, **kwargs)

    def warning(self, msg: Any, *args: Any, **kwargs: Any) -> None:
        self._log(logging.WARNING, msg, *args, **kwargs)

    warn = warning

    def error(self, msg: Any, *args: Any, **kwargs: Any) -> None:
        self._log(logging.ERROR, msg, *args, **kwargs)

    def fatal(self, msg: Any, *args: Any, **kwargs: Any) -> None:
        self._log(logging.CRITICAL, msg, *args, **kwargs)


class _LogHandler(logging.Handler):
    """Routes the Python ``logging`` module to the node logger."""

    def __init__(self, native: Any) -> None:
        super().__init__()
        self._native = native

    def emit(self, record: logging.LogRecord) -> None:
        self._native.log(record.levelno, self.format(record), record.pathname, record.lineno)


class Subscription(Generic[M]):
    """Asynchronous subscription: ``msg = await sub.recv()`` or ``async for msg in sub``.

    Keeps the newest ``depth`` messages (older ones are dropped like with keep-last QoS).
    """

    def __init__(self, node: Node, topic: str, msg_type: type[M], qos: Qos) -> None:
        self._loop = asyncio.get_running_loop()
        self._queue: asyncio.Queue[M] = asyncio.Queue(maxsize=max(qos.depth, 1))
        self._node = node
        self._handle = node._native.create_subscription(
            topic,
            msg_type.TYPE_NAME,
            self._push,
            qos.depth,
            qos.reliable,
            qos.latched,  # type: ignore[attr-defined]
        )

    def _push(self, msg: M) -> None:
        self._loop.call_soon_threadsafe(self._put, msg)

    def _put(self, msg: M) -> None:
        if self._queue.full():
            self._queue.get_nowait()
        self._queue.put_nowait(msg)

    async def recv(self) -> M:
        return await self._queue.get()

    def try_recv(self) -> M | None:
        return None if self._queue.empty() else self._queue.get_nowait()

    def __aiter__(self) -> AsyncIterator[M]:
        return self

    async def __anext__(self) -> M:
        return await self.recv()

    def close(self) -> None:
        self._node._native.destroy(self._handle)


class Node:
    """A node of the Bit-Bots stack.

    ``args`` defaults to ``sys.argv[1:]`` and understands the same options as Rust nodes
    (``--name``, ``--namespace``, ``--params-file``, ``-p name:=value``, ``--remap from:=to``,
    ``--use-sim-time true``, ``--log-level``).

    ``allow_undeclared_params`` makes all parameters of the parameter files and overrides available through
    :meth:`get_param` without a declaration (like ``automatically_declare_parameters_from_overrides`` of rclpy). Prefer
    declared parameters (:meth:`params`); this is meant for ported nodes with free form configuration trees.
    """

    def __init__(
        self,
        name: str,
        args: list[str] | None = None,
        mode: Literal["threaded", "single", "async"] = "threaded",
        allow_undeclared_params: bool = False,
    ) -> None:
        self.mode = mode
        self._loop: asyncio.AbstractEventLoop | None = None
        if mode == "async":
            try:
                self._loop = asyncio.get_running_loop()
            except RuntimeError as e:
                raise RuntimeError(
                    "Create async nodes inside a running asyncio loop (e.g. in `async def main()`)"
                ) from e
        self._native = _native.NativeNode(
            name, list(sys.argv[1:] if args is None else args), mode, allow_undeclared_params
        )
        self._error: BaseException | None = None
        self._stopped: asyncio.Event | None = asyncio.Event() if mode == "async" else None
        if self._loop is not None:
            loop = self._loop
            self._native.set_waker(lambda: loop.call_soon_threadsafe(self._drain))
        self.clock = Clock(self._native)
        self.log = _Logger(self._native)
        self._tf: TfBuffer | None = None
        self._tf_broadcaster: TfBroadcaster | None = None
        self._static_broadcaster: TfBroadcaster | None = None
        logging.getLogger().addHandler(_LogHandler(self._native))

    def _drain(self) -> None:
        try:
            self._native.drain()
        except BaseException as e:  # noqa: BLE001
            # Like rclpy: an exception in a callback ends the node
            self._error = e
            if self._stopped is not None:
                self._stopped.set()

    def _cb(self, callback: Callable[..., Any]) -> Callable[..., Any]:
        """In async mode, coroutine callbacks are scheduled as tasks on the loop."""
        if self.mode != "async":
            return callback
        loop = self._loop
        assert loop is not None

        def run(*args: Any) -> None:
            result = callback(*args)
            if inspect.isawaitable(result):
                task = loop.create_task(result)  # type: ignore[arg-type]
                task.add_done_callback(self._task_done)

        return run

    def _task_done(self, task: asyncio.Task[Any]) -> None:
        if not task.cancelled() and task.exception() is not None:
            self._error = task.exception()
            if self._stopped is not None:
                self._stopped.set()

    # ------------------------------------------------------------------ names and time

    @property
    def name(self) -> str:
        return self._native.name

    @property
    def namespace(self) -> str:
        return self._native.namespace

    @property
    def fqn(self) -> str:
        return self._native.fqn

    def resolve(self, name: str) -> str:
        return self._native.resolve(name)

    def now(self) -> Time:
        return self.clock.now()

    # ------------------------------------------------------------------ topics

    def publisher(self, topic: str, msg_type: type[M], qos: Qos | int | None = None) -> Publisher[M]:
        q = _qos(qos)
        native = self._native.create_publisher(
            topic, msg_type.TYPE_NAME, q.depth, q.reliable, q.latched, q.priority, q.express
        )  # type: ignore[attr-defined]
        return Publisher(native, msg_type)

    def subscribe(
        self, topic: str, msg_type: type[M], callback: Callable[[M], None], qos: Qos | int | None = None
    ) -> int:
        """Subscribes to a topic. ``callback(msg)`` runs in ``spin``. Returns an id for :meth:`destroy`."""
        q = _qos(qos)
        return self._native.create_subscription(
            topic, msg_type.TYPE_NAME, self._cb(callback), q.depth, q.reliable, q.latched
        )  # type: ignore[attr-defined]

    def subscription(self, topic: str, msg_type: type[M], qos: Qos | int | None = None) -> Subscription[M]:
        """Asynchronous subscription (``async for msg in node.subscription(...)``). Call from an asyncio loop."""
        return Subscription(self, topic, msg_type, _qos(qos))

    def subscribe_raw(
        self, topic: str, callback: Callable[[bytes, dict[str, Any]], None], qos: Qos | int | None = None
    ) -> int:
        """Subscribes to encoded samples of any type (wildcards allowed). ``callback(data, info)``."""
        q = _qos(qos)
        return self._native.create_subscription(topic, None, self._cb(callback), q.depth, q.reliable, q.latched, True)

    def timer(self, period: float, callback: Callable[[], None]) -> int:
        """Calls ``callback()`` every ``period`` seconds of clock time (simulation time aware)."""
        return self._native.create_timer(period, self._cb(callback))

    def graph(self) -> list[dict[str, Any]]:
        """All entities of the communication graph (``kind``: node, pub, sub, srv, act)."""
        import json

        return json.loads(self._native.graph_entities())

    def topics(self) -> dict[str, str]:
        """Published topics and their types."""
        return {e["name"]: e["type_name"] for e in self.graph() if e["kind"] == "pub"}

    def destroy(self, handle: int) -> None:
        """Removes a subscription or timer."""
        self._native.destroy(handle)

    # ------------------------------------------------------------------ services and actions

    def service(self, name: str, srv_type: Any, callback: Callable[[Any], Any]) -> int:
        """Serves a service. ``callback(request) -> response`` runs in ``spin``."""
        return self._native.create_service(name, srv_type.TYPE_NAME, callback)

    def client(self, name: str, srv_type: Any) -> ServiceClient[Any]:
        return ServiceClient(self, name, srv_type)

    def action_client(self, name: str, action_type: Any) -> ActionClient:
        return ActionClient(self, name, action_type)

    def action_server(
        self,
        name: str,
        action_type: Any,
        execute: Callable[[GoalHandle], Any],
        goal_callback: Callable[[Any], bool] | None = None,
    ) -> None:
        """Serves an action. ``execute(goal_handle)`` (a function or coroutine function) runs in its own thread per
        goal. It finishes the goal with
        ``succeed``/``abort``/``canceled`` or returns the result (see :class:`GoalHandle`); otherwise the goal is
        aborted when it returns. ``goal_callback(goal) -> bool`` can reject goals before they are executed."""

        def run(native: Any) -> None:
            handle = GoalHandle(native)
            result = execute(handle)
            if inspect.iscoroutine(result):
                # Coroutine execute callbacks (like rclpy async callbacks) run on an event loop of the goal thread
                result = asyncio.run(result)
            handle._complete(result)

        self._native.create_action_server(name, action_type.TYPE_NAME, run, goal_callback)

    # ------------------------------------------------------------------ parameters

    def params(self, cls: type[T], prefix: str = "") -> ParamHandle[T]:
        """Declares the parameters of this node as dataclass ``cls`` (see :mod:`bitbots_core.params`)."""
        return ParamHandle(self, cls, prefix)

    def get_param(self, path: str, default: Any = None) -> Any:
        """Untyped value (or subtree as dict, the whole tree for ``""``) of a parameter of this node. Without
        ``allow_undeclared_params`` only declared parameters are available."""
        import json

        value = self._native.get_param(path)
        return default if value is None else json.loads(value)

    @property
    def blackboard(self) -> RemoteParams:
        """The global parameter blackboard."""
        return RemoteParams(self, BLACKBOARD)

    def remote_params(self, node: str) -> RemoteParams:
        return RemoteParams(self, node)

    # ------------------------------------------------------------------ tf

    @property
    def tf(self) -> TfBuffer:
        if self._tf is None:
            self._tf = TfBuffer(self._native.tf_buffer())
        return self._tf

    @property
    def tf_broadcaster(self) -> TfBroadcaster:
        if self._tf_broadcaster is None:
            self._tf_broadcaster = TfBroadcaster(self._native.tf_broadcaster(False))
        return self._tf_broadcaster

    @property
    def static_tf_broadcaster(self) -> TfBroadcaster:
        if self._static_broadcaster is None:
            self._static_broadcaster = TfBroadcaster(self._native.tf_broadcaster(True))
        return self._static_broadcaster

    # ------------------------------------------------------------------ execution

    def call_soon(self, callback: Callable[[Any], None], arg: Any = None) -> None:
        """Schedules ``callback(arg)`` to run in ``spin`` (thread safe)."""
        self._native.call_soon(callback, arg)

    def spin_once(self, timeout: float = 0.1) -> bool:
        """Runs at most one queued callback (``single`` mode). Returns whether one ran."""
        return self._native.spin_once(timeout)

    def spin(self) -> None:
        """Blocks until Ctrl+C or :meth:`shutdown`. In ``single`` mode the callbacks run here."""
        try:
            self._native.spin()
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    async def run(self) -> None:
        """Async mode: runs until :meth:`shutdown` (or until a callback raised, which is re-raised)."""
        assert self._stopped is not None, "run() is only available in async mode"
        try:
            await self._stopped.wait()
        finally:
            self._native.shutdown()
        if self._error is not None:
            raise self._error

    def spin_until_future_complete(self, future: Future[Any], timeout: float | None = None) -> None:
        """Waits until ``future`` is done (or the timeout elapsed, wall time)."""
        if self.mode != "single":
            future._done.wait(timeout)
            return
        import time

        start = time.monotonic()
        while not future.done():
            if timeout is not None and time.monotonic() - start > timeout:
                return
            self._native.spin_once(0.05)

    def ok(self) -> bool:
        """Whether the node is running (like ``rclpy.ok()``)."""
        return not self._native.is_shutdown()

    def shutdown(self) -> None:
        self._native.shutdown()
        if self._stopped is not None and self._loop is not None:
            self._loop.call_soon_threadsafe(self._stopped.set)


def spin(node: Node) -> None:
    node.spin()


def run_async(main: Callable[[], Coroutine[Any, Any, Any]]) -> Any:
    """Runs ``main()`` (which creates async nodes) with asyncio, ending cleanly on Ctrl+C."""
    try:
        return asyncio.run(main())
    except KeyboardInterrupt:
        return None
