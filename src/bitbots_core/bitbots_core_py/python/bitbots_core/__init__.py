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

Callbacks run on the thread calling :meth:`Node.spin` (like the rclpy single threaded executor), so node
code needs no locks. ``spin(threads=n)`` runs callbacks on ``n`` threads, like the multi threaded executor.
"""

from __future__ import annotations

import inspect
import logging
import sys
import threading
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Generic, TypeVar

from bitbots_core import _native
from bitbots_core.params import ParamHandle, RemoteParams, param
from bitbots_core.time import Clock, Duration, Time

M = TypeVar("M")
T = TypeVar("T")

BLACKBOARD = "/parameter_blackboard"

__all__ = [
    "BLACKBOARD",
    "ActionClient",
    "Clock",
    "Duration",
    "GoalHandle",
    "GoalStatus",
    "LookupError",
    "Node",
    "ParamHandle",
    "Publisher",
    "Qos",
    "RemoteParams",
    "ServiceClient",
    "TfBuffer",
    "Time",
    "param",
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


class Future(Generic[T]):
    """Result of an asynchronous call. Callbacks are run by ``spin``."""

    def __init__(self) -> None:
        self._done = threading.Event()
        self._result: Any = None
        self._exception: BaseException | None = None
        self._callbacks: list[Callable[[Future[T]], None]] = []

    def _set(self, value: Any) -> None:
        if isinstance(value, BaseException):
            self._exception = value
        else:
            self._result = value
        self._done.set()
        for cb in self._callbacks:
            cb(self)

    def done(self) -> bool:
        return self._done.is_set()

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
        if self.done():
            callback(self)
        else:
            self._callbacks.append(callback)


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

    def service_is_ready(self) -> bool:
        return self._node._native.graph_has("srv", self.name)

    def wait_for_service(self, timeout: float = 5.0) -> bool:
        return self._node._native.wait_for_graph("srv", self.name, timeout)


class GoalStatus:
    SUCCEEDED = 2
    ABORTED = 3
    CANCELED = 4
    REJECTED = 5


class ClientGoal:
    """A goal sent by an :class:`ActionClient`."""

    def __init__(self, native: Any) -> None:
        self._native = native

    @property
    def accepted(self) -> bool:
        return self._native.accepted

    def done(self) -> bool:
        return self._native.done()

    def result(self, timeout: float | None = None) -> tuple[int, Any]:
        """Waits for ``(status, result)`` (status see :class:`GoalStatus`)."""
        return self._native.result(timeout)

    def cancel(self) -> bool:
        return self._native.cancel()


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
        return ClientGoal(native)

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

    def server_is_ready(self) -> bool:
        return self._node._native.graph_has("act", self.name)

    def wait_for_server(self, timeout: float = 5.0) -> bool:
        return self._node._native.wait_for_graph("act", self.name, timeout)


class GoalHandle:
    """Server side goal (see :meth:`Node.action_server`)."""

    def __init__(self, native: Any) -> None:
        self._native = native

    @property
    def goal(self) -> Any:
        return self._native.goal

    @property
    def is_cancel_requested(self) -> bool:
        return self._native.is_cancel_requested

    @property
    def is_active(self) -> bool:
        return self._native.is_active

    def publish_feedback(self, feedback: Any) -> None:
        self._native.publish_feedback(feedback)

    def succeed(self, result: Any = None) -> None:
        self._native.succeed(result)

    def abort(self, result: Any = None) -> None:
        self._native.abort(result)

    def canceled(self, result: Any = None) -> None:
        self._native.canceled(result)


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


class TfBroadcaster:
    def __init__(self, native: Any) -> None:
        self._native = native

    def send_transform(self, transforms: Any) -> None:
        """Sends a ``geometry_msgs.TransformStamped`` or a list of them."""
        self._native.send_transform(transforms)


class _Logger:
    """Logger of a node: messages go to stderr and to the ``/log`` topic."""

    def __init__(self, native: Any) -> None:
        self._native = native

    def _log(self, level: int, msg: Any, *args: Any) -> None:
        text = str(msg) % args if args else str(msg)
        frame = inspect.currentframe()
        caller = frame.f_back.f_back if frame and frame.f_back else None
        self._native.log(level, text, caller.f_code.co_filename if caller else "", caller.f_lineno if caller else 0)

    def debug(self, msg: Any, *args: Any, **_: Any) -> None:
        self._log(logging.DEBUG, msg, *args)

    def info(self, msg: Any, *args: Any, **_: Any) -> None:
        self._log(logging.INFO, msg, *args)

    def warning(self, msg: Any, *args: Any, **_: Any) -> None:
        self._log(logging.WARNING, msg, *args)

    warn = warning

    def error(self, msg: Any, *args: Any, **_: Any) -> None:
        self._log(logging.ERROR, msg, *args)

    def fatal(self, msg: Any, *args: Any, **_: Any) -> None:
        self._log(logging.CRITICAL, msg, *args)


class _LogHandler(logging.Handler):
    """Routes the Python ``logging`` module to the node logger."""

    def __init__(self, native: Any) -> None:
        super().__init__()
        self._native = native

    def emit(self, record: logging.LogRecord) -> None:
        self._native.log(record.levelno, self.format(record), record.pathname, record.lineno)


class Node:
    """A node of the Bit-Bots stack.

    ``args`` defaults to ``sys.argv[1:]`` and understands the same options as Rust nodes
    (``--name``, ``--namespace``, ``--params-file``, ``-p name:=value``, ``--remap from:=to``,
    ``--use-sim-time true``, ``--log-level``).
    """

    def __init__(self, name: str, args: list[str] | None = None) -> None:
        self._native = _native.NativeNode(name, list(sys.argv[1:] if args is None else args))
        self.clock = Clock(self._native)
        self.log = _Logger(self._native)
        self._tf: TfBuffer | None = None
        self._tf_broadcaster: TfBroadcaster | None = None
        self._static_broadcaster: TfBroadcaster | None = None
        logging.getLogger().addHandler(_LogHandler(self._native))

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
        return self._native.create_subscription(topic, msg_type.TYPE_NAME, callback, q.depth, q.reliable, q.latched)  # type: ignore[attr-defined]

    def subscribe_raw(
        self, topic: str, callback: Callable[[bytes, dict[str, Any]], None], qos: Qos | int | None = None
    ) -> int:
        """Subscribes to encoded samples of any type (wildcards allowed). ``callback(data, info)``."""
        q = _qos(qos)
        return self._native.create_subscription(topic, None, callback, q.depth, q.reliable, q.latched, True)

    def timer(self, period: float, callback: Callable[[], None]) -> int:
        """Calls ``callback()`` every ``period`` seconds of clock time (simulation time aware)."""
        return self._native.create_timer(period, callback)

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

    def action_server(self, name: str, action_type: Any, execute: Callable[[GoalHandle], None]) -> None:
        """Serves an action. ``execute(goal_handle)`` runs in its own thread per goal and must call
        ``succeed``/``abort``/``canceled`` (otherwise the goal is aborted when it returns)."""
        self._native.create_action_server(name, action_type.TYPE_NAME, lambda native: execute(GoalHandle(native)))

    # ------------------------------------------------------------------ parameters

    def params(self, cls: type[T], prefix: str = "") -> ParamHandle[T]:
        """Declares the parameters of this node as dataclass ``cls`` (see :mod:`bitbots_core.params`)."""
        return ParamHandle(self, cls, prefix)

    def get_param(self, path: str, default: Any = None) -> Any:
        """Untyped value of a (declared) parameter of this node."""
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
        """Runs at most one queued callback. Returns whether one ran."""
        return self._native.spin_once(timeout)

    def spin(self, threads: int = 1) -> None:
        """Runs callbacks until Ctrl+C or :meth:`shutdown`. With ``threads > 1`` callbacks may run concurrently."""
        if threads <= 1:
            try:
                self._native.spin()
            except KeyboardInterrupt:
                pass
            return
        workers = [threading.Thread(target=self._spin_worker, daemon=True) for _ in range(threads - 1)]
        for w in workers:
            w.start()
        try:
            self._native.spin()
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    def _spin_worker(self) -> None:
        while not self._native.is_shutdown():
            self._native.spin_once(0.1)

    def spin_until_future_complete(self, future: Future[Any], timeout: float | None = None) -> None:
        """Spins until ``future`` is done (or the timeout elapsed, wall time)."""
        import time

        start = time.monotonic()
        while not future.done():
            if timeout is not None and time.monotonic() - start > timeout:
                return
            self._native.spin_once(0.05)

    def shutdown(self) -> None:
        self._native.shutdown()


def spin(node: Node, threads: int = 1) -> None:
    node.spin(threads)
