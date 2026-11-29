"""
Statically declared parameters for Python nodes.

Parameters are declared as (nested) dataclasses. Fields carry their description and constraints:

.. code-block:: python

    @dataclass
    class Scoring:
        factor: float = param(0.5, "Weight of the line measurements", min=0.0, max=1.0)

    @dataclass
    class Config:
        rate: float = param(25.0, "Filter rate in Hz", min=1.0, read_only=True)
        map_frame: str = param("map", "Frame of the map")
        scoring: Scoring = field(default_factory=Scoring)

    config = node.params(Config)      # ParamHandle[Config]
    config.value.scoring.factor       # always the current values
    config.on_change(lambda c: ...)   # called by spin after a reconfiguration

Values come from the defaults, parameter files, overrides and runtime updates, exactly like Rust nodes.
"""

from __future__ import annotations

import dataclasses
import json
import types
import typing
from collections.abc import Callable
from typing import Any, Generic, TypeVar, get_args, get_origin, get_type_hints

T = TypeVar("T")

_META_KEY = "bitbots_param"


def param(
    default: Any = dataclasses.MISSING,
    description: str = "",
    *,
    min: float | None = None,  # noqa: A002
    max: float | None = None,  # noqa: A002
    choices: list[Any] | None = None,
    read_only: bool = False,
) -> Any:
    """Declares a parameter field of a dataclass."""
    meta = {
        _META_KEY: {
            "description": description,
            "min": min,
            "max": max,
            "choices": choices or [],
            "read_only": read_only,
        }
    }
    if isinstance(default, list | dict):
        return dataclasses.field(default_factory=lambda d=default: json.loads(json.dumps(d)), metadata=meta)
    return dataclasses.field(default=default, metadata=meta)


def _kind(tp: Any) -> str:
    origin = get_origin(tp)
    if origin in (list, typing.List):  # noqa: UP006
        (item,) = get_args(tp) or (Any,)
        inner = _kind(item)
        return f"{inner}_array" if inner in ("bool", "int", "double", "string") else "any"
    if origin in (typing.Union, types.UnionType):
        args = [a for a in get_args(tp) if a is not type(None)]
        return _kind(args[0]) if len(args) == 1 else "any"
    if tp is bool:
        return "bool"
    if tp is int:
        return "int"
    if tp is float:
        return "double"
    if tp is str:
        return "string"
    return "any"


def _defaults(cls: type) -> Any:
    return cls()


def describe(cls: type, prefix: str = "") -> list[dict[str, Any]]:
    """Parameter descriptors of a dataclass (same format as the Rust ``ParamDescriptor``)."""
    out: list[dict[str, Any]] = []
    hints = get_type_hints(cls)
    defaults = _defaults(cls)
    for f in dataclasses.fields(cls):
        path = f"{prefix}.{f.name}" if prefix else f.name
        tp = hints[f.name]
        if dataclasses.is_dataclass(tp):
            out += describe(tp, path)  # type: ignore[arg-type]
            continue
        meta = f.metadata.get(_META_KEY, {})
        d: dict[str, Any] = {
            "path": path,
            "kind": _kind(tp),
            "description": meta.get("description", ""),
            "default": getattr(defaults, f.name),
            "read_only": meta.get("read_only", False),
        }
        for key in ("min", "max"):
            if meta.get(key) is not None:
                d[key] = float(meta[key])
        if meta.get("choices"):
            d["choices"] = meta["choices"]
        out.append(d)
    return out


def to_tree(obj: Any) -> Any:
    if dataclasses.is_dataclass(obj):
        return {f.name: to_tree(getattr(obj, f.name)) for f in dataclasses.fields(obj)}
    return obj


def from_tree(cls: type[T], tree: Any) -> T:
    """Builds the dataclass from a value tree (missing values keep their defaults)."""
    hints = get_type_hints(cls)
    kwargs = {}
    for f in dataclasses.fields(cls):  # type: ignore[arg-type]
        if not isinstance(tree, dict) or f.name not in tree:
            continue
        tp = hints[f.name]
        value = tree[f.name]
        if dataclasses.is_dataclass(tp):
            value = from_tree(tp, value)  # type: ignore[arg-type]
        elif tp is float and isinstance(value, int):
            value = float(value)
        kwargs[f.name] = value
    return cls(**kwargs)


class ParamHandle(Generic[T]):
    """Typed, live view of the parameters of a node."""

    def __init__(self, node: Any, cls: type[T], prefix: str) -> None:
        self._node = node
        self._cls = cls
        self._prefix = prefix
        self._callbacks: list[Callable[[T], None]] = []
        tree = node._native.declare_params(
            prefix, json.dumps(describe(cls)), json.dumps(to_tree(cls())), self._on_change
        )
        self._value: T = from_tree(cls, json.loads(tree))

    @property
    def value(self) -> T:
        """Current parameters (replaced as a whole on every change)."""
        return self._value

    def on_change(self, callback: Callable[[T], None]) -> None:
        """Registers a callback that is called by ``spin`` after the parameters changed."""
        self._callbacks.append(callback)

    def set(self, path: str, value: Any) -> None:
        """Sets a parameter (validated like external updates). Raises ``ValueError`` if rejected."""
        full = f"{self._prefix}.{path}" if self._prefix else path
        results = json.loads(self._node._native.set_params(json.dumps({full: value})))
        if results.get(full):
            raise ValueError(f"Cannot set {full}: {results[full]}")

    def _on_change(self, tree_json: str) -> None:
        self._value = from_tree(self._cls, json.loads(tree_json))
        for cb in self._callbacks:
            cb(self._value)


class RemoteParams:
    """Parameters of another node or the global blackboard (``/parameter_blackboard``)."""

    def __init__(self, node: Any, target: str) -> None:
        self._node = node
        self.target = target

    def _query(self, op: str, request: Any, timeout: float = 5.0) -> Any:
        return json.loads(self._node._native.remote_params(self.target, op, json.dumps(request), timeout))

    def get(self, path: str, default: Any = dataclasses.MISSING) -> Any:
        """Value (or subtree as dict) at a dotted path."""
        values = self._query("get", {"paths": [path]}).get("values", {})
        if path not in values:
            if default is not dataclasses.MISSING:
                return default
            raise KeyError(f"{path} does not exist on {self.target}")
        return values[path]

    def get_many(self, paths: list[str]) -> dict[str, Any]:
        """Values (or subtrees as dicts) at dotted paths; ``None`` for paths that do not exist."""
        values = self._query("get", {"paths": paths}).get("values", {})
        return {path: values.get(path) for path in paths}

    def get_params(self, cls: type[T], prefix: str) -> T:
        """Subtree as dataclass."""
        return from_tree(cls, self.get(prefix))

    def tree(self) -> dict[str, Any]:
        return self._query("list", None).get("values", {})

    def descriptors(self) -> list[dict[str, Any]]:
        return self._query("list", None).get("descriptors", [])

    def set(self, path: str, value: Any) -> None:
        results = self._query("set", {"values": {path: value}}).get("results", {})
        if results.get(path):
            raise ValueError(f"Cannot set {path} on {self.target}: {results[path]}")

    def on_change(self, callback: Callable[[dict[str, Any]], None]) -> None:
        """``callback(changed_values)`` is called by ``spin`` whenever values of the target change."""
        self._node._native.subscribe_param_events(
            self.target, lambda text: callback(json.loads(text).get("values", {}))
        )
