#!/usr/bin/env python3
"""
Generates the Python modules and type stubs for the message bindings.

The message classes themselves are implemented in Rust (pyo3, see ``bitbots_msgs/src/py.rs`` and ``build.rs``)
and live in the extension module ``bitbots_core._native.msgs``. This script writes for every protobuf package

- ``bitbots_core/msgs/<package>.py``: an importable module re-exporting the native classes, and
- ``bitbots_core/msgs/<package>.pyi``: precise type stubs (fields, constructors, constants, nested types, docs).

Usage: ``gen_stubs.py [--out <dir>]`` (run through ``pixi run msgs``).
"""

from __future__ import annotations

import argparse
import importlib
import keyword
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from google.protobuf import descriptor_pb2 as d

HERE = Path(__file__).resolve().parent
PROTO_DIR = HERE.parent / "proto"
DEFAULT_OUT = HERE.parents[1] / "bitbots_core" / "bitbots_core_py" / "python" / "bitbots_core" / "msgs"

F = d.FieldDescriptorProto
KEEP_GOOGLE = {"google.protobuf.Timestamp", "google.protobuf.Duration"}
PY_SCALAR = {
    F.TYPE_DOUBLE: "float",
    F.TYPE_FLOAT: "float",
    F.TYPE_BOOL: "bool",
    F.TYPE_STRING: "str",
    F.TYPE_BYTES: "bytes",
}


def module_name(package: str) -> str:
    return package.replace(".", "_")


def py_ident(name: str) -> str:
    return f"{name}_" if keyword.iskeyword(name) else name


class StubWriter:
    def __init__(self, package: str, comments: dict[tuple[int, ...], str], options) -> None:
        self.package = package
        self.comments = comments
        self.options = options
        self.imports: set[str] = set()
        self.lines: list[str] = []

    def doc(self, path: tuple[int, ...], indent: str) -> None:
        text = self.comments.get(path)
        if not text:
            return
        text = text.strip().replace('"""', "'''").replace("\\", "\\\\")
        lines = text.splitlines()
        if len(lines) == 1:
            self.lines.append(f'{indent}"""{lines[0].strip()}"""')
        else:
            self.lines.append(f'{indent}"""')
            self.lines += [f"{indent}{line.rstrip()}".rstrip() for line in lines]
            self.lines.append(f'{indent}"""')

    def type_ref(self, type_name: str) -> str:
        name = type_name.lstrip(".")
        if name.startswith(self.package + "."):
            return name[len(self.package) + 1 :]
        parts = name.split(".")
        pkg_parts = []
        for p in parts:
            if p[:1].islower():
                pkg_parts.append(p)
            else:
                break
        mod = module_name(".".join(pkg_parts))
        self.imports.add(mod)
        return f"_{mod}." + ".".join(parts[len(pkg_parts) :])

    def field_types(self, field: d.FieldDescriptorProto) -> tuple[str, str]:
        """Returns (getter type, setter type)."""
        optional = field.proto3_optional
        if field.type == F.TYPE_MESSAGE:
            elem = self.type_ref(field.type_name)
        elif field.type == F.TYPE_ENUM:
            elem = "int"
        else:
            elem = PY_SCALAR.get(field.type, "int")
        if field.label == F.LABEL_REPEATED:
            return f"RepeatedField[{elem}]", f"Iterable[{elem}]"
        setter = elem
        if field.type == F.TYPE_BYTES:
            setter = "bytes | bytearray | memoryview"
        if field.type == F.TYPE_DOUBLE or field.type == F.TYPE_FLOAT:
            setter = "float | int"
        if optional:
            return f"{elem} | None", f"{setter} | None"
        return elem, setter

    def enum(self, enum: d.EnumDescriptorProto, indent: str, path: tuple[int, ...]) -> None:
        self.lines.append(f"{indent}class {enum.name}(IntEnum):")
        self.doc(path, indent + "    ")
        for v in enum.value:
            self.lines.append(f"{indent}    {py_ident(v.name)} = {v.number}")

    def message(self, msg: d.DescriptorProto, full: str, indent: str, path: tuple[int, ...]) -> None:
        i2 = indent + "    "
        kind = msg.options.Extensions[self.options.kind] if msg.options.HasExtension(self.options.kind) else 0
        if kind:
            self.lines.append(f"{indent}class {msg.name}:")
            self.doc(path, i2)
            self.lines.append(f"{i2}TYPE_NAME: ClassVar[str]")
            self.lines.append(f"{i2}KIND: ClassVar[Literal[{'service' if kind == 1 else 'action'!r}]]")
            for j, nested in enumerate(msg.nested_type):
                self.lines.append("")
                self.message(nested, f"{full}.{nested.name}", i2, (*path, 3, j))
            return

        self.lines.append(f"{indent}class {msg.name}(Message):")
        self.doc(path, i2)
        self.lines.append(f"{i2}TYPE_NAME: ClassVar[str]")
        for c in msg.options.Extensions[self.options.constant]:
            which = c.WhichOneof("value")
            ann = {"int_value": "int", "double_value": "float", "string_value": "str", "bool_value": "bool"}.get(
                which or "", "int"
            )
            self.lines.append(f"{i2}{py_ident(c.name)}: ClassVar[{ann}] = {getattr(c, which) if which else 0!r}")
        for j, enum in enumerate(msg.enum_type):
            self.lines.append("")
            self.enum(enum, i2, (*path, 4, j))
        for j, nested in enumerate(msg.nested_type):
            if nested.options.map_entry:
                continue
            self.lines.append("")
            self.message(nested, f"{full}.{nested.name}", i2, (*path, 3, j))

        fields = [(j, f) for j, f in enumerate(msg.field) if not (f.HasField("oneof_index") and not f.proto3_optional)]
        # Constructor (keyword only)
        self.lines.append("")
        args = []
        for _, f in fields:
            _, setter = self.field_types(f)
            args.append(f"{py_ident(f.name)}: {setter} = ...")
        sig = ", ".join(["self", "*", *args]) if args else "self"
        self.lines.append(f"{i2}def __init__({sig}) -> None: ...")
        replace_sig = ", ".join(["self", "*", *args]) if args else "self"
        self.lines.append(f"{i2}def replace({replace_sig}) -> Self:")
        self.lines.append(f'{i2}    """Returns a copy with the given fields replaced."""')
        self.lines.append(f"{i2}    ...")
        # Fields as properties (getter returns write-through views)
        for j, f in fields:
            getter, setter = self.field_types(f)
            name = py_ident(f.name)
            self.lines.append(f"{i2}@property")
            self.lines.append(f"{i2}def {name}(self) -> {getter}:")
            self.doc((*path, 2, j), i2 + "    ")
            self.lines.append(f"{i2}    ...")
            self.lines.append(f"{i2}@{name}.setter")
            self.lines.append(f"{i2}def {name}(self, value: {setter}) -> None: ...")


def build_fds(tmp: Path) -> tuple[d.FileDescriptorSet, object]:
    protos = sorted(str(p.relative_to(PROTO_DIR)) for p in PROTO_DIR.rglob("*.proto"))
    include = Path(os.environ.get("CONDA_PREFIX", sys.prefix)) / "include"
    fds_path = tmp / "all.fds"
    subprocess.run(
        ["protoc", f"-I{PROTO_DIR}", f"-I{include}", "--include_imports", "--include_source_info"]
        + [f"--descriptor_set_out={fds_path}", f"--python_out={tmp}", *protos],
        check=True,
    )
    sys.path.insert(0, str(tmp))
    options = importlib.import_module("bitbots.options_pb2")
    return d.FileDescriptorSet.FromString(fds_path.read_bytes()), options


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        fds, options = build_fds(Path(tmp))

    writers: dict[str, StubWriter] = {}
    names: dict[str, list[str]] = {}
    for file in fds.file:
        package = file.package
        if package == "bitbots":
            continue
        messages = [
            (i, m)
            for i, m in enumerate(file.message_type)
            if package != "google.protobuf" or f"{package}.{m.name}" in KEEP_GOOGLE
        ]
        if not messages:
            continue
        mod = module_name(package)
        comments = {
            tuple(loc.path): loc.leading_comments or loc.trailing_comments for loc in file.source_code_info.location
        }
        writer = writers.setdefault(mod, StubWriter(package, {}, options))
        writer.comments = comments
        for i, msg in messages:
            writer.lines += ["", ""]
            writer.message(msg, f"{package}.{msg.name}", "", (4, i))
            names.setdefault(mod, []).append(msg.name)

    out: Path = args.out
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    for mod, writer in sorted(writers.items()):
        exported = sorted(names[mod])
        (out / f"{mod}.py").write_text(
            "# Generated by bitbots_msgs/codegen/gen_stubs.py. Do not edit.\n"
            f'"""Messages of the ``{writer.package}`` package (implemented in Rust)."""\n\n'
            f"from bitbots_core._native import msgs as _native\n\n_m = _native.{mod}\n"
            + "".join(f"{n} = _m.{n}\n" for n in exported)
            + f"\n__all__ = {exported!r}\n"
        )
        header = [
            "# Generated by bitbots_msgs/codegen/gen_stubs.py. Do not edit.",
            "# ruff: noqa",
            "from collections.abc import Iterable",
            "from enum import IntEnum",
            "from typing import ClassVar, Literal, Self",
            "",
            "from . import Message, RepeatedField",
        ]
        header += [f"from . import {imp} as _{imp}" for imp in sorted(writer.imports - {mod})]
        (out / f"{mod}.pyi").write_text("\n".join(header + writer.lines) + "\n")

    packages = sorted(writers)
    (out / "__init__.py").write_text(
        "# Generated by bitbots_msgs/codegen/gen_stubs.py. Do not edit.\n"
        '"""\nTyped message classes of the Bit-Bots stack, implemented in Rust and generated from the protobuf\n'
        "schemas in ``bitbots_msgs/proto``.\n\n"
        "Messages can be constructed with keyword arguments (``Pose(position=Point(x=1.0))``), copied with\n"
        "modifications (``msg.replace(x=2.0)``) and mutated in place (``msg.pose.position.x = 1.0``):\n"
        "nested fields and lists are write-through views into the Rust struct.\n"
        '"""\n\n'
        "from collections.abc import MutableSequence\n"
        "from typing import Any\n\n"
        "from bitbots_core._native import msgs as _native\n\n"
        "RepeatedField = _native.RepeatedField\n"
        "# Lists of messages support the sequence protocol, so they count as sequences (e.g. for type checks)\n"
        "MutableSequence.register(RepeatedField)\n"
        "get_type = _native.get_type\n"
        "\n\ndef _load(type_name: str, data: bytes) -> Any:\n"
        '    """Restores a pickled message."""\n'
        "    return _native._load(type_name, data)\n\n\n"
        f"PACKAGES: tuple[str, ...] = {tuple(packages)!r}\n\n\n"
        "class Message:\n"
        '    """Common interface of all message classes (for typing only, messages do not inherit from it)."""\n\n'
        "    TYPE_NAME: str\n\n"
        "\n"
        "def is_message(obj: Any) -> bool:\n"
        '    """Whether ``obj`` is an instance of a generated message class."""\n'
        '    return hasattr(type(obj), "TYPE_NAME") and hasattr(obj, "serialize")\n'
    )
    (out / "__init__.pyi").write_text(
        "# Generated by bitbots_msgs/codegen/gen_stubs.py. Do not edit.\n"
        "from collections.abc import Iterable, Iterator\n"
        "from typing import Any, Generic, Self, SupportsIndex, TypeVar, overload\n\n"
        "T = TypeVar('T')\n\n"
        "PACKAGES: tuple[str, ...]\n\n"
        "class Message:\n"
        "    TYPE_NAME: str\n"
        "    def serialize(self) -> bytes:\n"
        '        """Encodes the message in the protobuf wire format."""\n'
        "        ...\n"
        "    @classmethod\n"
        "    def deserialize(cls, data: bytes | bytearray | memoryview) -> Self: ...\n"
        "    def copy(self) -> Self:\n"
        '        """Returns an independent deep copy."""\n'
        "        ...\n"
        "    def __copy__(self) -> Self: ...\n"
        "    def __deepcopy__(self, memo: Any) -> Self: ...\n"
        "    def _stamp_ns(self) -> int | None: ...\n\n"
        "class RepeatedField(Generic[T]):\n"
        '    """Write-through list view of a repeated message field."""\n\n'
        "    def __len__(self) -> int: ...\n"
        "    @overload\n"
        "    def __getitem__(self, index: SupportsIndex) -> T: ...\n"
        "    @overload\n"
        "    def __getitem__(self, index: slice) -> list[T]: ...\n"
        "    @overload\n"
        "    def __setitem__(self, index: SupportsIndex, value: T) -> None: ...\n"
        "    @overload\n"
        "    def __setitem__(self, index: slice, value: Iterable[T]) -> None: ...\n"
        "    def __delitem__(self, index: SupportsIndex) -> None: ...\n"
        "    def __iter__(self) -> Iterator[T]: ...\n"
        "    def append(self, value: T) -> None: ...\n"
        "    def extend(self, values: Iterable[T]) -> None: ...\n"
        "    def insert(self, index: SupportsIndex, value: T) -> None: ...\n"
        "    def pop(self, index: SupportsIndex = -1) -> T: ...\n"
        "    def clear(self) -> None: ...\n"
        "    def to_list(self) -> list[T]: ...\n"
        "    def index(self, value: T, start: int = 0, stop: int | None = None) -> int: ...\n"
        "    def count(self, value: T) -> int: ...\n"
        "    def __contains__(self, value: object) -> bool: ...\n"
        "    def __reversed__(self) -> Iterator[T]: ...\n"
        "    def __add__(self, other: Iterable[T]) -> list[T]: ...\n"
        "    def __radd__(self, other: Iterable[T]) -> list[T]: ...\n\n"
        "def get_type(type_name: str) -> type[Any]:\n"
        '    """Resolves a protobuf type name (e.g. ``geometry_msgs.Pose``) to its message class."""\n'
        "    ...\n\n"
        "def is_message(obj: Any) -> bool: ...\n"
    )
    print(f"Generated {len(writers)} message modules with stubs into {out}")


if __name__ == "__main__":
    main()
