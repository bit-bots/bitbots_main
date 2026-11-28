#!/usr/bin/env python3
"""
Converts a ``generate_parameter_library`` definition (YAML) into Python parameter dataclasses for ``bitbots_core``.

Used to port packages from ROS 2: the generated source replaces the generated ``*_parameters.py`` module and is
committed with the package (edit it like any other source afterwards).

    python scripts/gpl_to_params.py <definition.yaml> [--root-class Params] > <package>/<module>.py

Nested groups become nested dataclasses (``Filter``, ``FilterCovariance``, ...). Bounds become ``min``/``max``,
``one_of`` becomes ``choices`` and ``read_only`` is kept. Validations without an equivalent (e.g. ``fixed_size``) are
noted in a comment.
"""

from __future__ import annotations

import argparse
import keyword
import sys

import yaml

TYPES = {
    "bool": "bool",
    "int": "int",
    "double": "float",
    "string": "str",
    "bool_array": "list[bool]",
    "int_array": "list[int]",
    "double_array": "list[float]",
    "string_array": "list[str]",
}
EMPTY = {"bool": False, "int": 0, "double": 0.0, "string": ""}


def is_param(node: object) -> bool:
    return isinstance(node, dict) and "type" in node and not isinstance(node["type"], dict)


def class_name(path: list[str]) -> str:
    return "".join(part.title().replace("_", "") for part in path)


def field_name(name: str) -> str:
    return f"{name}_" if keyword.iskeyword(name) else name


def convert(root: dict, root_class: str) -> str:
    classes: list[str] = []
    notes: list[str] = []

    def emit(path: list[str], group: dict, name: str) -> None:
        lines = ["@dataclass", f"class {name}:"]
        for key, value in group.items():
            if is_param(value):
                lines.append(param_line(path + [key], key, value))
            elif isinstance(value, dict):
                sub = class_name(path + [key])
                emit(path + [key], value, sub)
                lines.append(f"    {field_name(key)}: {sub} = field(default_factory={sub})")
        if len(lines) == 2:
            lines.append("    pass")
        classes.append("\n".join(lines))

    def param_line(path: list[str], key: str, spec: dict) -> str:
        kind = spec["type"]
        py_type = TYPES.get(kind, "object")
        default = spec.get("default_value", [] if kind.endswith("_array") else EMPTY.get(kind))
        if kind == "double" and isinstance(default, int) and not isinstance(default, bool):
            default = float(default)
        if kind == "double_array" and isinstance(default, list):
            default = [float(v) for v in default]
        args = [repr(default), repr(" ".join(str(spec.get("description", "")).split()))]
        for validation, value in (spec.get("validation") or {}).items():
            rule = validation.rstrip("<>")
            if rule in ("bounds", "element_bounds"):
                args += [f"min={value[0]!r}", f"max={value[1]!r}"]
            elif rule in ("gt_eq", "lower_bounds", "lower_element_bounds"):
                args.append(f"min={value[0] if isinstance(value, list) else value!r}")
            elif rule in ("lt_eq", "upper_bounds", "upper_element_bounds"):
                args.append(f"max={value[0] if isinstance(value, list) else value!r}")
            elif rule == "gt":
                # Strict bounds are not supported, the bound is inclusive
                args.append(f"min={value[0] if isinstance(value, list) else value!r}")
                notes.append(f"{'.'.join(path)}: gt{value} is an inclusive minimum")
            elif rule == "one_of":
                args.append(f"choices={value[0]!r}")
            else:
                notes.append(f"{'.'.join(path)}: validation {validation}{value} is not checked")
        if spec.get("read_only"):
            args.append("read_only=True")
        return f"    {field_name(key)}: {py_type} = param({', '.join(args)})"

    (namespace, group), *rest = root.items()
    if rest:
        raise SystemExit("Expected a single top level namespace")
    emit([], group, root_class)

    header = [
        f'"""Parameters (converted from the generate_parameter_library definition of `{namespace}`)."""',
        "",
        "from dataclasses import dataclass, field",
        "",
        "from bitbots_core import param",
    ]
    if notes:
        header += ["", "# Conversion notes:"] + [f"# - {n}" for n in notes]
    return "\n".join(header) + "\n\n\n" + "\n\n\n".join(classes) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("definition")
    parser.add_argument("--root-class", default="Params")
    args = parser.parse_args()
    with open(args.definition) as f:
        sys.stdout.write(convert(yaml.safe_load(f), args.root_class))


if __name__ == "__main__":
    main()
