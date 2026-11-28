#!/usr/bin/env python3
"""
Converts ROS 2 interface definitions (.msg/.srv/.action) into protobuf schemas for the Bit-Bots core stack.

This is a migration tool. The generated .proto files under ``src/bitbots_msgs/proto`` are the source of truth
afterwards and may be edited by hand. Re-running the tool overwrites the converted packages, so hand edits to
converted files must be re-applied (or the package removed from the conversion list).

Conventions of the conversion (mirrored by the Rust and Python code generators):

- Each interface becomes one ``.proto`` file ``<pkg>/<Name>.proto`` with ``package <pkg>;``.
- Services become a message with nested ``Request``/``Response`` messages, actions a message with nested
  ``Goal``/``Result``/``Feedback`` messages. The kind is stored in the ``(bitbots.kind)`` message option.
- Constants are stored as ``(bitbots.constant)`` message options.
- Fixed size arrays keep their length in ``(bitbots.fixed_len)``, default values in ``(bitbots.default_value)``.
- Types that have a Foxglove equivalent that visualization tools understand natively are replaced with it
  (see ``FOXGLOVE_REPLACEMENTS``).
"""

from __future__ import annotations

import argparse
import re
from dataclasses import dataclass, field
from pathlib import Path

PRIMITIVES = {
    "bool": "bool",
    "byte": "uint32",
    "char": "uint32",
    "int8": "sint32",
    "int16": "sint32",
    "int32": "sint32",
    "int64": "sint64",
    "uint8": "uint32",
    "uint16": "uint32",
    "uint32": "uint32",
    "uint64": "uint64",
    "float32": "float",
    "float64": "double",
    "string": "string",
    "wstring": "string",
}

# ROS types that are replaced by Foxglove schemas, which Foxglove/Lichtblick and our viser viz render natively
FOXGLOVE_REPLACEMENTS = {
    "sensor_msgs/Image": "foxglove.RawImage",
    "sensor_msgs/CompressedImage": "foxglove.CompressedImage",
    "sensor_msgs/CameraInfo": "foxglove.CameraCalibration",
    "sensor_msgs/PointCloud2": "foxglove.PointCloud",
    "visualization_msgs/Marker": "foxglove.SceneEntity",
    "visualization_msgs/MarkerArray": "foxglove.SceneUpdate",
    "tf2_msgs/TFMessage": "foxglove.FrameTransforms",
    "nav_msgs/OccupancyGrid": "foxglove.Grid",
}

# Standard interfaces that are converted in addition to everything referenced by our own interfaces
STANDARD_SEEDS = [
    "builtin_interfaces/Time",
    "builtin_interfaces/Duration",
    "std_msgs/Header",
    "std_msgs/Bool",
    "std_msgs/Char",
    "std_msgs/ColorRGBA",
    "std_msgs/Empty",
    "std_msgs/Float32",
    "std_msgs/Float64",
    "std_msgs/Int32",
    "std_msgs/Int64",
    "std_msgs/String",
    "std_msgs/UInt8",
    "geometry_msgs/Accel",
    "geometry_msgs/Point",
    "geometry_msgs/Point32",
    "geometry_msgs/PointStamped",
    "geometry_msgs/Polygon",
    "geometry_msgs/PolygonStamped",
    "geometry_msgs/Pose",
    "geometry_msgs/Pose2D",
    "geometry_msgs/PoseArray",
    "geometry_msgs/PoseStamped",
    "geometry_msgs/PoseWithCovariance",
    "geometry_msgs/PoseWithCovarianceStamped",
    "geometry_msgs/Quaternion",
    "geometry_msgs/Transform",
    "geometry_msgs/TransformStamped",
    "geometry_msgs/Twist",
    "geometry_msgs/TwistStamped",
    "geometry_msgs/TwistWithCovariance",
    "geometry_msgs/TwistWithCovarianceStamped",
    "geometry_msgs/Vector3",
    "geometry_msgs/Vector3Stamped",
    "geometry_msgs/Wrench",
    "geometry_msgs/WrenchStamped",
    "sensor_msgs/Imu",
    "sensor_msgs/JointState",
    "sensor_msgs/Joy",
    "sensor_msgs/BatteryState",
    "sensor_msgs/Temperature",
    "nav_msgs/Odometry",
    "nav_msgs/Path",
    "nav_msgs/MapMetaData",
    "std_srvs/Empty",
    "std_srvs/SetBool",
    "std_srvs/Trigger",
    "diagnostic_msgs/DiagnosticArray",
    "diagnostic_msgs/DiagnosticStatus",
    "diagnostic_msgs/KeyValue",
    "rosgraph_msgs/Clock",
]


@dataclass
class Field:
    ros_type: str
    name: str
    array: str | None  # None, "" (unbounded), "N" (fixed), "<=N" (bounded)
    default: str | None
    comment: list[str]


@dataclass
class Constant:
    ros_type: str
    name: str
    value: str
    comment: list[str]


@dataclass
class Section:
    fields: list[Field] = field(default_factory=list)
    constants: list[Constant] = field(default_factory=list)


@dataclass
class Interface:
    pkg: str
    name: str
    kind: str  # msg, srv, action
    sections: list[Section]
    comment: list[str]


LINE_RE = re.compile(r"^\s*(?P<type>[A-Za-z0-9_/]+(?:<=\d+)?)(?P<array>\[(?:<=)?\d*\])?\s+(?P<rest>.+)$")


def strip_comment(line: str) -> tuple[str, str | None]:
    # Strings may contain '#', but only when quoted
    in_quote = None
    for i, c in enumerate(line):
        if c in "\"'":
            in_quote = None if in_quote == c else (c if in_quote is None else in_quote)
        elif c == "#" and in_quote is None:
            return line[:i].rstrip(), line[i + 1 :].strip()
    return line.rstrip(), None


def parse_section(lines: list[str]) -> Section:
    section = Section()
    pending_comment: list[str] = []
    for raw in lines:
        body, comment = strip_comment(raw)
        if not body.strip():
            if comment is not None:
                pending_comment.append(comment)
            else:
                pending_comment = []
            continue
        m = LINE_RE.match(body)
        if not m:
            raise ValueError(f"Cannot parse line: {raw!r}")
        ros_type = re.sub(r"<=\d+$", "", m["type"])  # bounded strings
        array = None if m["array"] is None else m["array"][1:-1]
        rest = m["rest"].strip()
        comments = pending_comment + ([comment] if comment else [])
        pending_comment = []
        const = re.match(r"^([A-Z][A-Z0-9_]*)\s*=\s*(.+)$", rest)
        if const:
            section.constants.append(Constant(ros_type, const[1], const[2].strip(), comments))
            continue
        parts = rest.split(None, 1)
        section.fields.append(Field(ros_type, parts[0], array, parts[1].strip() if len(parts) > 1 else None, comments))
    return section


def parse_interface(path: Path, pkg: str) -> Interface:
    kind = path.suffix[1:]
    text = path.read_text().splitlines()
    chunks: list[list[str]] = [[]]
    for line in text:
        if line.strip() == "---":
            chunks.append([])
        else:
            chunks[-1].append(line)
    # Leading comment block (before the first definition) is used as message documentation
    lead = []
    for line in chunks[0]:
        s = line.strip()
        if s.startswith("#"):
            lead.append(s[1:].strip())
        elif s:
            break
        else:
            break
    return Interface(pkg, path.stem, kind, [parse_section(c) for c in chunks], lead)


def resolve_type(ros_type: str, pkg: str) -> tuple[str, str | None]:
    """Returns the protobuf type and the ``pkg/Name`` dependency (if any)."""
    if ros_type in PRIMITIVES:
        return PRIMITIVES[ros_type], None
    if ros_type == "time":
        ros_type = "builtin_interfaces/Time"
    if ros_type == "duration":
        ros_type = "builtin_interfaces/Duration"
    if ros_type == "Header":
        ros_type = "std_msgs/Header"
    if "/" not in ros_type:
        ros_type = f"{pkg}/{ros_type}"
    ros_type = ros_type.replace("/msg/", "/")
    if ros_type in FOXGLOVE_REPLACEMENTS:
        return FOXGLOVE_REPLACEMENTS[ros_type], "foxglove"
    dep_pkg, name = ros_type.split("/")
    return f"{dep_pkg}.{name}", ros_type


def proto_literal(value: str, ros_type: str) -> str:
    value = value.strip()
    if ros_type in ("string", "wstring"):
        if value[:1] in "\"'":
            value = value[1:-1]
        return '"' + value.replace("\\", "\\\\").replace('"', '\\"') + '"'
    return value


def constant_option(c: Constant) -> str:
    if c.ros_type in ("string", "wstring"):
        v = f"string_value: {proto_literal(c.value, c.ros_type)}"
    elif c.ros_type == "bool":
        v = f"bool_value: {'true' if c.value.lower() in ('true', '1') else 'false'}"
    elif c.ros_type in ("float32", "float64"):
        v = f"double_value: {c.value}"
    else:
        v = f"int_value: {c.value}"
    proto_type = PRIMITIVES.get(c.ros_type, "sint64")
    return f'option (bitbots.constant) = {{name: "{c.name}" {v} proto_type: "{proto_type}"}};'


def render_comment(lines: list[str], indent: str) -> list[str]:
    return [f"{indent}// {line}".rstrip() for line in lines]


def render_message(name: str, section: Section, pkg: str, indent: str, kind: str | None, deps: set[str]) -> list[str]:
    out = [f"{indent}message {name} {{"]
    inner = indent + "  "
    if kind:
        out.append(f"{inner}option (bitbots.kind) = {kind};")
    for c in section.constants:
        out += render_comment(c.comment, inner)
        out.append(inner + constant_option(c))
    for i, f in enumerate(section.fields, start=1):
        proto_type, dep = resolve_type(f.ros_type, pkg)
        if dep:
            deps.add(dep)
        opts = []
        if f.array is not None:
            if f.ros_type in ("uint8", "byte"):
                proto_type = "bytes"
            else:
                proto_type = f"repeated {proto_type}"
            if f.array and not f.array.startswith("<="):
                opts.append(f"(bitbots.fixed_len) = {f.array}")
        if f.default is not None:
            default_text = f.default.replace("\\", "\\\\").replace('"', '\\"')
            opts.append(f'(bitbots.default_value) = "{default_text}"')
        out += render_comment(f.comment, inner)
        opt_str = f" [{', '.join(opts)}]" if opts else ""
        out.append(f"{inner}{proto_type} {f.name} = {i}{opt_str};")
    out.append(f"{indent}}}")
    return out


def render_interface(iface: Interface) -> tuple[str, set[str]]:
    deps: set[str] = set()
    if iface.kind == "msg":
        body = render_message(iface.name, iface.sections[0], iface.pkg, "", None, deps)
    else:
        names = ["Request", "Response"] if iface.kind == "srv" else ["Goal", "Result", "Feedback"]
        kind = "SERVICE" if iface.kind == "srv" else "ACTION"
        body = [f"message {iface.name} {{", f"  option (bitbots.kind) = {kind};"]
        for sub_name, section in zip(names, iface.sections, strict=True):
            body += render_message(sub_name, section, iface.pkg, "  ", None, deps)
        body.append("}")
    imports = set()
    if any("(bitbots." in line for line in body):
        imports.add('import "bitbots/options.proto";')
    for dep in deps:
        if dep == "foxglove":
            continue
        imports.add(f'import "{dep}.proto";')
    for ros_type in FOXGLOVE_REPLACEMENTS.values():
        if any(ros_type in line for line in body):
            imports.add(f'import "foxglove/{ros_type.split(".")[1]}.proto";')
    header = [
        "// Converted from the ROS 2 interface definition by scripts/migration/msg2proto.py",
        "",
        'syntax = "proto3";',
        "",
        f"package {iface.pkg};",
        "",
        *sorted(imports),
        "",
        *render_comment(iface.comment, ""),
    ]
    return "\n".join(header + body) + "\n", {d for d in deps if d != "foxglove"}


def find_interface(ros_type: str, search_dirs: list[Path]) -> Path:
    pkg, name = ros_type.split("/")
    for base in search_dirs:
        for sub in ("msg", "srv", "action"):
            for ext in ("msg", "srv", "action"):
                p = base / pkg / sub / f"{name}.{ext}"
                if p.exists():
                    return p
    raise FileNotFoundError(ros_type)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--ros-share", type=Path, help="Share directory of the ROS installation (standard msgs)")
    args = parser.parse_args()

    ws: Path = args.workspace
    out_dir = ws / "src" / "bitbots_msgs" / "proto"
    ros_share = args.ros_share or ws / ".pixi" / "envs" / "default" / "share"

    # Our own interface packages: package name -> package directory
    own_packages: dict[str, Path] = {}
    for pkg_xml in (ws / "src").rglob("package.xml"):
        pkg_dir = pkg_xml.parent
        if any(p in pkg_dir.parts for p in ("zed-ros2-wrapper", "zed-ros2-interfaces", "livelybot_hardware_sdk")):
            continue
        if any((pkg_dir / sub).is_dir() for sub in ("msg", "srv", "action")):
            m = re.search(r"<name>(.+?)</name>", pkg_xml.read_text())
            if m and not m[1].startswith("test_"):
                own_packages[m[1]] = pkg_dir

    queue: list[Path] = []
    for pkg, pkg_dir in own_packages.items():
        for sub in ("msg", "srv", "action"):
            queue += sorted((pkg_dir / sub).glob(f"*.{sub}"))
    seeds = list(STANDARD_SEEDS)
    done: set[str] = set()
    search_dirs = [ros_share]

    def pkg_of(path: Path) -> str:
        for pkg, pkg_dir in own_packages.items():
            if pkg_dir in path.parents:
                return pkg
        return path.parent.parent.name

    while queue or seeds:
        path = queue.pop(0) if queue else find_interface(seeds.pop(0), search_dirs)
        pkg = pkg_of(path)
        key = f"{pkg}/{path.stem}"
        if key in done:
            continue
        done.add(key)
        iface = parse_interface(path, pkg)
        text, deps = render_interface(iface)
        target = out_dir / pkg / f"{iface.name}.proto"
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text)
        for dep in deps:
            if dep not in done:
                dep_pkg = dep.split("/")[0]
                if dep_pkg in own_packages:
                    queue.append(find_interface(dep, [own_packages[dep_pkg].parent]))
                else:
                    seeds.append(dep)
    print(f"Converted {len(done)} interfaces into {out_dir}")


if __name__ == "__main__":
    main()
