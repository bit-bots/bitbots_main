"""Utilities for generating the MuJoCo world XML with a configurable field and robot setup.

The ``kid_field.xml`` template provides the base physics options, lighting, skybox,
ball, and robot model attachment. ``generate_world_xml`` populates the pitch plane,
visual-only field-line mesh (generated via ``soccer_field_map_generator`` from the
field's ``map_generator.yaml`` when present), sized goal frames, and per-robot
``<frame>`` placements from the field configuration in ``bitbots_parameter_blackboard``.

Note: This module is imported directly by ``mujoco_simulation.launch.py``. Keep
its imports lightweight to avoid slowing down launch startup; put helpers that
need heavier dependencies (such as ``mujoco`` or ``game_controller``) in
``game_setup.py`` instead.
"""

import hashlib
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from PIL import Image, ImageDraw, ImageFont
from soccer_field_map_generator.generator import load_config_file
from soccer_field_map_generator.mesh import write_line_mesh_obj

# Clearance from the borders of each half and midfield.
BORDER_CLEARANCE = 0.5

# Yaw (rotation about z) to make a robot face inward towards the field center.
# A robot on the negative-y sideline faces +y; on the positive-y sideline it faces -y.
FACING_YAW = 1.57

# Role assigned to a robot based on its position within a team (0-based). A team
# has at most 3 offense, 3 defense and 1 goalie players (7 players total). Roles
# are filled in this fixed order, and the position_number within each of the
# offense/defense groups is assigned in the order the robots appear (0, 1, 2).
TEAM_ROLE_ORDER = ["offense", "goalie", "defense", "defense", "defense", "offense", "offense"]

# Default team ID for the first team. Additional teams increment from here.
BASE_TEAM_ID = 6

# RGB color palettes for teams and goalies.
DEFAULT_TEAM_COLORS: list[tuple[int, int, int]] = [
    (0, 70, 200),  # Team 0: Blue
    (200, 30, 30),  # Team 1: Red
]

DEFAULT_GOALIE_COLORS: list[tuple[int, int, int]] = [
    (230, 190, 20),  # Goalie 0: Yellow
    (30, 180, 60),  # Goalie 1: Green
]

# Per-user temporary directories where generated jersey textures and field line meshes are cached.
JERSEY_CACHE_DIR: Path = Path(tempfile.gettempdir()) / f"bitbots_mujoco_sim_jerseys_{os.getuid()}"
FIELD_MESH_CACHE_DIR: Path = Path(tempfile.gettempdir()) / f"bitbots_mujoco_sim_field_meshes_{os.getuid()}"

# Height offset (meters) for visual-only field line mesh above z=0 to avoid z-fighting with the pitch plane.
FIELD_LINE_MESH_Z = 0.001

# Default goal crossbar heights (meters) when a field config does not specify field.goal.height.
SMALL_GOAL_HEIGHT = 1.25
LARGE_GOAL_HEIGHT = 1.80
LARGE_GOAL_WIDTH_THRESHOLD = 2.20
GOAL_POST_RADIUS = 0.05

# MuJoCo geom group of the semi-transparent goal nets. It is visible by default and not used by
# other geoms, so that renderers which ignore transparency can hide the nets.
GOAL_NET_GEOM_GROUP = 1

# Robot model names and their corresponding MuJoCo XML files under xml/.
PIPLUS_MODEL = "piplus"
PIPLUS_XML = "pi_plus.xml"
PIPLUS_SIMPLE_MODEL = "piplus_simple"
PIPLUS_SIMPLE_XML = "pi_plus_simple.xml"
# Lightweight capsule robot model name used in kinematic MuJoCo mode when full meshes are not needed.
KINEMATIC_CAPSULE_MODEL = "kinematic_capsule"
KINEMATIC_CAPSULE_XML = "kinematic_robot.xml"
ROBOT_MODEL_XMLS: dict[str, str] = {
    PIPLUS_MODEL: PIPLUS_XML,
    PIPLUS_SIMPLE_MODEL: PIPLUS_SIMPLE_XML,
    KINEMATIC_CAPSULE_MODEL: KINEMATIC_CAPSULE_XML,
}


@dataclass(frozen=True)
class FieldConfig:
    """Physical field dimensions and optional map_generator.yaml path loaded from bitbots_parameter_blackboard."""

    name: str
    length: float
    width: float
    padding: float
    goal_width: float
    goal_depth: float
    goal_height: float
    map_generator_config_path: Path | None = None


def load_field_config(field_name: str, blackboard_share: str | Path | None = None) -> FieldConfig:
    """Load field dimensions and optional map_generator.yaml path from bitbots_parameter_blackboard."""
    share_dir = Path(
        blackboard_share
        if blackboard_share is not None
        else get_package_share_directory("bitbots_parameter_blackboard")
    )
    field_dir = share_dir / "config" / "fields" / field_name
    config_path = field_dir / "config.yaml"
    if not config_path.is_file():
        raise FileNotFoundError(f"Field configuration '{config_path}' not found for field '{field_name}'.")

    with open(config_path) as config_file:
        raw = yaml.safe_load(config_file)

    field_params = raw["parameter_blackboard"]["ros__parameters"]["field"]
    size = field_params["size"]
    goal = field_params["goal"]
    length = float(size["x"])
    width = float(size["y"])
    padding = float(size["padding"])
    goal_width = float(goal["width"])
    goal_depth = float(goal["depth"])
    default_height = LARGE_GOAL_HEIGHT if goal_width >= LARGE_GOAL_WIDTH_THRESHOLD else SMALL_GOAL_HEIGHT
    goal_height = float(goal.get("height", default_height))

    if length <= 0.0 or width <= 0.0 or padding < 0.0:
        raise ValueError(f"Invalid field size for '{field_name}': length={length}, width={width}, padding={padding}")
    if goal_width <= 0.0 or goal_depth <= 0.0 or goal_height <= 0.0:
        raise ValueError(
            f"Invalid goal dimensions for '{field_name}': width={goal_width}, depth={goal_depth}, height={goal_height}"
        )

    map_generator_path = field_dir / "map_generator.yaml"
    return FieldConfig(
        name=field_name,
        length=length,
        width=width,
        padding=padding,
        goal_width=goal_width,
        goal_depth=goal_depth,
        goal_height=goal_height,
        map_generator_config_path=map_generator_path if map_generator_path.is_file() else None,
    )


def generate_field_lines_mesh(
    map_generator_config_path: Path,
    field_name: str,
    cache_dir: Path = FIELD_MESH_CACHE_DIR,
    z_height: float = FIELD_LINE_MESH_Z,
    *,
    include_goal_back: bool = False,
) -> Path:
    """Generate a cached analytical OBJ field-line mesh using soccer_field_map_generator.

    By default omits ``goal_back`` lines so the simulated turf does not display
    localization-only markings behind the goals.
    """
    hasher = hashlib.sha256(map_generator_config_path.read_bytes())
    hasher.update(f"|z={z_height:.6f}|goal_back={int(include_goal_back)}".encode())
    digest = hasher.hexdigest()[:12]
    output_path = cache_dir / f"field_lines_{field_name}_{digest}.obj"
    if output_path.is_file():
        return output_path

    with open(map_generator_config_path, encoding="utf-8") as config_file:
        parameters = load_config_file(config_file)
    if parameters is None:
        raise ValueError(f"Invalid soccer_field_map_generator config file '{map_generator_config_path}'.")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    return write_line_mesh_obj(
        output_path,
        parameters,
        z_offset=z_height,
        include_goal_back=include_goal_back,
    )


def build_goal_body_elements(
    field_length: float,
    goal_width: float,
    goal_depth: float,
    goal_height: float,
    post_radius: float = GOAL_POST_RADIUS,
) -> list[ET.Element]:
    """Build MuJoCo goal frame <body> elements for both ends of the field from config dimensions."""
    half_w = goal_width / 2.0
    half_h = goal_height / 2.0
    half_d = goal_depth / 2.0
    half_pi = math.pi / 2.0
    bodies: list[ET.Element] = []

    for suffix, x_pos, yaw in (
        ("pos", field_length / 2.0, half_pi),
        ("neg", -field_length / 2.0, -half_pi),
    ):
        body = ET.Element("body", {"name": f"goal_frame_{suffix}", "pos": f"{x_pos} 0 0", "euler": f"0 0 {yaw}"})
        # Front vertical posts and crossbar
        ET.SubElement(
            body,
            "geom",
            {"type": "cylinder", "size": f"{post_radius} {half_h}", "pos": f"{-half_w} 0 {half_h}", "rgba": "1 1 1 1"},
        )
        ET.SubElement(
            body,
            "geom",
            {"type": "cylinder", "size": f"{post_radius} {half_h}", "pos": f"{half_w} 0 {half_h}", "rgba": "1 1 1 1"},
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "size": f"{post_radius} {half_w}",
                "pos": f"0 0 {goal_height}",
                "euler": f"0 {half_pi} 0",
                "rgba": "1 1 1 1",
            },
        )
        # Ground side bars
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "fromto": f"{-half_w} 0 {post_radius} {-half_w} {-goal_depth} {post_radius}",
                "size": f"{post_radius}",
                "rgba": "1 1 1 1",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "fromto": f"{half_w} 0 {post_radius} {half_w} {-goal_depth} {post_radius}",
                "size": f"{post_radius}",
                "rgba": "1 1 1 1",
            },
        )
        # Back vertical posts and crossbar
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "size": f"{post_radius} {half_h}",
                "pos": f"{-half_w} {-goal_depth} {half_h}",
                "rgba": "1 1 1 1",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "size": f"{post_radius} {half_h}",
                "pos": f"{half_w} {-goal_depth} {half_h}",
                "rgba": "1 1 1 1",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "size": f"{post_radius} {half_w}",
                "pos": f"0 {-goal_depth} {goal_height}",
                "euler": f"0 {half_pi} 0",
                "rgba": "1 1 1 1",
            },
        )
        # Top side bars
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "fromto": f"{-half_w} 0 {goal_height} {-half_w} {-goal_depth} {goal_height}",
                "size": f"{post_radius}",
                "rgba": "1 1 1 1",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "cylinder",
                "fromto": f"{half_w} 0 {goal_height} {half_w} {-goal_depth} {goal_height}",
                "size": f"{post_radius}",
                "rgba": "1 1 1 1",
            },
        )
        # Semi-transparent goal net panels
        ET.SubElement(
            body,
            "geom",
            {
                "type": "box",
                "size": f"{half_w} 0.005 {half_h}",
                "pos": f"0 {-goal_depth} {half_h}",
                "rgba": "1 1 1 0.3",
                "group": f"{GOAL_NET_GEOM_GROUP}",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "box",
                "size": f"0.005 {half_d} {half_h}",
                "pos": f"{half_w} {-half_d} {half_h}",
                "rgba": "1 1 1 0.3",
                "group": f"{GOAL_NET_GEOM_GROUP}",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "box",
                "size": f"0.005 {half_d} {half_h}",
                "pos": f"{-half_w} {-half_d} {half_h}",
                "rgba": "1 1 1 0.3",
                "group": f"{GOAL_NET_GEOM_GROUP}",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "type": "box",
                "size": f"{half_w} {half_d} 0.005",
                "pos": f"0 {-half_d} {goal_height}",
                "rgba": "1 1 1 0.3",
                "group": f"{GOAL_NET_GEOM_GROUP}",
            },
        )
        bodies.append(body)

    return bodies


def get_robot_jersey_color(
    team_color: int,
    is_goalie: bool = False,
) -> tuple[int, int, int]:
    """Return the RGB jersey color for a robot based on its team and role."""
    if is_goalie:
        return DEFAULT_GOALIE_COLORS[team_color % len(DEFAULT_GOALIE_COLORS)]
    return DEFAULT_TEAM_COLORS[team_color % len(DEFAULT_TEAM_COLORS)]


def get_jersey_texture(
    color: tuple[int, int, int],
    number: int | str,
    cache_dir: Path = JERSEY_CACHE_DIR,
    size: int = 256,
) -> Path:
    """Generate and cache a jersey texture image with the specified color and number.

    The texture is cached in ``cache_dir`` (placed in a temporary directory without
    automatic deletion) and reused across simulation launches for performance.
    """
    hex_color = f"{color[0]:02x}{color[1]:02x}{color[2]:02x}"
    output_path = cache_dir / f"jersey_{hex_color}_{number}.png"

    if output_path.exists():
        return output_path

    output_path.parent.mkdir(parents=True, exist_ok=True)
    img = Image.new("RGB", (size, size), color=color)
    draw = ImageDraw.Draw(img)

    # Choose contrasting text color based on background luminance
    r, g, b = color
    luminance = 0.299 * r + 0.587 * g + 0.114 * b
    text_color = (0, 0, 0) if luminance > 140 else (255, 255, 255)

    font_size = int(size * 0.6)
    try:
        font = ImageFont.load_default(size=font_size)
    except TypeError:
        font = ImageFont.load_default()

    draw.text((size // 2, size // 2), str(number), fill=text_color, font=font, anchor="mm")
    img.save(output_path)
    return output_path


def parse_num_robots(num_robots: tuple[int, int] | str | int) -> tuple[int, int]:
    """Parse a ``num_robots`` specification into per-team robot counts.

    Accepts a tuple of two ints, a single number (e.g. ``"3"`` -> a single team
    of three robots on team 0, returning ``(3, 0)``), or a colon separated team
    setup (e.g. ``"2:2"`` -> two teams of two robots each, returning ``(2, 2)``).
    Returns the robot count of both teams as a ``(team_0_count, team_1_count)`` tuple.
    """
    if isinstance(num_robots, (tuple, list)):
        if len(num_robots) != 2:
            raise ValueError(f"Invalid num_robots specification: {num_robots!r}")
        teams = (int(num_robots[0]), int(num_robots[1]))
    else:
        parts = str(num_robots).split(":")
        if len(parts) == 1:
            teams = (int(parts[0]), 0)
        elif len(parts) == 2:
            teams = (int(parts[0]), int(parts[1]))
        else:
            raise ValueError(f"Invalid num_robots specification: {num_robots!r}")
    if any(count < 0 for count in teams) or sum(teams) < 1:
        raise ValueError(f"Invalid num_robots specification: {num_robots!r}")
    return teams


def compute_game_settings(teams: tuple[int, int]) -> list[dict]:
    """Compute the per-robot game settings for a team setup.

    Given the per-team robot counts (e.g. ``(2, 2)`` for a 2 vs 2), this returns
    one dict of game settings per robot, ordered team by team. ``bot_id`` is unique
    within a team (1-based) while ``team_id``/``team_color`` identify the team, so
    any team layout works without hand-maintained per-robot config files.

    Roles are assigned per team following ``TEAM_ROLE_ORDER`` and the
    ``position_number`` is counted separately per role group so that it is never
    duplicated within a team (e.g. the three offense players get positions 0, 1, 2).
    """
    settings: list[dict] = []
    for team_index, count in enumerate(teams):
        if count > len(TEAM_ROLE_ORDER):
            raise ValueError(
                f"Team {team_index} has {count} robots, but at most {len(TEAM_ROLE_ORDER)} players per team are supported"
            )
        role_position_counters: dict[str, int] = {}
        for robot_in_team in range(count):
            role = TEAM_ROLE_ORDER[robot_in_team]
            position_number = role_position_counters.get(role, 0)
            role_position_counters[role] = position_number + 1
            settings.append(
                {
                    "bot_id": robot_in_team + 1,
                    "team_id": BASE_TEAM_ID + team_index,
                    "team_color": team_index % 2,
                    "role": role,
                    "position_number": position_number,
                }
            )
    return settings


def compute_robot_poses(
    teams: tuple[int, int], field_length: float, field_width: float
) -> list[tuple[float, float, float]]:
    """Compute the ``(x, y, yaw)`` placement for every robot.

    Field dimensions are passed in from the selected field configuration.

    Robots are dynamically distributed evenly along the available sideline space
    of their own half, keeping the configured clearance from borders.
    - Position 1 is placed on the left sideline, position 2 on the right sideline.
    - Unassigned / center positions are balanced across both sides so player
      counts per sideline are as even as possible.
    - On each sideline, robots are sorted from back to front according to role:
      goalie at the back, offense at the front, with center defense/offense
      positioned in front of side defense/offense.

    For team 0 (defending negative x half, facing +x), left is +y and right is -y.
    For team 1 (defending positive x half, facing -x), poses are mirrored across
    the field origin (left is -y and right is +y).
    """
    poses: list[tuple[float, float, float]] = []
    game_settings = compute_game_settings(teams)

    sideline_y = field_width / 2.0
    x_min = -(field_length / 2.0 - BORDER_CLEARANCE)
    x_max = -BORDER_CLEARANCE

    def compute_x_positions(k: int) -> list[float]:
        if k <= 0:
            return []
        if k == 1:
            return [(x_min + x_max) / 2.0]
        return [x_min + i * (x_max - x_min) / (k - 1) for i in range(k)]

    def role_sort_key(item: tuple[int, dict]) -> int:
        _idx, setting = item
        role = setting["role"]
        pos = setting["position_number"]
        if role == "goalie":
            return 0
        elif role == "defense":
            return 2 if pos == 0 else 1
        elif role == "offense":
            return 4 if pos == 0 else 3
        return 0

    for team_index, count in enumerate(teams):
        team_start = sum(teams[:team_index])
        team_settings = game_settings[team_start : team_start + count]
        team_robots = list(enumerate(team_settings))

        left_robots: list[tuple[int, dict]] = []
        right_robots: list[tuple[int, dict]] = []
        unassigned_robots: list[tuple[int, dict]] = []

        for idx, setting in team_robots:
            pos_num = setting["position_number"]
            if pos_num == 1:
                left_robots.append((idx, setting))
            elif pos_num == 2:
                right_robots.append((idx, setting))
            else:
                unassigned_robots.append((idx, setting))

        # Fill up unassigned so that left and right are about even
        for idx, setting in unassigned_robots:
            if len(left_robots) < len(right_robots):
                left_robots.append((idx, setting))
            elif len(right_robots) < len(left_robots):
                right_robots.append((idx, setting))
            else:
                right_robots.append((idx, setting))

        # Sort according to role from back to front
        left_robots.sort(key=role_sort_key)
        right_robots.sort(key=role_sort_key)

        left_x = compute_x_positions(len(left_robots))
        right_x = compute_x_positions(len(right_robots))

        team_poses: list[tuple[float, float, float]] = [None] * count  # type: ignore[list-item]

        for (idx, _setting), x_base in zip(left_robots, left_x, strict=True):
            if team_index % 2 == 0:
                x = x_base
                y = sideline_y
            else:
                x = -x_base
                y = -sideline_y
            yaw = FACING_YAW if y < 0 else -FACING_YAW
            team_poses[idx] = (x, y, yaw)

        for (idx, _setting), x_base in zip(right_robots, right_x, strict=True):
            if team_index % 2 == 0:
                x = x_base
                y = -sideline_y
            else:
                x = -x_base
                y = sideline_y
            yaw = FACING_YAW if y < 0 else -FACING_YAW
            team_poses[idx] = (x, y, yaw)

        poses.extend(team_poses)

    return poses


def _find_replicate(root: ET.Element) -> tuple[ET.Element, ET.Element]:
    """Return the ``<replicate>`` element and its parent from the world tree."""
    for parent in root.iter():
        for child in parent:
            if child.tag == "replicate":
                return parent, child
    raise ValueError("No <replicate> element found in world template")


def generate_world_xml(
    num_robots: tuple[int, int] | str | int,
    package_share: str,
    robot_type: str,
    field_length: float | None = None,
    field_width: float | None = None,
    *,
    field_name: str = "hsl_kid",
    field_config: FieldConfig | None = None,
) -> Path:
    """Generate the MuJoCo world XML for the selected field configuration and robot setup.

    Loads field dimensions, goal dimensions, and optional ``map_generator.yaml`` from
    ``bitbots_parameter_blackboard`` (unless an explicit ``field_config`` is passed).
    Replaces the static pitch texture with a sized turf plane and visual-only field-line
    mesh, generates goals sized to the field config, and replaces ``<replicate>`` with
    one individually positioned ``<frame>`` and jersey material per robot.

    Returns the path of the generated world file.
    """
    template_path = Path(package_share) / "xml" / "kid_field.xml"
    output_path = Path(package_share) / "xml" / "generated_world.xml"

    cfg = field_config if field_config is not None else load_field_config(field_name)
    resolved_length = cfg.length if field_length is None else float(field_length)
    resolved_width = cfg.width if field_width is None else float(field_width)

    teams = parse_num_robots(num_robots)
    poses = compute_robot_poses(teams, resolved_length, resolved_width)
    game_settings = compute_game_settings(teams)

    tree = ET.parse(template_path)
    root = tree.getroot()

    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")

    # Swap the attached robot model XML when a non-default model (e.g. piplus_simple or
    # kinematic_capsule) is requested so MuJoCo only loads the selected model's meshes.
    target_xml = ROBOT_MODEL_XMLS.get(robot_type)
    if target_xml is not None and target_xml != PIPLUS_XML:
        for model_elem in asset.findall("model"):
            if model_elem.get("file") == PIPLUS_XML:
                model_elem.set("file", target_xml)
                break
        else:
            ET.SubElement(asset, "model", {"file": target_xml})

    worldbody = root.find("worldbody")
    if worldbody is None:
        raise ValueError("No <worldbody> element found in world template")

    # Resize pitch plane to match field dimensions + padding
    pitch_half_x = resolved_length / 2.0 + cfg.padding
    pitch_half_y = resolved_width / 2.0 + cfg.padding
    pitch_geom = worldbody.find("geom[@name='pitch']")
    if pitch_geom is not None:
        pitch_geom.set("size", f"{pitch_half_x} {pitch_half_y} 1")

    # Add visual-only field line mesh generated via soccer_field_map_generator (if configured)
    if cfg.map_generator_config_path is not None:
        line_mesh_path = generate_field_lines_mesh(cfg.map_generator_config_path, cfg.name)
        ET.SubElement(asset, "mesh", {"name": "field_lines", "file": str(line_mesh_path), "inertia": "shell"})
        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": "field_lines",
                "type": "mesh",
                "mesh": "field_lines",
                "material": "field_lines",
                "contype": "0",
                "conaffinity": "0",
            },
        )

    # Insert goals sized to the selected field configuration
    for goal_body in build_goal_body_elements(resolved_length, cfg.goal_width, cfg.goal_depth, cfg.goal_height):
        worldbody.append(goal_body)

    replicate_parent, replicate = _find_replicate(root)
    insert_index = list(replicate_parent).index(replicate)
    replicate_parent.remove(replicate)

    for robot_index, ((x, y, yaw), setting) in enumerate(zip(poses, game_settings, strict=False)):
        is_goalie = setting["role"] == "goalie"
        color = get_robot_jersey_color(
            setting["team_color"],
            is_goalie=is_goalie,
        )
        texture_path = get_jersey_texture(color, setting["bot_id"])

        tex_name = f"robot_{robot_index}_jersey_override"
        mat_name = f"robot_{robot_index}_jersey_override"
        ET.SubElement(asset, "texture", {"name": tex_name, "type": "2d", "file": str(texture_path)})
        ET.SubElement(asset, "material", {"name": mat_name, "texture": tex_name})

        frame = ET.Element("frame", {"pos": f"{x} {y} 0.0", "euler": f"0 0 {yaw}"})
        ET.SubElement(frame, "attach", {"model": robot_type, "prefix": f"robot_{robot_index}_"})
        replicate_parent.insert(insert_index, frame)
        insert_index += 1

    tree.write(output_path, encoding="unicode", xml_declaration=False)
    return output_path
