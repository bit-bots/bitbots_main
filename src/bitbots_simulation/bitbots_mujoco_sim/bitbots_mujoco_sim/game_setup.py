"""Robot game identity and field dimension helpers for the automatic referee."""

from dataclasses import dataclass
from pathlib import Path

import mujoco
import yaml
from ament_index_python.packages import get_package_share_directory
from game_controller import FieldDimensions, Side

from bitbots_mujoco_sim.world import BASE_TEAM_ID, compute_game_settings, compute_robot_poses

# MuJoCo geom/body names used to read geometry directly from the compiled world model.
BALL_GEOM_NAME = "ball"
GOAL_FRAME_PREFIX = "goal_frame"

# Required keys in a map_generator_config YAML (values are in centimeters).
_REQUIRED_MAP_GENERATOR_KEYS = (
    "field_length",
    "field_width",
    "goal_width",
    "goal_area_length",
    "goal_area_width",
    "penalty_area_length",
    "penalty_area_width",
    "penalty_mark_distance",
    "center_circle_diameter",
    "border_strip_width",
    "field_feature_size",
    "stroke_width",
)


@dataclass(frozen=True)
class RobotMetadata:
    """Team identity, role, and walk-in pose for a simulated robot."""

    team_index: int
    side: Side
    bot_id: int
    team_id: int
    role: str
    position_number: int
    walk_in_pose: tuple[float, float, float]


def team_index_to_side(team_index: int) -> Side:
    """Map a 0-based team index (0 or 1) to its GameController Side."""
    if team_index == 0:
        return Side.HOME
    if team_index == 1:
        return Side.AWAY
    raise ValueError(f"Unsupported team_index {team_index}; expected 0 or 1")


def compute_robot_metadata(teams: tuple[int, int], field_length: float, field_width: float) -> list[RobotMetadata]:
    """Compute per-robot team identity, role, and walk-in pose in simulation robot order."""
    game_settings = compute_game_settings(teams)
    poses = compute_robot_poses(teams, field_length, field_width)
    metadata: list[RobotMetadata] = []
    for setting, pose in zip(game_settings, poses, strict=True):
        team_index = int(setting["team_id"]) - BASE_TEAM_ID
        metadata.append(
            RobotMetadata(
                team_index=team_index,
                side=team_index_to_side(team_index),
                bot_id=int(setting["bot_id"]),
                team_id=int(setting["team_id"]),
                role=str(setting["role"]),
                position_number=int(setting["position_number"]),
                walk_in_pose=pose,
            )
        )
    return metadata


def _find_map_generator_config(field_dir: Path) -> dict:
    """Locate and parse the map_generator_config YAML inside a field config directory."""
    if not field_dir.is_dir():
        raise ValueError(f"Field configuration directory does not exist: {field_dir}")

    for yaml_path in sorted(field_dir.glob("*.yaml")):
        with open(yaml_path) as f:
            content = yaml.safe_load(f)
        if not isinstance(content, dict):
            continue
        header = content.get("header")
        if isinstance(header, dict) and header.get("type") == "map_generator_config":
            params = content.get("parameters")
            if not isinstance(params, dict):
                raise ValueError(f"Malformed map_generator_config in {yaml_path}: missing 'parameters' mapping")
            missing = [k for k in _REQUIRED_MAP_GENERATOR_KEYS if k not in params]
            if missing:
                raise ValueError(f"Missing required field dimension keys in {yaml_path}: {', '.join(missing)}")
            return params

    raise ValueError(
        f"No map_generator_config YAML found in {field_dir}; "
        "full field markings are required to build Autoreferee FieldDimensions"
    )


def _extract_ball_radius(model: mujoco.MjModel) -> float:
    """Read the ball sphere radius directly from the compiled MuJoCo model."""
    ball_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, BALL_GEOM_NAME)
    if ball_geom_id < 0:
        raise ValueError(f"MuJoCo model has no '{BALL_GEOM_NAME}' geom; cannot determine ball radius")
    if model.geom_type[ball_geom_id] != mujoco.mjtGeom.mjGEOM_SPHERE:
        raise ValueError(f"MuJoCo geom '{BALL_GEOM_NAME}' is not a sphere; cannot determine ball radius")
    radius = float(model.geom_size[ball_geom_id, 0])
    if radius <= 0.0:
        raise ValueError(f"Invalid ball radius {radius} on MuJoCo geom '{BALL_GEOM_NAME}'")
    return radius


def _extract_goal_height(model: mujoco.MjModel) -> float:
    """Read the inner crossbar height from the compiled MuJoCo goal frame geometry."""
    goal_body_ids = [
        body_id for body_id in range(model.nbody) if (model.body(body_id).name or "").startswith(GOAL_FRAME_PREFIX)
    ]
    if not goal_body_ids:
        raise ValueError(f"MuJoCo model has no '{GOAL_FRAME_PREFIX}*' body; cannot determine goal height")

    body_id = goal_body_ids[0]
    geom_start = int(model.body_geomadr[body_id])
    geom_count = int(model.body_geomnum[body_id])
    crossbar_candidates: list[float] = []
    for geom_id in range(geom_start, geom_start + geom_count):
        if model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_CYLINDER:
            continue
        cyl_radius = float(model.geom_size[geom_id, 0])
        z_center = float(model.geom_pos[geom_id, 2])
        crossbar_candidates.append(z_center - cyl_radius)

    if not crossbar_candidates:
        raise ValueError(f"Goal body '{model.body(body_id).name}' has no cylinder geoms; cannot determine goal height")

    goal_height = max(crossbar_candidates)
    if goal_height <= 0.0:
        raise ValueError(f"Invalid goal height {goal_height} derived from '{model.body(body_id).name}'")
    return goal_height


def build_field_dimensions(
    field_name: str,
    *,
    ball_radius: float,
    goal_height: float,
    blackboard_share: str | Path | None = None,
) -> FieldDimensions:
    """Build GameController FieldDimensions from the field config plus explicit ball radius and goal height."""
    share_dir = (
        Path(blackboard_share)
        if blackboard_share is not None
        else Path(get_package_share_directory("bitbots_parameter_blackboard"))
    )
    field_dir = share_dir / "config" / "fields" / field_name
    params = _find_map_generator_config(field_dir)

    dimensions = FieldDimensions(
        length=float(params["field_length"]) / 100.0,
        width=float(params["field_width"]) / 100.0,
        goal_width=float(params["goal_width"]) / 100.0,
        goal_height=float(goal_height),
        goal_area_length=float(params["goal_area_length"]) / 100.0,
        goal_area_width=float(params["goal_area_width"]) / 100.0,
        penalty_area_length=float(params["penalty_area_length"]) / 100.0,
        penalty_area_width=float(params["penalty_area_width"]) / 100.0,
        penalty_mark_distance=float(params["penalty_mark_distance"]) / 100.0,
        center_circle_radius=float(params["center_circle_diameter"]) / 200.0,
        border_strip_width=float(params["border_strip_width"]) / 100.0,
        mark_radius=float(params["field_feature_size"]) / 200.0,
        line_width=float(params["stroke_width"]) / 100.0,
        ball_radius=float(ball_radius),
    )

    for attr in ("length", "width", "goal_width", "goal_height", "center_circle_radius", "line_width", "ball_radius"):
        if getattr(dimensions, attr) <= 0.0:
            raise ValueError(f"Field dimension '{attr}' must be positive, got {getattr(dimensions, attr)}")

    return dimensions


def load_field_dimensions(
    field_name: str,
    model: mujoco.MjModel,
    blackboard_share: str | Path | None = None,
) -> FieldDimensions:
    """Build GameController FieldDimensions from the field config and MuJoCo model geometry."""
    return build_field_dimensions(
        field_name,
        ball_radius=_extract_ball_radius(model),
        goal_height=_extract_goal_height(model),
        blackboard_share=blackboard_share,
    )
