"""Floor surface profile resolution and MuJoCo contact pair configuration."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import mujoco
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node

from bitbots_mujoco_sim.floor_parameters import bitbots_mujoco_sim as floor_params
from bitbots_mujoco_sim.world import load_field_config

BALL_FLOOR_PAIR_NAME = "pitch_ball"


def resolve_floor_name(
    *,
    floor_name: str,
    fieldname: str,
    blackboard_share_dir: Path | str | None = None,
) -> tuple[str, str]:
    """Resolve the active floor profile name from explicit `floor_name` or `field.floor`."""
    override = floor_name.strip()
    if override:
        return override, "floor_name parameter"

    field_name = fieldname.strip()
    if not field_name:
        raise ValueError("Cannot resolve floor profile: both 'floor_name' and 'fieldname' are empty")

    field_cfg = load_field_config(field_name, blackboard_share_dir=blackboard_share_dir)
    selected = field_cfg.get("floor")
    if not isinstance(selected, str) or not selected.strip():
        raise ValueError(f"Field config for '{field_name}' is missing a valid 'field.floor' string (got {selected!r})")
    return selected.strip(), f"field config '{field_name}'"


def apply_floor_profile(
    model: mujoco.MjModel,
    profile: Any,
    *,
    pair_name: str = BALL_FLOOR_PAIR_NAME,
) -> None:
    """Apply a validated floor parameter entry to the ball-pitch contact pair."""
    pair_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_PAIR, pair_name)
    if pair_id < 0:
        raise ValueError(f"Contact pair '{pair_name}' not found in MuJoCo model.")

    model.pair_friction[pair_id] = [
        profile.sliding_friction,
        profile.sliding_friction,
        profile.torsional_friction,
        profile.rolling_friction,
        profile.rolling_friction,
    ]
    model.pair_solref[pair_id] = list(profile.solref)
    model.pair_solimp[pair_id] = list(profile.solimp)


def configure_floor_from_node(
    model: mujoco.MjModel,
    node: Node,
    *,
    fieldname: str,
    blackboard_share_dir: Path | str | None = None,
    pair_name: str = BALL_FLOOR_PAIR_NAME,
) -> tuple[str, str, Any]:
    """Load validated floor profiles via `generate_parameter_library`, resolve active floor, and apply to `model`."""
    try:
        listener = floor_params.ParamListener(node)
    except ParameterUninitializedException as exc:
        raise ValueError(
            f"Missing required floor ROS parameter ({exc}); pass config/floors.yaml via launch or --params-file"
        ) from exc

    params = listener.get_params()
    floor_name, source = resolve_floor_name(
        floor_name=params.floor_name,
        fieldname=fieldname,
        blackboard_share_dir=blackboard_share_dir,
    )
    if floor_name not in params.floors:
        raise ValueError(
            f"Unknown floor profile '{floor_name}' (from {source}). Available profiles: {sorted(params.floors)}"
        )

    profile = params.floor.get_entry(floor_name)
    apply_floor_profile(model, profile, pair_name=pair_name)
    return floor_name, source, profile
