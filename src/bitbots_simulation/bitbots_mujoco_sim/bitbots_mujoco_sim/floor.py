"""Floor surface preset loading, ROS parameter declaration, and MuJoCo contact pair setup."""

from __future__ import annotations

import math
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import mujoco
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from bitbots_mujoco_sim.world import load_field_config

BALL_FLOOR_PAIR_NAME = "pitch_ball"
_REQUIRED_KEYS = ("sliding_friction", "torsional_friction", "rolling_friction", "solref", "solimp")


def resolve_floor_name(
    *,
    floor_name: str,
    fieldname: str,
    blackboard_share_dir: Path | str | None = None,
) -> tuple[str, str]:
    """Resolve the active floor preset name from explicit `floor.name` or `field.floor`."""
    override = floor_name.strip()
    if override:
        return override, "floor.name parameter"

    field_name = fieldname.strip()
    if not field_name:
        raise ValueError("Cannot resolve floor profile: both 'floor.name' and 'fieldname' are empty")

    field_cfg = load_field_config(field_name, blackboard_share_dir=blackboard_share_dir)
    selected = field_cfg.get("floor")
    if not isinstance(selected, str) or not selected.strip():
        raise ValueError(f"Field config for '{field_name}' is missing a valid 'field.floor' string (got {selected!r})")
    return selected.strip(), f"field config '{field_name}'"


def load_floor_preset(
    floor_name: str,
    sim_share_dir: Path | str | None = None,
    *,
    source: str = "",
) -> dict[str, Any]:
    """Load a plain YAML floor preset from `config/floors/<floor_name>.yaml`."""
    floors_dir = Path(sim_share_dir or get_package_share_directory("bitbots_mujoco_sim")) / "config" / "floors"
    preset_path = floors_dir / f"{floor_name}.yaml"
    if not preset_path.is_file():
        available = sorted(p.stem for p in floors_dir.glob("*.yaml")) if floors_dir.is_dir() else []
        via = f" (from {source})" if source else ""
        raise ValueError(f"Unknown floor profile '{floor_name}'{via}: {preset_path} not found. Available: {available}")

    with preset_path.open(encoding="utf-8") as handle:
        raw = yaml.safe_load(handle)

    if not isinstance(raw, dict):
        raise ValueError(f"Floor preset {preset_path} must be a YAML mapping")

    missing = [key for key in _REQUIRED_KEYS if key not in raw]
    if missing:
        raise ValueError(f"Floor preset {preset_path} is missing required key(s): {missing}")

    try:
        sliding = float(raw["sliding_friction"])
        torsional = float(raw["torsional_friction"])
        rolling = float(raw["rolling_friction"])
        solref = [float(x) for x in raw["solref"]]
        solimp = [float(x) for x in raw["solimp"]]
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Floor preset {preset_path} contains invalid numeric value(s): {exc}") from exc

    _validate_contact_values(
        sliding_friction=sliding,
        torsional_friction=torsional,
        rolling_friction=rolling,
        solref=solref,
        solimp=solimp,
        context=f"Floor preset {preset_path}",
    )
    return {
        "sliding_friction": sliding,
        "torsional_friction": torsional,
        "rolling_friction": rolling,
        "solref": solref,
        "solimp": solimp,
    }


def _validate_contact_values(
    *,
    sliding_friction: float,
    torsional_friction: float,
    rolling_friction: float,
    solref: Sequence[float],
    solimp: Sequence[float],
    context: str,
) -> None:
    if not math.isfinite(sliding_friction) or sliding_friction <= 0.0:
        raise ValueError(f"{context}: 'sliding_friction' must be a positive finite number, got {sliding_friction!r}")
    if not math.isfinite(torsional_friction) or torsional_friction < 0.0:
        raise ValueError(
            f"{context}: 'torsional_friction' must be a non-negative finite number, got {torsional_friction!r}"
        )
    if not math.isfinite(rolling_friction) or rolling_friction <= 0.0:
        raise ValueError(f"{context}: 'rolling_friction' must be a positive finite number, got {rolling_friction!r}")
    if len(solref) != 2 or not all(math.isfinite(x) for x in solref):
        raise ValueError(f"{context}: 'solref' must have 2 finite elements, got {list(solref)!r}")
    if len(solimp) != 5 or not all(math.isfinite(x) for x in solimp):
        raise ValueError(f"{context}: 'solimp' must have 5 finite elements, got {list(solimp)!r}")


def apply_floor_params(
    model: mujoco.MjModel,
    *,
    sliding_friction: float,
    torsional_friction: float,
    rolling_friction: float,
    solref: Sequence[float],
    solimp: Sequence[float],
    pair_name: str = BALL_FLOOR_PAIR_NAME,
) -> None:
    """Validate and apply floor contact parameters to the ball-pitch contact pair."""
    _validate_contact_values(
        sliding_friction=sliding_friction,
        torsional_friction=torsional_friction,
        rolling_friction=rolling_friction,
        solref=solref,
        solimp=solimp,
        context="Floor parameters",
    )

    pair_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_PAIR, pair_name)
    if pair_id < 0:
        raise ValueError(f"Contact pair '{pair_name}' not found in MuJoCo model.")

    model.pair_friction[pair_id] = [
        sliding_friction,
        sliding_friction,
        torsional_friction,
        rolling_friction,
        rolling_friction,
    ]
    model.pair_solref[pair_id] = [solref[0], solref[1]]
    model.pair_solimp[pair_id] = [solimp[0], solimp[1], solimp[2], solimp[3], solimp[4]]


def configure_floor_from_node(
    model: mujoco.MjModel,
    node: Node,
    *,
    fieldname: str,
    sim_share_dir: Path | str | None = None,
    blackboard_share_dir: Path | str | None = None,
    pair_name: str = BALL_FLOOR_PAIR_NAME,
) -> tuple[str, str]:
    """Declare `floor.*` ROS parameters on `node` with preset defaults and apply to `model`."""
    node.declare_parameter("floor.name", "")

    floor_name, source = resolve_floor_name(
        floor_name=node.get_parameter("floor.name").get_parameter_value().string_value,
        fieldname=fieldname,
        blackboard_share_dir=blackboard_share_dir,
    )
    preset = load_floor_preset(floor_name, sim_share_dir=sim_share_dir, source=source)

    node.declare_parameter("floor.sliding_friction", preset["sliding_friction"])
    node.declare_parameter("floor.torsional_friction", preset["torsional_friction"])
    node.declare_parameter("floor.rolling_friction", preset["rolling_friction"])
    node.declare_parameter("floor.solref", preset["solref"])
    node.declare_parameter("floor.solimp", preset["solimp"])

    apply_floor_params(
        model,
        sliding_friction=node.get_parameter("floor.sliding_friction").get_parameter_value().double_value,
        torsional_friction=node.get_parameter("floor.torsional_friction").get_parameter_value().double_value,
        rolling_friction=node.get_parameter("floor.rolling_friction").get_parameter_value().double_value,
        solref=list(node.get_parameter("floor.solref").get_parameter_value().double_array_value),
        solimp=list(node.get_parameter("floor.solimp").get_parameter_value().double_array_value),
        pair_name=pair_name,
    )
    return floor_name, source
