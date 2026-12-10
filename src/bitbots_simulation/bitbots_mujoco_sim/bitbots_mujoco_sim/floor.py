"""Floor surface profile loading, resolution, and application to MuJoCo models."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import yaml
from ament_index_python.packages import get_package_share_directory

BALL_FLOOR_PAIR_NAME = "pitch_ball"


@dataclass(frozen=True)
class FloorProfile:
    """Ball-pitch contact parameters for a named floor surface."""

    name: str
    sliding_friction: float
    torsional_friction: float
    rolling_friction: float
    solref: tuple[float, float]
    solimp: tuple[float, float, float, float, float]


@dataclass(frozen=True)
class FloorCatalog:
    """Collection of named floor profiles and the simulator default."""

    default_floor: str
    floors: dict[str, FloorProfile]


def _parse_float(value: Any, *, field_name: str, context: str, allow_zero: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{context}: '{field_name}' must be a number, got {value!r}")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{context}: '{field_name}' must be finite, got {value!r}")
    if allow_zero:
        if result < 0.0:
            raise ValueError(f"{context}: '{field_name}' must be non-negative, got {result}")
    elif result <= 0.0:
        raise ValueError(f"{context}: '{field_name}' must be positive, got {result}")
    return result


def _parse_float_vector(value: Any, *, length: int, field_name: str, context: str) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError(f"{context}: '{field_name}' must be a sequence of {length} numbers, got {value!r}")
    out: list[float] = []
    for elem in value:
        if isinstance(elem, bool) or not isinstance(elem, (int, float)) or not math.isfinite(float(elem)):
            raise ValueError(f"{context}: '{field_name}' contains invalid number {elem!r}")
        out.append(float(elem))
    return tuple(out)


def load_floor_catalog(config_path: Path) -> FloorCatalog:
    """Load and validate floor surface presets from a YAML file."""
    if not config_path.is_file():
        raise FileNotFoundError(f"Floor configuration file not found: {config_path}")

    with config_path.open(encoding="utf-8") as handle:
        raw = yaml.safe_load(handle)

    if not isinstance(raw, dict):
        raise ValueError(f"Floor configuration {config_path} must be a YAML mapping")

    raw_floors = raw.get("floors")
    if not isinstance(raw_floors, dict) or not raw_floors:
        raise ValueError(f"Floor configuration {config_path} must define a non-empty 'floors' mapping")

    floors: dict[str, FloorProfile] = {}
    for name, entry in raw_floors.items():
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f"Floor configuration {config_path} contains invalid floor name {name!r}")
        if not isinstance(entry, dict):
            raise ValueError(f"Floor profile '{name}' in {config_path} must be a YAML mapping")
        ctx = f"Floor profile '{name}' in {config_path}"
        solref = _parse_float_vector(entry.get("solref"), length=2, field_name="solref", context=ctx)
        solimp = _parse_float_vector(entry.get("solimp"), length=5, field_name="solimp", context=ctx)
        floors[name] = FloorProfile(
            name=name,
            sliding_friction=_parse_float(entry.get("sliding_friction"), field_name="sliding_friction", context=ctx),
            torsional_friction=_parse_float(
                entry.get("torsional_friction"), field_name="torsional_friction", context=ctx, allow_zero=True
            ),
            rolling_friction=_parse_float(entry.get("rolling_friction"), field_name="rolling_friction", context=ctx),
            solref=(solref[0], solref[1]),
            solimp=(solimp[0], solimp[1], solimp[2], solimp[3], solimp[4]),
        )

    default_floor = raw.get("default_floor")
    if not isinstance(default_floor, str) or default_floor not in floors:
        raise ValueError(
            f"Floor configuration {config_path} has invalid 'default_floor' ({default_floor!r}); "
            f"expected one of {sorted(floors)}"
        )

    return FloorCatalog(default_floor=default_floor, floors=floors)


def read_floor_from_field_config(fieldname: str, blackboard_share_dir: Path | None = None) -> str:
    """Read `field.floor` from a `bitbots_parameter_blackboard` field config file."""
    share_dir = blackboard_share_dir or Path(get_package_share_directory("bitbots_parameter_blackboard"))
    field_config_path = share_dir / "config" / "fields" / fieldname / "config.yaml"
    if not field_config_path.is_file():
        raise FileNotFoundError(f"Field config for '{fieldname}' not found: {field_config_path}")

    with field_config_path.open(encoding="utf-8") as handle:
        raw = yaml.safe_load(handle)

    try:
        floor_name = raw["parameter_blackboard"]["ros__parameters"]["field"]["floor"]
    except (KeyError, TypeError) as exc:
        raise ValueError(f"Field config {field_config_path} does not define 'field.floor'") from exc

    if not isinstance(floor_name, str) or not floor_name.strip():
        raise ValueError(f"Field config {field_config_path} has invalid 'field.floor': {floor_name!r}")

    return floor_name.strip()


def resolve_floor_profile(
    catalog: FloorCatalog,
    *,
    floor: str = "",
    fieldname: str = "",
    blackboard_share_dir: Path | None = None,
) -> tuple[FloorProfile, str]:
    """Resolve the active floor profile from explicit floor override, field config, or default."""
    floor_clean = floor.strip()
    fieldname_clean = fieldname.strip()

    if floor_clean:
        selected_name = floor_clean
        source = "floor parameter"
    elif fieldname_clean:
        selected_name = read_floor_from_field_config(fieldname_clean, blackboard_share_dir=blackboard_share_dir)
        source = f"field config '{fieldname_clean}'"
    else:
        selected_name = catalog.default_floor
        source = "default floor"

    profile = catalog.floors.get(selected_name)
    if profile is None:
        raise ValueError(
            f"Unknown floor profile '{selected_name}' (from {source}). Available profiles: {sorted(catalog.floors)}"
        )

    return profile, source


def apply_floor_profile(
    model: mujoco.MjModel,
    profile: FloorProfile,
    *,
    pair_name: str = BALL_FLOOR_PAIR_NAME,
) -> None:
    """Apply a floor profile's contact parameters to the ball-pitch contact pair."""
    pair_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_PAIR, pair_name)
    if pair_id < 0:
        raise ValueError(
            f"Contact pair '{pair_name}' not found in MuJoCo model; cannot apply floor profile '{profile.name}'."
        )

    model.pair_friction[pair_id] = [
        profile.sliding_friction,
        profile.sliding_friction,
        profile.torsional_friction,
        profile.rolling_friction,
        profile.rolling_friction,
    ]
    model.pair_solref[pair_id] = list(profile.solref)
    model.pair_solimp[pair_id] = list(profile.solimp)
