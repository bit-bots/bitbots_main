"""Tests for floor surface presets, field config integration, and MuJoCo rolling physics."""

from __future__ import annotations

import math
import re
from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml
from bitbots_mujoco_sim.floor import (
    BALL_FLOOR_PAIR_NAME,
    apply_floor_profile,
    load_floor_catalog,
    read_floor_from_field_config,
    resolve_floor_profile,
)

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
FLOORS_CONFIG_PATH = PACKAGE_ROOT / "config" / "floors.yaml"
XML_DIR = PACKAGE_ROOT / "xml"
BLACKBOARD_ROOT = PACKAGE_ROOT.parents[1] / "bitbots_misc" / "bitbots_parameter_blackboard"


def _load_field_model(xml_name: str, *, include_robots: bool = False) -> mujoco.MjModel:
    """Load a world XML template into a MuJoCo model."""
    xml_path = XML_DIR / xml_name
    xml_text = xml_path.read_text(encoding="utf-8")
    if include_robots:
        xml_text = (
            xml_text.replace("{{NUM_ROBOTS}}", "1").replace("{{OFFSET}}", "6.0").replace("{{ROBOT_TYPE}}", "piplus")
        )
    else:
        xml_text = re.sub(r'<model file="pi_plus\.xml"/>', "", xml_text)
        xml_text = re.sub(r"<replicate.*?</replicate>", "", xml_text, flags=re.DOTALL)

    # Resolve relative asset/include paths so MjModel.from_xml_string finds them without writing to xml/.
    xml_text = xml_text.replace('assetdir="assets"', f'assetdir="{(XML_DIR / "assets").resolve()}"')
    xml_text = re.sub(
        r'<include file="([^"]+)"/>',
        lambda m: f'<include file="{(XML_DIR / m.group(1)).resolve()}"/>',
        xml_text,
    )
    return mujoco.MjModel.from_xml_string(xml_text)


def _simulate_center_kick_distance(model: mujoco.MjModel, v0: float) -> float:
    """Kick the ball horizontally through its center (zero initial spin) and return travel distance."""
    ball_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "ball-root")
    ball_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ball")
    qpos_adr = int(model.jnt_qposadr[ball_jnt_id])
    qvel_adr = int(model.jnt_dofadr[ball_jnt_id])
    radius = float(model.geom_size[ball_geom_id, 0])

    # Place ball far from the goals along +x (goals sit at +-4.5 m; kick along -y/away or shift start to x=-3.5).
    data = mujoco.MjData(model)
    data.qpos[qpos_adr : qpos_adr + 3] = [-3.5, 0.0, radius]
    for _ in range(30):
        mujoco.mj_step(model, data)

    x0 = float(data.qpos[qpos_adr])
    data.qvel[qvel_adr : qvel_adr + 6] = 0.0
    data.qvel[qvel_adr] = v0

    t = 0.0
    while t < 20.0:
        mujoco.mj_step(model, data)
        t += model.opt.timestep
        if abs(data.qvel[qvel_adr]) < 1e-4 and abs(data.qvel[qvel_adr + 4]) < 1e-3 and t > 0.1:
            break

    return float(data.qpos[qpos_adr] - x0)


def test_load_default_floors_catalog():
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)
    assert catalog.default_floor == "new_lab_grass"
    assert {"old_lab_grass", "new_lab_grass", "lab_carpet"}.issubset(catalog.floors)
    assert (
        catalog.floors["old_lab_grass"].rolling_friction
        > catalog.floors["new_lab_grass"].rolling_friction
        > catalog.floors["lab_carpet"].rolling_friction
        > 0.0
    )


def test_all_field_configs_define_valid_floor():
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)
    field_dirs = sorted((BLACKBOARD_ROOT / "config" / "fields").iterdir())
    assert field_dirs, "Expected field configs in bitbots_parameter_blackboard"
    for field_dir in field_dirs:
        if not field_dir.is_dir():
            continue
        floor_name = read_floor_from_field_config(field_dir.name, blackboard_share_dir=BLACKBOARD_ROOT)
        assert floor_name in catalog.floors, f"Field '{field_dir.name}' references unknown floor '{floor_name}'"


def test_resolve_floor_precedence(tmp_path: Path):
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)

    # Create a fake parameter_blackboard field config selecting lab_carpet
    field_cfg_dir = tmp_path / "config" / "fields" / "custom_field"
    field_cfg_dir.mkdir(parents=True)
    (field_cfg_dir / "config.yaml").write_text(
        yaml.safe_dump({"parameter_blackboard": {"ros__parameters": {"field": {"floor": "lab_carpet"}}}}),
        encoding="utf-8",
    )

    # 1. Explicit floor parameter wins over fieldname
    profile, source = resolve_floor_profile(
        catalog, floor="old_lab_grass", fieldname="custom_field", blackboard_share_dir=tmp_path
    )
    assert profile.name == "old_lab_grass"
    assert source == "floor parameter"

    # 2. Field config used when floor parameter is empty
    profile, source = resolve_floor_profile(catalog, floor="", fieldname="custom_field", blackboard_share_dir=tmp_path)
    assert profile.name == "lab_carpet"
    assert "custom_field" in source

    # 3. Default floor used when both are empty
    profile, source = resolve_floor_profile(catalog, floor="", fieldname="", blackboard_share_dir=tmp_path)
    assert profile.name == catalog.default_floor
    assert source == "default floor"


def test_invalid_floor_and_config_errors(tmp_path: Path):
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)

    with pytest.raises(ValueError, match="Unknown floor profile"):
        resolve_floor_profile(catalog, floor="ice_rink")

    with pytest.raises(FileNotFoundError):
        resolve_floor_profile(catalog, fieldname="nonexistent_field", blackboard_share_dir=tmp_path)

    # Field config missing field.floor fails loudly
    broken_field_dir = tmp_path / "config" / "fields" / "broken_field"
    broken_field_dir.mkdir(parents=True)
    (broken_field_dir / "config.yaml").write_text(
        yaml.safe_dump({"parameter_blackboard": {"ros__parameters": {"field": {"size": {"x": 9.0}}}}}),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="field.floor"):
        resolve_floor_profile(catalog, fieldname="broken_field", blackboard_share_dir=tmp_path)

    # Malformed floors.yaml fails loudly
    bad_floors = tmp_path / "bad_floors.yaml"
    bad_floors.write_text(
        yaml.safe_dump(
            {
                "default_floor": "grass",
                "floors": {
                    "grass": {
                        "sliding_friction": 0.4,
                        "torsional_friction": 0.01,
                        "rolling_friction": -0.001,
                        "solref": [-5000.0, -20.0],
                        "solimp": [0.99, 0.999, 0.001, 0.5, 2.0],
                    }
                },
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="must be positive"):
        load_floor_catalog(bad_floors)


def test_kid_field_hollow_ball_and_pair_isolation():
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)
    model = _load_field_model("kid_field.xml", include_robots=False)

    ball_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ball")
    ball_body_id = int(model.geom_bodyid[ball_geom_id])
    pitch_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pitch")
    pair_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_PAIR, BALL_FLOOR_PAIR_NAME)

    assert pair_id >= 0
    radius = float(model.geom_size[ball_geom_id, 0])
    mass = float(model.body_mass[ball_body_id])
    assert math.isclose(mass, 0.168, rel_tol=1e-4)
    assert math.isclose(radius, 0.06844, rel_tol=1e-4)
    expected_inertia = (2.0 / 3.0) * mass * (radius**2)
    assert np.allclose(model.body_inertia[ball_body_id], expected_inertia, rtol=1e-3)

    pitch_friction_before = model.geom_friction[pitch_geom_id].copy()
    carpet = catalog.floors["lab_carpet"]
    apply_floor_profile(model, carpet)

    assert np.allclose(
        model.pair_friction[pair_id],
        [
            carpet.sliding_friction,
            carpet.sliding_friction,
            carpet.torsional_friction,
            carpet.rolling_friction,
            carpet.rolling_friction,
        ],
    )
    assert np.allclose(model.pair_solref[pair_id], carpet.solref)
    assert np.allclose(model.pair_solimp[pair_id], carpet.solimp)
    # Changing the floor profile must not alter the pitch geom friction seen by robot feet.
    assert np.array_equal(model.geom_friction[pitch_geom_id], pitch_friction_before)


def test_adult_field_supports_floor_profile():
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)
    model = _load_field_model("adult_field.xml", include_robots=False)
    apply_floor_profile(model, catalog.floors["old_lab_grass"])
    pair_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_PAIR, BALL_FLOOR_PAIR_NAME)
    assert math.isclose(
        float(model.pair_friction[pair_id, 3]), catalog.floors["old_lab_grass"].rolling_friction, rel_tol=1e-6
    )


def test_apply_floor_profile_fails_without_contact_pair():
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)
    minimal = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><geom name="pitch" type="plane" size="5 5 1"/></worldbody></mujoco>'
    )
    with pytest.raises(ValueError, match=BALL_FLOOR_PAIR_NAME):
        apply_floor_profile(minimal, catalog.floors["new_lab_grass"])


def test_rolling_distance_ordering_matches_measured_floors():
    catalog = load_floor_catalog(FLOORS_CONFIG_PATH)
    model = _load_field_model("kid_field.xml", include_robots=False)

    distances = {}
    for floor_name in ("old_lab_grass", "new_lab_grass", "lab_carpet"):
        apply_floor_profile(model, catalog.floors[floor_name])
        distances[floor_name] = _simulate_center_kick_distance(model, v0=1.5)

    assert distances["old_lab_grass"] < distances["new_lab_grass"] < distances["lab_carpet"]
    assert 0.85 < distances["old_lab_grass"] < 1.25
    assert 1.55 < distances["new_lab_grass"] < 2.10
    assert 3.50 < distances["lab_carpet"] < 4.70
