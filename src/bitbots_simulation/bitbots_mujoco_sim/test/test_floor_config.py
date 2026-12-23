"""Tests for generate_parameter_library floor presets, field config resolution, and MuJoCo rolling physics."""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
import rclpy
import yaml
from bitbots_mujoco_sim.floor import (
    BALL_FLOOR_PAIR_NAME,
    configure_floor_from_node,
    resolve_floor_name,
)
from bitbots_mujoco_sim.floor_parameters import bitbots_mujoco_sim as floor_params
from bitbots_mujoco_sim.world import load_field_config
from rclpy.context import Context
from rclpy.exceptions import InvalidParameterValueException
from rclpy.node import Node

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
FLOORS_CONFIG_PATH = PACKAGE_ROOT / "config" / "floors.yaml"
XML_DIR = PACKAGE_ROOT / "xml"
BLACKBOARD_ROOT = PACKAGE_ROOT.parents[1] / "bitbots_misc" / "bitbots_parameter_blackboard"


def _load_floor_params(params_file: Path | None = FLOORS_CONFIG_PATH, extra_args: list[str] | None = None) -> Any:
    """Load validated floor parameters through a real rclpy Node + ParamListener."""
    args = ["--ros-args"]
    if params_file is not None:
        args.extend(["--params-file", str(params_file)])
    if extra_args:
        args.extend(extra_args)

    ctx = Context()
    rclpy.init(args=args, context=ctx)
    node = Node("sim_interface", context=ctx)
    try:
        return floor_params.ParamListener(node).get_params()
    finally:
        node.destroy_node()
        rclpy.shutdown(context=ctx)


def _configure_floor_via_node(
    model: mujoco.MjModel,
    extra_args: list[str] | None = None,
    *,
    params_file: Path | None = FLOORS_CONFIG_PATH,
    blackboard_share_dir: Path = BLACKBOARD_ROOT,
) -> tuple[str, str, Any]:
    """Instantiate a real rclpy Node with `--params-file` and run `configure_floor_from_node`."""
    args = ["--ros-args"]
    if params_file is not None:
        args.extend(["--params-file", str(params_file)])
    if extra_args:
        args.extend(extra_args)

    ctx = Context()
    rclpy.init(args=args, context=ctx)
    node = Node("sim_interface", context=ctx)
    node.declare_parameter("fieldname", "hsl_kid")
    try:
        return configure_floor_from_node(
            model,
            node,
            fieldname=node.get_parameter("fieldname").get_parameter_value().string_value,
            blackboard_share_dir=blackboard_share_dir,
        )
    finally:
        node.destroy_node()
        rclpy.shutdown(context=ctx)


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

    # Place ball far from the goals along +x (goals sit at +-4.5 m; shift start to x=-3.5).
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


def test_default_floor_presets_exist_and_order_rolling_friction():
    params = _load_floor_params()
    assert {"old_lab_grass", "new_lab_grass", "lab_carpet"}.issubset(params.floors)
    assert (
        params.floor.get_entry("old_lab_grass").rolling_friction
        > params.floor.get_entry("new_lab_grass").rolling_friction
        > params.floor.get_entry("lab_carpet").rolling_friction
        > 0.0
    )


def test_node_floor_resolution_and_param_overrides(tmp_path: Path):
    model = _load_field_model("kid_field.xml", include_robots=False)
    pair_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_PAIR, BALL_FLOOR_PAIR_NAME)

    # 1. Default fieldname (hsl_kid) resolves field.floor -> preset
    floor_name, source, profile = _configure_floor_via_node(model)
    expected_floor = load_field_config("hsl_kid", BLACKBOARD_ROOT)["floor"]
    assert floor_name == expected_floor
    assert "hsl_kid" in source
    assert math.isclose(float(model.pair_friction[pair_id, 3]), profile.rolling_friction)

    # 2. Custom field config selects lab_carpet when floor_name is empty
    field_cfg_dir = tmp_path / "config" / "fields" / "custom_field"
    field_cfg_dir.mkdir(parents=True)
    (field_cfg_dir / "config.yaml").write_text(
        yaml.safe_dump({"parameter_blackboard": {"ros__parameters": {"field": {"floor": "lab_carpet"}}}}),
        encoding="utf-8",
    )
    floor_name, source, _ = _configure_floor_via_node(
        model, extra_args=["-p", "fieldname:=custom_field"], blackboard_share_dir=tmp_path
    )
    assert floor_name == "lab_carpet"
    assert "custom_field" in source

    # 3. Explicit floor_name overrides field config
    floor_name, source, _ = _configure_floor_via_node(
        model,
        extra_args=["-p", "fieldname:=custom_field", "-p", "floor_name:=old_lab_grass"],
        blackboard_share_dir=tmp_path,
    )
    assert floor_name == "old_lab_grass"
    assert source == "floor_name parameter"

    # 4. Individual physics parameter override via ROS CLI
    _configure_floor_via_node(
        model,
        extra_args=["-p", "floor_name:=new_lab_grass", "-p", "floor.new_lab_grass.rolling_friction:=0.005"],
    )
    assert math.isclose(float(model.pair_friction[pair_id, 3]), 0.005)


def test_all_field_configs_define_valid_floor():
    params = _load_floor_params()
    field_dirs = sorted((BLACKBOARD_ROOT / "config" / "fields").iterdir())
    assert field_dirs, "Expected field configs in bitbots_parameter_blackboard"
    for field_dir in field_dirs:
        if not field_dir.is_dir():
            continue
        floor_name, _ = resolve_floor_name(
            floor_name="", fieldname=field_dir.name, blackboard_share_dir=BLACKBOARD_ROOT
        )
        assert floor_name in params.floors, f"Field '{field_dir.name}' references unknown floor '{floor_name}'"


def test_invalid_floor_and_schema_validation_errors(tmp_path: Path):
    model = _load_field_model("kid_field.xml", include_robots=False)

    # Missing floors.yaml fails with a helpful message
    with pytest.raises(ValueError, match="floors.yaml"):
        _configure_floor_via_node(model, params_file=None)

    # Unknown floor_name fails loudly
    with pytest.raises(ValueError, match="Unknown floor profile 'ice_rink'"):
        _configure_floor_via_node(model, extra_args=["-p", "floor_name:=ice_rink"])

    # Missing field config fails loudly
    with pytest.raises(FileNotFoundError):
        resolve_floor_name(floor_name="", fieldname="nonexistent_field", blackboard_share_dir=tmp_path)

    # Field config missing field.floor fails loudly
    broken_field_dir = tmp_path / "config" / "fields" / "broken_field"
    broken_field_dir.mkdir(parents=True)
    (broken_field_dir / "config.yaml").write_text(
        yaml.safe_dump({"parameter_blackboard": {"ros__parameters": {"field": {"size": {"x": 9.0}}}}}),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="field.floor"):
        resolve_floor_name(floor_name="", fieldname="broken_field", blackboard_share_dir=tmp_path)

    # Schema validators from generate_parameter_library reject invalid friction and vector sizes
    with pytest.raises(InvalidParameterValueException):
        _configure_floor_via_node(model, extra_args=["-p", "floor.new_lab_grass.rolling_friction:=-0.001"])

    with pytest.raises(InvalidParameterValueException):
        _configure_floor_via_node(model, extra_args=["-p", "floor.new_lab_grass.solref:=[1.0, 2.0, 3.0]"])

    with pytest.raises(InvalidParameterValueException):
        _configure_floor_via_node(model, extra_args=["-p", "floor.new_lab_grass.solimp:=[0.9, 0.99]"])


def test_kid_field_hollow_ball_and_pair_isolation():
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
    _, _, carpet = _configure_floor_via_node(model, extra_args=["-p", "floor_name:=lab_carpet"])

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
    model = _load_field_model("adult_field.xml", include_robots=False)
    _, _, old_grass = _configure_floor_via_node(model, extra_args=["-p", "floor_name:=old_lab_grass"])
    pair_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_PAIR, BALL_FLOOR_PAIR_NAME)
    assert math.isclose(float(model.pair_friction[pair_id, 3]), old_grass.rolling_friction, rel_tol=1e-6)


def test_apply_floor_profile_fails_without_contact_pair():
    minimal = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><geom name="pitch" type="plane" size="5 5 1"/></worldbody></mujoco>'
    )
    with pytest.raises(ValueError, match=BALL_FLOOR_PAIR_NAME):
        _configure_floor_via_node(minimal)


def test_rolling_distance_ordering_matches_measured_floors():
    model = _load_field_model("kid_field.xml", include_robots=False)

    distances = {}
    for floor_name in ("old_lab_grass", "new_lab_grass", "lab_carpet"):
        _configure_floor_via_node(model, extra_args=["-p", f"floor_name:={floor_name}"])
        distances[floor_name] = _simulate_center_kick_distance(model, v0=1.5)

    assert distances["old_lab_grass"] < distances["new_lab_grass"] < distances["lab_carpet"]
    assert 0.85 < distances["old_lab_grass"] < 1.25
    assert 1.55 < distances["new_lab_grass"] < 2.10
    assert 3.50 < distances["lab_carpet"] < 4.70
