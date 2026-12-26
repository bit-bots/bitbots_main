import mujoco
import pytest
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.world import (
    generate_field_lines_mesh,
    generate_world_xml,
    load_field_config,
)


@pytest.mark.parametrize(
    "field_name",
    ["hsl_kid", "middle_division_2026", "german_open_2026_medium", "spl", "labor", "demo"],
)
def test_generate_world_xml_compiles_for_multiple_field_configs(field_name):
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    cfg = load_field_config(field_name)
    world_path = generate_world_xml((1, 1), pkg_share, "piplus", field_name=field_name)

    model = mujoco.MjModel.from_xml_path(str(world_path))
    pitch_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pitch")
    assert pitch_id >= 0
    assert model.geom_size[pitch_id][0] == pytest.approx(cfg.length / 2.0 + cfg.padding)
    assert model.geom_size[pitch_id][1] == pytest.approx(cfg.width / 2.0 + cfg.padding)

    # Goals are positioned at +/- field_length / 2
    goal_pos_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "goal_frame_pos")
    goal_neg_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "goal_frame_neg")
    assert goal_pos_id >= 0 and goal_neg_id >= 0
    assert model.body_pos[goal_pos_id][0] == pytest.approx(cfg.length / 2.0)
    assert model.body_pos[goal_neg_id][0] == pytest.approx(-cfg.length / 2.0)

    # Visual-only line mesh is present whenever the field has map_generator.yaml
    line_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "field_lines")
    if cfg.map_generator_config_path is not None:
        assert line_geom_id >= 0
        assert model.geom_contype[line_geom_id] == 0
        assert model.geom_conaffinity[line_geom_id] == 0
    else:
        assert line_geom_id == -1


def test_generate_field_lines_mesh_caches_and_omits_goal_back(tmp_path):
    cfg = load_field_config("hsl_kid")
    assert cfg.map_generator_config_path is not None
    mesh_a = generate_field_lines_mesh(cfg.map_generator_config_path, cfg.name, cache_dir=tmp_path)
    mesh_b = generate_field_lines_mesh(cfg.map_generator_config_path, cfg.name, cache_dir=tmp_path)
    assert mesh_a == mesh_b
    assert mesh_a.is_file()
    assert mesh_a.stat().st_size > 0

    # Analytical mesh omits goal_back lines behind the goal line by default
    xs = [float(line.split()[1]) for line in mesh_a.read_text().splitlines() if line.startswith("v ")]
    assert max(xs) < cfg.length / 2.0 + 0.1
    assert min(xs) > -(cfg.length / 2.0 + 0.1)
