from pathlib import Path

import mujoco
import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.game_setup import compute_robot_metadata, load_field_dimensions
from bitbots_mujoco_sim.world import (
    BASE_TEAM_ID,
    PIPLUS_MODEL,
    PIPLUS_SIMPLE_MODEL,
    PIPLUS_SIMPLE_XML,
    PIPLUS_XML,
    compute_robot_poses,
    generate_world_xml,
)
from game_controller import Side


def test_compute_robot_metadata_single_team():
    metadata = compute_robot_metadata((2, 0), 9.0, 6.0)
    poses = compute_robot_poses((2, 0), 9.0, 6.0)

    assert len(metadata) == 2
    assert metadata[0].team_index == 0
    assert metadata[0].side == Side.HOME
    assert metadata[0].bot_id == 1
    assert metadata[0].team_id == BASE_TEAM_ID
    assert metadata[0].role == "offense"
    assert metadata[0].walk_in_pose == poses[0]
    assert metadata[0].walk_in_pose[0] < 0.0

    assert metadata[1].side == Side.HOME
    assert metadata[1].bot_id == 2
    assert metadata[1].role == "goalie"
    assert metadata[1].walk_in_pose == poses[1]


def test_compute_robot_metadata_two_teams():
    metadata = compute_robot_metadata((2, 3), 9.0, 6.0)
    poses = compute_robot_poses((2, 3), 9.0, 6.0)

    assert len(metadata) == 5
    home_players = [m for m in metadata if m.side == Side.HOME]
    away_players = [m for m in metadata if m.side == Side.AWAY]

    assert [p.bot_id for p in home_players] == [1, 2]
    assert [p.bot_id for p in away_players] == [1, 2, 3]
    assert all(p.team_id == BASE_TEAM_ID for p in home_players)
    assert all(p.team_id == BASE_TEAM_ID + 1 for p in away_players)
    assert all(p.walk_in_pose[0] < 0.0 for p in home_players)
    assert all(p.walk_in_pose[0] > 0.0 for p in away_players)
    assert [m.walk_in_pose for m in metadata] == poses


def test_load_field_dimensions_hsl_kid():
    sim_share = get_package_share_directory("bitbots_mujoco_sim")
    world_file = generate_world_xml((1, 0), sim_share, "piplus", 9.0, 6.0)
    model = mujoco.MjModel.from_xml_path(str(world_file))

    dims = load_field_dimensions("hsl_kid", model)

    assert dims.length == pytest.approx(9.0)
    assert dims.width == pytest.approx(6.0)
    assert dims.goal_width == pytest.approx(1.85)
    assert dims.goal_height == pytest.approx(1.20)
    assert dims.goal_area_length == pytest.approx(1.0)
    assert dims.goal_area_width == pytest.approx(3.0)
    assert dims.penalty_area_length == pytest.approx(2.0)
    assert dims.penalty_area_width == pytest.approx(4.0)
    assert dims.penalty_mark_distance == pytest.approx(1.5)
    assert dims.center_circle_radius == pytest.approx(0.75)
    assert dims.border_strip_width == pytest.approx(1.0)
    assert dims.mark_radius == pytest.approx(0.05)
    assert dims.line_width == pytest.approx(0.05)
    assert dims.ball_radius == pytest.approx(0.07)


def test_load_field_dimensions_rejects_missing_map_generator_config(tmp_path):
    sim_share = get_package_share_directory("bitbots_mujoco_sim")
    world_file = generate_world_xml((1, 0), sim_share, "piplus", field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_file))

    (tmp_path / "config" / "fields" / "no_map_field").mkdir(parents=True)
    with pytest.raises(ValueError, match="map_generator_config"):
        load_field_dimensions("no_map_field", model, blackboard_share=tmp_path)

    with pytest.raises(ValueError, match="does not exist"):
        load_field_dimensions("nonexistent_field", model, blackboard_share=tmp_path)


def test_load_field_dimensions_rejects_missing_ball_or_goal():
    model_no_ball = mujoco.MjModel.from_xml_string(
        """
        <mujoco>
          <worldbody>
            <body name="goal_frame_0" pos="4.5 0 0">
              <geom type="cylinder" size="0.05 0.9" pos="0 0 1.25"/>
            </body>
          </worldbody>
        </mujoco>
        """
    )
    with pytest.raises(ValueError, match="ball"):
        load_field_dimensions("hsl_kid", model_no_ball)

    model_no_goal = mujoco.MjModel.from_xml_string(
        """
        <mujoco>
          <worldbody>
            <body name="ball" pos="0 0 0.07">
              <geom name="ball" type="sphere" size="0.07"/>
            </body>
          </worldbody>
        </mujoco>
        """
    )
    with pytest.raises(ValueError, match="goal_frame"):
        load_field_dimensions("hsl_kid", model_no_goal)


def test_piplus_simple_matches_default_physics_with_reduced_meshes():
    sim_share = Path(get_package_share_directory("bitbots_mujoco_sim"))
    full_model = mujoco.MjModel.from_xml_path(str(sim_share / "xml" / PIPLUS_XML))
    simple_model = mujoco.MjModel.from_xml_path(str(sim_share / "xml" / PIPLUS_SIMPLE_XML))

    assert (
        simple_model.nq,
        simple_model.nv,
        simple_model.nu,
        simple_model.nbody,
        simple_model.njnt,
        simple_model.ngeom,
        simple_model.nsensor,
    ) == (
        full_model.nq,
        full_model.nv,
        full_model.nu,
        full_model.nbody,
        full_model.njnt,
        full_model.ngeom,
        full_model.nsensor,
    )
    assert np.allclose(simple_model.key_qpos, full_model.key_qpos)
    assert np.allclose(simple_model.key_ctrl, full_model.key_ctrl)
    assert int(simple_model.mesh_facenum.sum()) * 20 < int(full_model.mesh_facenum.sum())

    world_simple = generate_world_xml((2, 2), str(sim_share), PIPLUS_SIMPLE_MODEL, field_name="hsl_kid")
    world_simple_text = world_simple.read_text(encoding="utf-8")
    assert PIPLUS_SIMPLE_XML in world_simple_text
    assert PIPLUS_XML not in world_simple_text
    compiled = mujoco.MjModel.from_xml_path(str(world_simple))
    assert compiled.nq > 0

    world_default = generate_world_xml((1, 0), str(sim_share), PIPLUS_MODEL, field_name="hsl_kid")
    assert PIPLUS_XML in world_default.read_text(encoding="utf-8")
