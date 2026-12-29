import math

import mujoco
import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.motion_faker import DEFAULT_BASE_HEIGHT, compute_camera_optical_transform
from bitbots_mujoco_sim.robot import Robot
from bitbots_mujoco_sim.world import KINEMATIC_CAPSULE_MODEL, generate_world_xml
from transforms3d.quaternions import quat2mat


@pytest.mark.parametrize("robot_type", [KINEMATIC_CAPSULE_MODEL, "piplus"])
def test_kinematic_world_loads_and_matches_camera_fk(robot_type):
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((1, 1), pkg_share, robot_type, field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))
    data = mujoco.MjData(model)

    robots = [Robot(model, data, idx, create_camera_renderer=False, kinematic=True) for idx in (0, 1)]
    for rob in robots:
        assert rob.freejoint_qpos_adr >= 0
        assert rob.head_yaw_qpos_adr >= 0
        assert rob.head_pitch_qpos_adr >= 0

    # Pose robot 0 at origin facing +x with known head pan/tilt and verify camera FK matches MuJoCo
    rob0 = robots[0]
    data.qpos[rob0.freejoint_qpos_adr : rob0.freejoint_qpos_adr + 7] = [
        0.0,
        0.0,
        DEFAULT_BASE_HEIGHT,
        1.0,
        0.0,
        0.0,
        0.0,
    ]
    data.qpos[rob0.head_yaw_qpos_adr] = 0.25
    data.qpos[rob0.head_pitch_qpos_adr] = 0.35
    if len(rob0.pinned_qpos_indices) > 0:
        data.qpos[rob0.pinned_qpos_indices] = 0.0
    mujoco.mj_forward(model, data)

    expected_trans = data.cam_xpos[rob0.camera.id] - data.xpos[rob0.base_body_id]
    expected_rot = data.cam_xmat[rob0.camera.id].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
    trans, quat = compute_camera_optical_transform(0.25, 0.35)
    np.testing.assert_allclose(trans, expected_trans, atol=1e-6)
    np.testing.assert_allclose(quat2mat(quat), expected_rot, atol=1e-6)


def test_kinematic_capsule_has_minimal_dofs():
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((2, 2), pkg_share, KINEMATIC_CAPSULE_MODEL, field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))
    # 4 robots * (1 freejoint + 2 head hinges) + 1 ball freejoint = 13 joints total
    assert model.njnt == 13
    # No STL robot meshes loaded (only the field_lines mesh)
    assert model.nmesh <= 1


def test_kinematic_ball_remains_stable_at_50hz():
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((1, 0), pkg_share, KINEMATIC_CAPSULE_MODEL, field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))
    model.opt.timestep = 0.02
    ball_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ball")
    model.geom_solref[ball_geom_id] = [0.04, 1.0]
    data = mujoco.MjData(model)
    ball_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "ball-root")
    qpos_adr = int(model.jnt_qposadr[ball_jnt_id])
    dof_adr = int(model.jnt_dofadr[ball_jnt_id])
    data.qvel[dof_adr] = 3.5

    for _ in range(100):  # 2.0 s
        mujoco.mj_step(model, data)

    assert math.isfinite(float(data.qpos[qpos_adr]))
    assert float(data.qpos[qpos_adr]) > 1.0
    assert float(data.qpos[qpos_adr + 2]) == pytest.approx(0.07, abs=0.02)
