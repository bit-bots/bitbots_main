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
    # 4 robots * (1 freejoint + 2 head hinges + 4 foot slides) + 1 ball freejoint = 29 joints total
    assert model.njnt == 29
    # No STL robot meshes loaded (only the field_lines mesh)
    assert model.nmesh <= 1


@pytest.mark.parametrize("robot_type", [KINEMATIC_CAPSULE_MODEL, "piplus"])
def test_kinematic_moving_feet_tap_ball_and_avoid_floor_contacts(robot_type):
    from bitbots_mujoco_sim.simulation import (
        KINEMATIC_BALL_SOLREF,
        KINEMATIC_GAIT_CADENCE_HZ,
        KINEMATIC_TIMESTEP,
        compute_kinematic_foot_slides,
        compute_kinematic_piplus_legs,
    )

    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((1, 0), pkg_share, robot_type, field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))
    model.opt.timestep = KINEMATIC_TIMESTEP
    ball_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ball")
    model.geom_solref[ball_geom_id] = KINEMATIC_BALL_SOLREF
    model.geom_contype[ball_geom_id] = 3
    model.geom_conaffinity[ball_geom_id] = 1
    data = mujoco.MjData(model)

    rob = Robot(model, data, 0, create_camera_renderer=False, kinematic=True)
    if robot_type == KINEMATIC_CAPSULE_MODEL:
        assert len(rob.kin_foot_slide_qpos) == 4
        assert len(rob.kin_leg_qpos) == 0
    else:
        assert len(rob.kin_foot_slide_qpos) == 0
        assert len(rob.kin_leg_qpos) == 10

    ball_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "ball-root")
    ball_qadr = int(model.jnt_qposadr[ball_jnt_id])
    ball_dadr = int(model.jnt_dofadr[ball_jnt_id])
    pitch_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pitch")
    robot_geoms = set(rob.collision_geom_ids)
    assert len(robot_geoms) >= 2

    # Place ball ahead of robot's left foot so walking forward taps the ball cleanly.
    rx, ry, vx = 0.0, 0.0, 0.5
    data.qpos[ball_qadr : ball_qadr + 3] = [0.22, 0.08, 0.07]
    data.qvel[ball_dadr : ball_dadr + 6] = 0.0

    omega = math.tau * KINEMATIC_GAIT_CADENCE_HZ
    gait_phase = 0.0
    max_ball_vx = 0.0
    saw_robot_ball_contact = False

    for _ in range(40):  # 0.8 s
        rx += vx * KINEMATIC_TIMESTEP
        gait_phase = (gait_phase + omega * KINEMATIC_TIMESTEP) % math.tau
        data.qpos[rob.freejoint_qpos_adr : rob.freejoint_qpos_adr + 7] = [
            rx,
            ry,
            DEFAULT_BASE_HEIGHT,
            1.0,
            0.0,
            0.0,
            0.0,
        ]
        data.qvel[rob.freejoint_dof_adr : rob.freejoint_dof_adr + 6] = [vx, 0.0, 0.0, 0.0, 0.0, 0.0]
        if len(rob.kin_foot_slide_qpos) > 0:
            qpos, qvel = compute_kinematic_foot_slides(gait_phase, vx, 0.0, walking=True)
            data.qpos[rob.kin_foot_slide_qpos] = qpos
            data.qvel[rob.kin_foot_slide_dof] = qvel
        if len(rob.kin_leg_qpos) > 0:
            qpos, qvel = compute_kinematic_piplus_legs(gait_phase, vx, 0.0, walking=True)
            data.qpos[rob.kin_leg_qpos] = qpos
            data.qvel[rob.kin_leg_dof] = qvel
        if len(rob.pinned_qpos_indices) > 0:
            data.qpos[rob.pinned_qpos_indices] = 0.0
            data.qvel[rob.pinned_dof_indices] = 0.0

        mujoco.mj_step(model, data)

        for ci in range(data.ncon):
            g1 = int(data.contact[ci].geom1)
            g2 = int(data.contact[ci].geom2)
            # Kinematic feet must never collide with the floor.
            assert not ((g1 in robot_geoms and g2 == pitch_geom_id) or (g2 in robot_geoms and g1 == pitch_geom_id))
            if (g1 == ball_geom_id and g2 in robot_geoms) or (g2 == ball_geom_id and g1 in robot_geoms):
                saw_robot_ball_contact = True

        max_ball_vx = max(max_ball_vx, float(data.qvel[ball_dadr]))

    assert saw_robot_ball_contact
    assert max_ball_vx > 0.6
    assert float(data.qpos[ball_qadr]) > 0.6
    assert math.isfinite(float(data.qpos[ball_qadr + 2]))
    assert 0.04 <= float(data.qpos[ball_qadr + 2]) <= 0.35


@pytest.mark.parametrize("robot_type", [KINEMATIC_CAPSULE_MODEL, "piplus"])
def test_kinematic_moving_feet_head_on_duel_breaks_away(robot_type):
    from bitbots_mujoco_sim.simulation import (
        KINEMATIC_BALL_SOLREF,
        KINEMATIC_GAIT_CADENCE_HZ,
        KINEMATIC_ROBOT_RADIUS,
        KINEMATIC_TIMESTEP,
        compute_kinematic_foot_slides,
        compute_kinematic_piplus_legs,
    )
    from transforms3d.euler import euler2quat

    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((1, 1), pkg_share, robot_type, field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))
    model.opt.timestep = KINEMATIC_TIMESTEP
    ball_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ball")
    model.geom_solref[ball_geom_id] = KINEMATIC_BALL_SOLREF
    model.geom_contype[ball_geom_id] = 3
    model.geom_conaffinity[ball_geom_id] = 1
    data = mujoco.MjData(model)

    r0 = Robot(model, data, 0, create_camera_renderer=False, kinematic=True)
    r1 = Robot(model, data, 1, create_camera_renderer=False, kinematic=True)
    r0_geoms = set(r0.collision_geom_ids)
    r1_geoms = set(r1.collision_geom_ids)

    ball_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "ball-root")
    ball_qadr = int(model.jnt_qposadr[ball_jnt_id])
    ball_dadr = int(model.jnt_dofadr[ball_jnt_id])
    data.qpos[ball_qadr : ball_qadr + 3] = [0.0, 0.02, 0.07]
    data.qvel[ball_dadr : ball_dadr + 6] = 0.0

    # Two robots walking head-on into the ball with slightly different phases
    poses = [[-0.20, 0.0, 0.0, 0.0], [0.20, 0.0, math.pi, 0.6]]  # [x, y, yaw, phase]
    omega = math.tau * KINEMATIC_GAIT_CADENCE_HZ
    max_ball_escape = 0.0

    for _ in range(100):  # 2.0 s
        for p in poses:
            p[0] += 0.35 * math.cos(p[2]) * KINEMATIC_TIMESTEP
            p[3] = (p[3] + omega * KINEMATIC_TIMESTEP) % math.tau
        dx = poses[1][0] - poses[0][0]
        dy = poses[1][1] - poses[0][1]
        dist = math.hypot(dx, dy)
        min_d = 2.0 * KINEMATIC_ROBOT_RADIUS
        if dist < min_d:
            nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
            push = 0.5 * (min_d - dist)
            poses[0][0] -= nx * push
            poses[1][0] += nx * push

        for rob, p in ((r0, poses[0]), (r1, poses[1])):
            q = euler2quat(0.0, 0.0, p[2], axes="sxyz")
            data.qpos[rob.freejoint_qpos_adr : rob.freejoint_qpos_adr + 7] = [p[0], p[1], DEFAULT_BASE_HEIGHT, *q]
            data.qvel[rob.freejoint_dof_adr : rob.freejoint_dof_adr + 6] = [
                0.35 * math.cos(p[2]),
                0.35 * math.sin(p[2]),
                0.0,
                0.0,
                0.0,
                0.0,
            ]
            if len(rob.kin_foot_slide_qpos) > 0:
                qpos, qvel = compute_kinematic_foot_slides(p[3], 0.35, 0.0, walking=True)
                data.qpos[rob.kin_foot_slide_qpos] = qpos
                data.qvel[rob.kin_foot_slide_dof] = qvel
            if len(rob.kin_leg_qpos) > 0:
                qpos, qvel = compute_kinematic_piplus_legs(p[3], 0.35, 0.0, walking=True)
                data.qpos[rob.kin_leg_qpos] = qpos
                data.qvel[rob.kin_leg_dof] = qvel
            if len(rob.pinned_qpos_indices) > 0:
                data.qpos[rob.pinned_qpos_indices] = 0.0
                data.qvel[rob.pinned_dof_indices] = 0.0

        mujoco.mj_step(model, data)

        for ci in range(data.ncon):
            g1 = int(data.contact[ci].geom1)
            g2 = int(data.contact[ci].geom2)
            # Kinematic feet must never collide with another robot's feet.
            assert not ((g1 in r0_geoms and g2 in r1_geoms) or (g2 in r0_geoms and g1 in r1_geoms))

        bx, by = float(data.qpos[ball_qadr]), float(data.qpos[ball_qadr + 1])
        mid_x = 0.5 * (poses[0][0] + poses[1][0])
        mid_y = 0.5 * (poses[0][1] + poses[1][1])
        max_ball_escape = max(max_ball_escape, math.hypot(bx - mid_x, by - mid_y))

    # Ball escapes beyond the combined robot + ball envelope (0.15 + 0.07 = 0.22 m)
    assert max_ball_escape > 0.22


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
