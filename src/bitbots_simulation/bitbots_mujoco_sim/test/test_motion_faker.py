import math

import mujoco
import numpy as np
import pytest
from bitbots_mujoco_sim.motion_faker import (
    DEFAULT_BASE_HEIGHT,
    HEAD_PITCH_LIMITS,
    HEAD_YAW_LIMITS,
    clamp_cmd_vel,
    compute_camera_optical_transform,
    compute_head_target_for_point,
    compute_kick_approach_and_impulse,
    compute_relative_odom_pose,
    smooth_velocity,
    step_head_controller,
)
from transforms3d.quaternions import quat2mat

from bitbots_msgs.msg import HeadMode


def test_clamp_cmd_vel_enforces_walking_bounds():
    assert clamp_cmd_vel(2.5, -1.0, 3.0) == (1.0, -0.3, 1.0)
    assert clamp_cmd_vel(-2.0, 0.8, -2.5) == (-0.9, 0.3, -1.0)
    assert clamp_cmd_vel(0.4, 0.1, -0.2) == (0.4, 0.1, -0.2)


def test_smooth_velocity_exponential_convergence():
    cur = (0.0, 0.0, 0.0)
    target = (1.0, -0.2, 0.5)
    after_tau = smooth_velocity(cur, target, dt=0.1, tau=0.1)
    expected_factor = 1.0 - math.exp(-1.0)
    assert after_tau[0] == pytest.approx(expected_factor)
    assert after_tau[1] == pytest.approx(-0.2 * expected_factor)
    assert after_tau[2] == pytest.approx(0.5 * expected_factor)
    assert smooth_velocity(cur, target, dt=0.1, tau=0.0) == target


@pytest.mark.parametrize("head_yaw,head_pitch", [(0.0, 0.0), (0.3, 0.4), (-0.9, 0.7), (1.2, -0.5)])
def test_camera_optical_transform_matches_mujoco_pi_plus(head_yaw, head_pitch):
    from pathlib import Path

    from ament_index_python.packages import get_package_share_directory

    xml_path = Path(get_package_share_directory("bitbots_mujoco_sim")) / "xml" / "pi_plus.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    data.qpos[:] = 0.0
    data.qpos[2] = DEFAULT_BASE_HEIGHT
    data.qpos[3] = 1.0
    yaw_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "head_yaw_joint")
    pitch_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "head_pitch_joint")
    data.qpos[model.jnt_qposadr[yaw_id]] = head_yaw
    data.qpos[model.jnt_qposadr[pitch_id]] = head_pitch
    mujoco.mj_forward(model, data)

    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    expected_trans = data.cam_xpos[cam_id] - data.xpos[base_id]
    expected_rot = data.cam_xmat[cam_id].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])

    trans, quat = compute_camera_optical_transform(head_yaw, head_pitch)
    np.testing.assert_allclose(trans, expected_trans, atol=1e-6)
    np.testing.assert_allclose(quat2mat(quat), expected_rot, atol=1e-6)


def test_head_controller_tracks_ball_and_respects_limits():
    # Ball on the ground 1.5 m ahead and 0.4 m to the left (z=-0.315 in base_link)
    ball = np.array([1.5, 0.4, -0.315])
    yaw, pitch = compute_head_target_for_point(ball)
    assert yaw > 0.0  # left is +yaw
    assert pitch > 0.0  # downward is +pitch
    assert HEAD_YAW_LIMITS[0] <= yaw <= HEAD_YAW_LIMITS[1]
    assert HEAD_PITCH_LIMITS[0] <= pitch <= HEAD_PITCH_LIMITS[1]

    # Slew rate limits movement per step
    ny, npitch = step_head_controller(
        0.0, 0.0, HeadMode.TRACK_BALL, sim_time_s=1.0, dt=0.05, ball_in_base=ball, max_speed=2.0
    )
    assert abs(ny) <= 0.1 + 1e-9
    assert abs(npitch) <= 0.1 + 1e-9

    # DONT_MOVE holds angles
    assert step_head_controller(0.4, 0.2, HeadMode.DONT_MOVE, sim_time_s=5.0, dt=0.1) == (0.4, 0.2)


def test_relative_odom_pose_starts_at_origin_and_tracks_motion():
    ox, oy, oz, oyaw = compute_relative_odom_pose(1.0, -2.0, math.pi / 2, 1.0, -2.0, 0.385, math.pi / 2)
    assert (ox, oy, oz, oyaw) == pytest.approx((0.0, 0.0, 0.385, 0.0), abs=1e-9)

    # Moving +1 m in world +y when spawn yaw is +pi/2 is +1 m forward in odom +x
    ox, oy, oz, oyaw = compute_relative_odom_pose(1.0, -2.0, math.pi / 2, 1.0, -1.0, 0.385, math.pi)
    assert (ox, oy, oz, oyaw) == pytest.approx((1.0, 0.0, 0.385, math.pi / 2), abs=1e-9)


def test_kick_approach_and_impulse():
    # Farther than contact_radius -> returns approach velocity, no impulse yet
    cmd, imp = compute_kick_approach_and_impulse((0.55, 0.05), 0.0, strength=3.0)
    assert cmd is not None and cmd[0] > 0.0
    assert imp is None

    # Within contact_radius -> fires ball impulse along kick_dir_body
    cmd, imp = compute_kick_approach_and_impulse((0.18, 0.0), math.pi / 4, strength=4.0)
    assert cmd is None
    assert imp is not None
    assert math.hypot(imp[0], imp[1]) == pytest.approx(4.0)
    assert math.atan2(imp[1], imp[0]) == pytest.approx(math.pi / 4)

    # Beyond max_reach -> neither approach nor impulse
    assert compute_kick_approach_and_impulse((2.5, 0.0), 0.0, strength=3.0) == (None, None)
    assert compute_kick_approach_and_impulse(None, 0.0, strength=3.0) == (None, None)
