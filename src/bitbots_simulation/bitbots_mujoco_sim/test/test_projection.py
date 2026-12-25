import numpy as np
import pytest
from bitbots_mujoco_sim.projection import (
    base_to_optical_point,
    is_visible_in_optical_frame,
    pose_to_pos_quat,
    project_optical_point,
    world_to_base_point,
    world_to_optical_transform,
)
from geometry_msgs.msg import Pose
from sensor_msgs.msg import CameraInfo
from transforms3d.euler import euler2quat
from transforms3d.quaternions import quat2mat


def make_pose(x: float, y: float, z: float, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    q = euler2quat(roll, pitch, yaw, axes="sxyz")
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = q
    return pose


def make_camera_info(width: int = 672, height: int = 376, fx: float = 360.0, fy: float = 360.0) -> CameraInfo:
    info = CameraInfo()
    info.header.frame_id = "zed_left_camera_optical_frame"
    info.width = width
    info.height = height
    cx = (width - 1) / 2.0
    cy = (height - 1) / 2.0
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    return info


def make_forward_optical_from_base() -> tuple[np.ndarray, np.ndarray]:
    """Return optical_from_base (trans, rot) for a forward-looking camera at base origin."""
    rot = np.array(
        [
            [0.0, -1.0, 0.0],
            [0.0, 0.0, -1.0],
            [1.0, 0.0, 0.0],
        ],
        dtype=float,
    )
    return np.zeros(3, dtype=float), rot


def test_project_optical_point_center_and_behind_camera():
    cam_info = make_camera_info()
    projected = project_optical_point(np.array([0.0, 0.0, 2.0]), cam_info)
    assert projected is not None
    u, v, depth = projected
    assert u == pytest.approx(cam_info.k[2])
    assert v == pytest.approx(cam_info.k[5])
    assert depth == pytest.approx(2.0)

    assert project_optical_point(np.array([0.0, 0.0, 0.0]), cam_info) is None
    assert project_optical_point(np.array([0.0, 0.0, -1.0]), cam_info) is None


def test_world_to_optical_transform_matches_two_step_projection():
    observer = make_pose(1.5, -0.7, 0.38, roll=0.05, pitch=-0.03, yaw=0.9)
    base_pos, base_quat = pose_to_pos_quat(observer)
    base_rot = quat2mat(base_quat)
    opt_trans, opt_rot = make_forward_optical_from_base()
    opt_trans = np.array([0.04, -0.02, -0.25], dtype=float)

    rot_cw, trans_cw = world_to_optical_transform(base_pos, base_rot, opt_trans, opt_rot)
    point_world = np.array([3.2, 0.8, 0.07], dtype=float)

    direct = rot_cw @ point_world + trans_cw
    two_step = base_to_optical_point(world_to_base_point(point_world, base_pos, base_rot), opt_trans, opt_rot)
    np.testing.assert_allclose(direct, two_step, atol=1e-12)


def test_is_visible_in_optical_frame_respects_frustum_and_range():
    cam_info = make_camera_info()
    opt_trans, opt_rot = make_forward_optical_from_base()

    assert is_visible_in_optical_frame(np.array([2.0, 0.0, 0.0]), opt_trans, opt_rot, cam_info)
    assert not is_visible_in_optical_frame(np.array([-2.0, 0.0, 0.0]), opt_trans, opt_rot, cam_info)
    assert not is_visible_in_optical_frame(np.array([1.0, 5.0, 0.0]), opt_trans, opt_rot, cam_info)
    assert not is_visible_in_optical_frame(np.array([4.0, 0.0, 0.0]), opt_trans, opt_rot, cam_info, max_range=3.0)
