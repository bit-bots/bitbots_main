import numpy as np
import pytest
import rclpy
from bitbots_mujoco_sim.camera import CAMERA_FX, CAMERA_FY, CAMERA_HEIGHT, CAMERA_WIDTH
from bitbots_mujoco_sim.perception_faker import (
    DEFAULT_ROBOT_BB_SIZE,
    PerceptionFaker,
    build_fake_balls_msg,
    build_fake_robots_msg,
)
from bitbots_mujoco_sim.projection import world_to_base_quaternion
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from sensor_msgs.msg import CameraInfo
from soccer_vision_attribute_msgs.msg import Robot as RobotAttribute
from transforms3d.euler import euler2quat, quat2euler


def make_camera_info(frame_id: str = "zed_left_camera_optical_frame") -> CameraInfo:
    cx = (CAMERA_WIDTH - 1) / 2.0
    cy = (CAMERA_HEIGHT - 1) / 2.0
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.width = CAMERA_WIDTH
    msg.height = CAMERA_HEIGHT
    msg.k = [CAMERA_FX, 0.0, cx, 0.0, CAMERA_FY, cy, 0.0, 0.0, 1.0]
    return msg


def make_pose(x: float, y: float, z: float, yaw: float = 0.0, roll: float = 0.0, pitch: float = 0.0) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    q = euler2quat(roll, pitch, yaw, axes="sxyz")
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = q
    return pose


def make_forward_optical_from_base(cam_offset_in_base: tuple[float, float, float] = (0.0, 0.0, 0.1)):
    """Return (trans, rot) mapping base_link (+x fwd, +y left, +z up) -> optical (+x right, +y down, +z fwd)."""
    rot = np.array(
        [
            [0.0, -1.0, 0.0],
            [0.0, 0.0, -1.0],
            [1.0, 0.0, 0.0],
        ],
        dtype=float,
    )
    trans = -(rot @ np.array(cam_offset_in_base, dtype=float))
    return trans, rot


def test_build_fake_balls_msg_fov_gated_and_omniscient():
    stamp = TimeMsg(sec=5, nanosec=123)
    info = make_camera_info()
    trans, rot = make_forward_optical_from_base((0.0, 0.0, 0.1))
    observer = make_pose(1.0, 0.0, 0.4, yaw=0.0)

    front_ball = make_pose(3.0, -0.2, 0.07)
    msg = build_fake_balls_msg(
        stamp=stamp,
        frame_id="base_link",
        observer_pose=observer,
        ball_pose=front_ball,
        camera_info=info,
        optical_from_base_trans=trans,
        optical_from_base_rot=rot,
        fov_gated=True,
    )
    assert msg.header.frame_id == "base_link"
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (5, 123)
    assert len(msg.balls) == 1
    assert (msg.balls[0].center.x, msg.balls[0].center.y, msg.balls[0].center.z) == pytest.approx((2.0, -0.2, -0.33))
    assert msg.balls[0].confidence.confidence == pytest.approx(1.0)

    behind_ball = make_pose(-1.0, 0.0, 0.07)
    empty_msg = build_fake_balls_msg(
        stamp=stamp,
        frame_id="base_link",
        observer_pose=observer,
        ball_pose=behind_ball,
        camera_info=info,
        optical_from_base_trans=trans,
        optical_from_base_rot=rot,
        fov_gated=True,
    )
    assert len(empty_msg.balls) == 0
    assert empty_msg.header.frame_id == "base_link"

    omni_msg = build_fake_balls_msg(
        stamp=stamp,
        frame_id="base_link",
        observer_pose=observer,
        ball_pose=behind_ball,
        camera_info=info,
        fov_gated=False,
    )
    assert len(omni_msg.balls) == 1
    assert (omni_msg.balls[0].center.x, omni_msg.balls[0].center.y) == pytest.approx((-2.0, 0.0))


def test_build_fake_balls_msg_applies_xy_noise_only():
    stamp = TimeMsg(sec=1, nanosec=0)
    info = make_camera_info()
    trans, rot = make_forward_optical_from_base()
    observer = make_pose(0.0, 0.0, 0.4)
    ball = make_pose(2.0, 0.0, 0.07)
    msg = build_fake_balls_msg(
        stamp=stamp,
        frame_id="base_link",
        observer_pose=observer,
        ball_pose=ball,
        camera_info=info,
        optical_from_base_trans=trans,
        optical_from_base_rot=rot,
        fov_gated=True,
        noise_stddev=0.1,
        rng=np.random.default_rng(42),
    )
    assert len(msg.balls) == 1
    assert msg.balls[0].center.z == pytest.approx(-0.33)
    assert msg.balls[0].center.x != pytest.approx(2.0)


def test_build_fake_robots_msg_excludes_self_and_transforms_pose():
    stamp = TimeMsg(sec=2, nanosec=0)
    info = make_camera_info()
    trans, rot = make_forward_optical_from_base((0.0, 0.0, 0.1))

    # Observer at (0, 0, 0.4) facing +y (yaw = +pi/2)
    observer = make_pose(0.0, 0.0, 0.4, yaw=np.pi / 2)
    robot_front = make_pose(-0.3, 3.0, 0.4, yaw=np.pi)
    robot_behind = make_pose(0.0, -2.0, 0.4, yaw=0.0)
    robot_poses = [observer, robot_front, robot_behind]

    msg = build_fake_robots_msg(
        stamp=stamp,
        frame_id="base_link",
        observer_pose=observer,
        robot_poses=robot_poses,
        camera_info=info,
        optical_from_base_trans=trans,
        optical_from_base_rot=rot,
        fov_gated=True,
    )
    assert len(msg.robots) == 1
    det = msg.robots[0]
    assert det.attributes.team == RobotAttribute.TEAM_UNKNOWN
    assert det.attributes.player_number == RobotAttribute.NUMBER_UNKNOWN
    assert (det.bb.size.x, det.bb.size.y, det.bb.size.z) == pytest.approx(DEFAULT_ROBOT_BB_SIZE)
    # World (-0.3, 3.0) with observer facing +y -> forward x=3.0, left y=+0.3
    assert (det.bb.center.position.x, det.bb.center.position.y) == pytest.approx((3.0, 0.3))
    o = det.bb.center.orientation
    _, _, rel_yaw = quat2euler([o.w, o.x, o.y, o.z], axes="sxyz")
    assert rel_yaw == pytest.approx(np.pi / 2)

    omni_msg = build_fake_robots_msg(
        stamp=stamp,
        frame_id="base_link",
        observer_pose=observer,
        robot_poses=robot_poses,
        camera_info=info,
        fov_gated=False,
    )
    assert len(omni_msg.robots) == 2


def test_world_to_base_quaternion_identity_when_aligned():
    q = np.asarray(euler2quat(0.1, -0.2, 0.7, axes="sxyz"), dtype=float)
    rel = world_to_base_quaternion(q, q)
    assert rel == pytest.approx([1.0, 0.0, 0.0, 0.0], abs=1e-9)


@pytest.fixture
def omniscient_faker(monkeypatch):
    """Provide a perception faker without FOV gating and the robot messages it publishes."""
    rclpy.init(args=["--ros-args", "-p", "fov_gated:=false"])
    node = PerceptionFaker()
    published = []
    monkeypatch.setattr(node.robots_pub, "publish", published.append)
    yield node, published
    node.destroy_node()
    rclpy.shutdown()


def send_step(node: PerceptionFaker, sec: int, nanosec: int, poses: list[Pose]) -> None:
    """Send the ground truth of one simulation step, with the observer being the first robot."""
    robots = PoseArray()
    robots.header.stamp = TimeMsg(sec=sec, nanosec=nanosec)
    robots.poses = poses
    node._robots_callback(robots)
    observer = PoseStamped()
    observer.header.stamp = robots.header.stamp
    observer.pose = poses[0]
    node._pose_callback(observer)


def test_moving_robot_does_not_detect_itself(omniscient_faker):
    node, published = omniscient_faker
    other = make_pose(2.0, 0.0, 0.4)

    # The robots of a later step arrive before the observer pose of the current step
    current, later = PoseArray(), PoseArray()
    current.header.stamp = TimeMsg(sec=1, nanosec=0)
    current.poses = [make_pose(0.0, 0.0, 0.4), other]
    later.header.stamp = TimeMsg(sec=1, nanosec=10_000_000)
    later.poses = [make_pose(0.003, 0.0, 0.4), other]
    node._robots_callback(current)
    node._robots_callback(later)
    observer = PoseStamped()
    observer.header.stamp = current.header.stamp
    observer.pose = current.poses[0]
    node._pose_callback(observer)

    assert len(published) == 1
    assert [robot.bb.center.position.x for robot in published[0].robots] == pytest.approx([2.0])


def test_keeps_publishing_after_simulator_restart(omniscient_faker):
    node, published = omniscient_faker
    poses = [make_pose(0.0, 0.0, 0.4), make_pose(2.0, 0.0, 0.4)]
    send_step(node, 600, 0, poses)
    # Suppressed by the rate limit
    send_step(node, 600, 10_000_000, poses)
    assert len(published) == 1

    send_step(node, 0, 10_000_000, poses)
    assert len(published) == 2
    assert published[-1].header.stamp == TimeMsg(sec=0, nanosec=10_000_000)
