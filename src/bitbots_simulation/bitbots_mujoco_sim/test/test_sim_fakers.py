import math
import threading
import time

import mujoco
import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.camera import CAMERA_FX, CAMERA_FY, CAMERA_HEIGHT, CAMERA_WIDTH
from bitbots_mujoco_sim.motion_faker import DEFAULT_BASE_HEIGHT, compute_camera_optical_transform, yaw_from_quaternion
from bitbots_mujoco_sim.projection import base_to_optical_point
from bitbots_mujoco_sim.sim_fakers import (
    FakeLocalizationConfig,
    FakeMotionConfig,
    FakePerceptionConfig,
    RobotFakerAdapter,
    SimFakerManager,
    SimFakersConfig,
    optical_from_base_from_head_angles,
    transform_point_to_base,
)
from bitbots_mujoco_sim.simulation import _MUJOCO_CAM_TO_ROS_OPTICAL
from bitbots_mujoco_sim.world import generate_world_xml
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PointStamped, Pose, PoseWithCovarianceStamped, Twist, Vector3
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Imu
from soccer_vision_3d_msgs.msg import BallArray, RobotArray
from tf2_msgs.msg import TFMessage
from transforms3d.euler import euler2quat
from transforms3d.quaternions import quat2mat

from bitbots_msgs.action import LookAt, PlayAnimation
from bitbots_msgs.msg import RobotControlState


def _make_pose(x: float, y: float, z: float = DEFAULT_BASE_HEIGHT, yaw: float = 0.0) -> Pose:
    p = Pose()
    p.position.x = x
    p.position.y = y
    p.position.z = z
    q = euler2quat(0.0, 0.0, yaw, axes="sxyz")
    p.orientation.w = float(q[0])
    p.orientation.x = float(q[1])
    p.orientation.y = float(q[2])
    p.orientation.z = float(q[3])
    return p


def _make_cam_info() -> CameraInfo:
    cx = (CAMERA_WIDTH - 1) / 2.0
    cy = (CAMERA_HEIGHT - 1) / 2.0
    msg = CameraInfo()
    msg.header.frame_id = "zed_left_camera_optical_frame"
    msg.width = CAMERA_WIDTH
    msg.height = CAMERA_HEIGHT
    msg.k = [CAMERA_FX, 0.0, cx, 0.0, CAMERA_FY, cy, 0.0, 0.0, 1.0]
    msg.p = [CAMERA_FX, 0.0, cx, 0.0, 0.0, CAMERA_FY, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


def test_faker_config_validation():
    with pytest.raises(ValueError):
        FakeMotionConfig(rate=0.0)
    with pytest.raises(ValueError):
        FakeMotionConfig(odom_drift_stddev=-0.1)
    with pytest.raises(ValueError):
        FakePerceptionConfig(max_range=-1.0)
    with pytest.raises(ValueError):
        FakePerceptionConfig(noise_stddev=-0.01)
    with pytest.raises(ValueError):
        FakePerceptionConfig(rate=-5.0)


def test_transform_point_to_base_all_frames():
    odom_pose = (1.0, 2.0, 0.385, math.pi / 2.0)
    map_to_odom = (10.0, 0.0, 0.0, math.pi)

    p_base = transform_point_to_base(
        (0.5, -0.2, 0.1),
        "base_link",
        base_frame="base_link",
        base_footprint_frame="base_footprint",
        odom_frame="odom",
        map_frame="map",
        base_height=0.385,
        odom_pose=odom_pose,
        map_to_odom=map_to_odom,
    )
    assert p_base is not None
    assert np.allclose(p_base, [0.5, -0.2, 0.1])

    p_bf = transform_point_to_base(
        (0.5, -0.2, 0.385),
        "base_footprint",
        base_frame="base_link",
        base_footprint_frame="base_footprint",
        odom_frame="odom",
        map_frame="map",
        base_height=0.385,
        odom_pose=odom_pose,
    )
    assert p_bf is not None
    assert np.allclose(p_bf, [0.5, -0.2, 0.0])

    # In odom, robot is at (1, 2, yaw=+pi/2), so +1m along +y_odom is +1m along +x_base.
    p_odom = transform_point_to_base(
        (1.0, 3.0, 0.385),
        "odom",
        base_frame="base_link",
        base_footprint_frame="base_footprint",
        odom_frame="odom",
        map_frame="map",
        base_height=0.385,
        odom_pose=odom_pose,
    )
    assert p_odom is not None
    assert np.allclose(p_odom, [1.0, 0.0, 0.0], atol=1e-9)

    # map -> odom is translate(10, 0) then rotate(pi), so odom=(1, 3) is map=(9, -3).
    p_map = transform_point_to_base(
        (9.0, -3.0, 0.385),
        "map",
        base_frame="base_link",
        base_footprint_frame="base_footprint",
        odom_frame="odom",
        map_frame="map",
        base_height=0.385,
        odom_pose=odom_pose,
        map_to_odom=map_to_odom,
    )
    assert p_map is not None
    assert np.allclose(p_map, [1.0, 0.0, 0.0], atol=1e-9)

    # Unknown frame returns None instead of fabricating a value.
    assert (
        transform_point_to_base(
            (0.0, 0.0, 0.0),
            "unknown_frame",
            base_frame="base_link",
            base_footprint_frame="base_footprint",
            odom_frame="odom",
            map_frame="map",
            base_height=0.385,
            odom_pose=odom_pose,
            map_to_odom=map_to_odom,
        )
        is None
    )


def test_optical_from_base_matches_mujoco_camera_frame():
    # Analytical inverse consistency
    t_base_opt, q_base_opt = compute_camera_optical_transform(0.3, 0.4)
    t_opt_base, r_opt_base = optical_from_base_from_head_angles(0.3, 0.4)
    p_opt_test = np.array([0.2, -0.1, 1.5])
    p_base_test = quat2mat(q_base_opt) @ p_opt_test + t_base_opt
    assert np.allclose(base_to_optical_point(p_base_test, t_opt_base, r_opt_base), p_opt_test, atol=1e-9)

    # Parity with MuJoCo's actual pi_plus head_camera pose at neutral head angles
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((1, 0), pkg_share, "piplus", field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    cam_id = model.camera("robot_0_head_camera").id
    base_id = model.body("robot_0_base_link").id
    r_wb = data.xmat[base_id].reshape(3, 3)
    t_wb = data.xpos[base_id]
    r_w_opt = data.cam_xmat[cam_id].reshape(3, 3) @ _MUJOCO_CAM_TO_ROS_OPTICAL
    t_w_cam = data.cam_xpos[cam_id]
    r_opt_base_mj = r_w_opt.T @ r_wb
    t_opt_base_mj = r_w_opt.T @ (t_wb - t_w_cam)

    # A point 2m straight ahead of base_link should project to positive depth (+z) near image center.
    p_opt_mj = base_to_optical_point(np.array([2.0, 0.0, 0.25]), t_opt_base_mj, r_opt_base_mj)
    assert p_opt_mj[2] > 1.5
    assert abs(p_opt_mj[0]) < 0.2


def test_in_process_fakers_end_to_end():
    ctx = Context()
    ctx.init(domain_id=57)
    sim_node = Node("test_sim_host", context=ctx)
    obs_node = Node("test_sim_obs", context=ctx)

    applied_vel: list[tuple[float, float, float]] = []
    applied_head: list[tuple[float, float]] = []
    applied_kicks: list[tuple[float, float, float]] = []

    adapters = [
        RobotFakerAdapter(
            index=0,
            namespace="robot11",
            camera_info=_make_cam_info(),
            set_cmd_vel=lambda vx, vy, wz: applied_vel.append((vx, vy, wz)),
            set_head_angles=lambda y, p: applied_head.append((y, p)),
            apply_kick_impulse=lambda vx, vy, vz: applied_kicks.append((vx, vy, vz)),
        ),
        RobotFakerAdapter(
            index=1,
            namespace="robot12",
            camera_info=_make_cam_info(),
        ),
    ]
    cfg = SimFakersConfig(
        enable_motion=True,
        enable_perception=True,
        enable_localization=True,
        field_name="hsl_kid",
        use_namespace=True,
        motion=FakeMotionConfig(animation_duration=0.1, rate=25.0),
        perception=FakePerceptionConfig(fov_gated=True, rate=20.0),
        localization=FakeLocalizationConfig(publish_field_map=True),
    )
    fakers = SimFakerManager(sim_node, adapters, cfg, rng=np.random.default_rng(42))

    got: dict[str, list] = {
        "field_map": [],
        "tf": [],
        "tf_static": [],
        "pose": [],
        "balls": [],
        "robots": [],
        "state": [],
        "imu": [],
    }
    latched_qos = QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
    )
    obs_node.create_subscription(OccupancyGrid, "field/map", lambda m: got["field_map"].append(m), latched_qos)
    obs_node.create_subscription(TFMessage, "robot11/tf", lambda m: got["tf"].append(m), 50)
    obs_node.create_subscription(TFMessage, "robot11/tf_static", lambda m: got["tf_static"].append(m), latched_qos)
    obs_node.create_subscription(BallArray, "robot11/balls_relative", lambda m: got["balls"].append(m), 10)
    obs_node.create_subscription(RobotArray, "robot11/robots_relative", lambda m: got["robots"].append(m), 10)
    obs_node.create_subscription(RobotControlState, "robot11/robot_state", lambda m: got["state"].append(m), 10)
    obs_node.create_subscription(Imu, "robot11/imu/data", lambda m: got["imu"].append(m), 10)
    cmd_pub = obs_node.create_publisher(Twist, "robot11/cmd_vel", 1)
    anim_client = ActionClient(obs_node, PlayAnimation, "robot11/animation")
    look_client = ActionClient(obs_node, LookAt, "robot11/look_at_goal")

    executor = EventsExecutor(context=ctx)
    executor.add_node(sim_node)
    executor.add_node(obs_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        assert anim_client.wait_for_server(timeout_sec=3.0)
        assert look_client.wait_for_server(timeout_sec=3.0)

        # Robot 0 at (-2, 0) facing +x (toward ball at (-0.5, 0) and robot 1 at (0.5, 0))
        poses = [_make_pose(-2.0, 0.0, DEFAULT_BASE_HEIGHT, 0.0), _make_pose(0.5, 0.0, DEFAULT_BASE_HEIGHT, math.pi)]
        ball_pose = _make_pose(-0.5, 0.0, 0.075, 0.0)

        cmd_pub.publish(Twist(linear=Vector3(x=0.6, y=0.0, z=0.0)))
        time.sleep(0.05)

        # Advance 0.20 s of sim time (5 steps at 40 ms)
        for step in range(1, 6):
            t_ns = step * 40_000_000
            stamp = TimeMsg(sec=0, nanosec=t_ns)
            fakers.step_motion(t_ns, stamp, poses)
            fakers.step_perception_and_localization(t_ns, stamp, poses, ball_pose, first_half=True)
            time.sleep(0.01)

        # Send animation action and advance sim time to finish it
        anim_goal_fut = anim_client.send_goal_async(PlayAnimation.Goal(animation="walkready"))
        deadline = time.monotonic() + 2.0
        while not anim_goal_fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        anim_gh = anim_goal_fut.result()
        assert anim_gh.accepted
        anim_res_fut = anim_gh.get_result_async()

        # Send LookAt in map frame (verifies analytical map -> odom -> base_link transform!)
        look_goal = LookAt.Goal()
        look_goal.look_at_position = PointStamped()
        look_goal.look_at_position.header.frame_id = "map"
        look_goal.look_at_position.point.x = -0.5
        look_goal.look_at_position.point.y = 0.0
        look_goal.look_at_position.point.z = 0.1
        look_goal_fut = look_client.send_goal_async(look_goal)
        while not look_goal_fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        look_gh = look_goal_fut.result()
        assert look_gh.accepted
        look_res_fut = look_gh.get_result_async()

        for step in range(6, 25):
            t_ns = step * 40_000_000
            stamp = TimeMsg(sec=t_ns // 1_000_000_000, nanosec=t_ns % 1_000_000_000)
            fakers.step_motion(t_ns, stamp, poses)
            fakers.step_perception_and_localization(t_ns, stamp, poses, ball_pose, first_half=True)
            time.sleep(0.01)

        assert anim_res_fut.done() and anim_res_fut.result().result.successful is True
        assert look_res_fut.done() and look_res_fut.result().result.success is True

        # Verify halftime side flip on localization faker
        assert fakers.localization_fakers[0].flip_side is False
        t_ns = 26 * 40_000_000
        fakers.step_perception_and_localization(
            t_ns, TimeMsg(sec=1, nanosec=40_000_000), poses, ball_pose, first_half=False
        )
        assert fakers.localization_fakers[0].flip_side is True

        # Verify outputs
        assert len(got["field_map"]) >= 1 and got["field_map"][0].info.width > 0
        assert len(got["tf_static"]) >= 1
        static_children = {t.child_frame_id for m in got["tf_static"] for t in m.transforms}
        assert {"base_footprint", "imu_frame"}.issubset(static_children)
        dyn_pairs = {(t.header.frame_id, t.child_frame_id) for m in got["tf"] for t in m.transforms}
        assert ("map", "odom") in dyn_pairs
        assert ("odom", "base_link") in dyn_pairs
        assert ("base_link", "zed_left_camera_optical_frame") in dyn_pairs
        assert any(vx > 0.05 for vx, _, _ in applied_vel)
        assert len(applied_head) > 0
        assert any(len(m.balls) == 1 for m in got["balls"])
        # Robot 0 sees only robot 1 (never itself)
        assert any(len(m.robots) == 1 for m in got["robots"])
    finally:
        fakers.destroy()
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        obs_node.destroy_node()
        sim_node.destroy_node()
        ctx.shutdown()


def test_in_process_localization_with_real_motion_odometry():
    ctx = Context()
    ctx.init(domain_id=58)
    sim_node = Node("test_loc_host", context=ctx)
    obs_node = Node("test_loc_obs", context=ctx)

    adapters = [RobotFakerAdapter(index=0, namespace="robot11", camera_info=_make_cam_info())]
    cfg = SimFakersConfig(
        enable_motion=False,
        enable_perception=False,
        enable_localization=True,
        field_name="hsl_kid",
        use_namespace=False,
        localization=FakeLocalizationConfig(publish_field_map=False),
    )
    fakers = SimFakerManager(sim_node, adapters, cfg)

    tfs: list[TFMessage] = []
    obs_node.create_subscription(TFMessage, "tf", lambda m: tfs.append(m), 10)
    odom_pub = obs_node.create_publisher(Odometry, "motion_odometry", 1)

    executor = EventsExecutor(context=ctx)
    executor.add_node(sim_node)
    executor.add_node(obs_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        world_pose = _make_pose(-1.5, 0.5, DEFAULT_BASE_HEIGHT, 0.0)
        # Before motion_odometry arrives, map -> odom should NOT be fabricated.
        fakers.step_perception_and_localization(100_000_000, TimeMsg(sec=0, nanosec=100_000_000), [world_pose], None)
        time.sleep(0.05)
        assert len(tfs) == 0

        odom = Odometry()
        odom.pose.pose = _make_pose(0.2, 0.1, DEFAULT_BASE_HEIGHT, 0.0)
        odom_pub.publish(odom)
        time.sleep(0.1)

        fakers.step_perception_and_localization(200_000_000, TimeMsg(sec=0, nanosec=200_000_000), [world_pose], None)
        deadline = time.monotonic() + 2.0
        while not tfs and time.monotonic() < deadline:
            time.sleep(0.01)
        assert len(tfs) >= 1
        tf = tfs[-1].transforms[0]
        assert tf.header.frame_id == "map" and tf.child_frame_id == "odom"
        assert math.isclose(tf.transform.translation.x, -1.7, abs_tol=1e-6)
        assert math.isclose(tf.transform.translation.y, 0.4, abs_tol=1e-6)
    finally:
        fakers.destroy()
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        obs_node.destroy_node()
        sim_node.destroy_node()
        ctx.shutdown()


@pytest.fixture
def make_faker_host():
    """Create a faker manager on an isolated node, without an executor or simulator."""
    ctx = Context()
    ctx.init(domain_id=59)
    node = Node("test_faker_host", context=ctx)
    managers: list[SimFakerManager] = []

    def make(num_robots: int, config: SimFakersConfig) -> SimFakerManager:
        adapters = [
            RobotFakerAdapter(index=i, namespace=f"robot{11 + i}", camera_info=_make_cam_info())
            for i in range(num_robots)
        ]
        managers.append(SimFakerManager(node, adapters, config))
        return managers[-1]

    yield make
    for manager in managers:
        manager.destroy()
    node.destroy_node()
    ctx.shutdown()


OMNISCIENT_PERCEPTION = SimFakersConfig(enable_perception=True, perception=FakePerceptionConfig(fov_gated=False))


def _step_perception(fakers: SimFakerManager, time_ns: int, poses: list[Pose]) -> None:
    stamp = TimeMsg(sec=time_ns // 1_000_000_000, nanosec=time_ns % 1_000_000_000)
    fakers.step_perception_and_localization(time_ns, stamp, poses, None)


def test_moving_robot_does_not_detect_itself(make_faker_host, monkeypatch):
    fakers = make_faker_host(2, OMNISCIENT_PERCEPTION)
    published: list[RobotArray] = []
    monkeypatch.setattr(fakers.perception_fakers[0]._robots_pub, "publish", published.append)

    for step in range(5):
        # Move further per step than the distance used to recognize the observer by its position
        observer_x = float(step)
        _step_perception(fakers, step * 1_000_000_000, [_make_pose(observer_x, 0.0), _make_pose(10.0, 0.0)])
        assert [robot.bb.center.position.x for robot in published[-1].robots] == pytest.approx([10.0 - observer_x])
    assert len(published) == 5


def test_perception_keeps_publishing_after_time_jumps_back(make_faker_host, monkeypatch):
    fakers = make_faker_host(2, OMNISCIENT_PERCEPTION)
    published: list[RobotArray] = []
    monkeypatch.setattr(fakers.perception_fakers[0]._robots_pub, "publish", published.append)
    poses = [_make_pose(0.0, 0.0), _make_pose(2.0, 0.0)]

    _step_perception(fakers, 600_000_000_000, poses)
    # Suppressed by the rate limit
    _step_perception(fakers, 600_010_000_000, poses)
    assert len(published) == 1

    _step_perception(fakers, 10_000_000, poses)
    assert len(published) == 2
    assert published[-1].header.stamp == TimeMsg(sec=0, nanosec=10_000_000)


@pytest.mark.parametrize(
    "start_x,expected_x,expected_y,expected_yaw",
    [(-1.5, -1.5, -2.5, 0.8), (1.5, -1.5, 2.5, 0.8 - math.pi)],
)
def test_localization_publishes_planar_pose_in_map_frame(
    make_faker_host, monkeypatch, start_x, expected_x, expected_y, expected_yaw
):
    fakers = make_faker_host(
        1, SimFakersConfig(enable_localization=True, localization=FakeLocalizationConfig(publish_field_map=False))
    )
    published: list[PoseWithCovarianceStamped] = []
    monkeypatch.setattr(fakers.localization_fakers[0]._pose_pub, "publish", published.append)

    world_pose = _make_pose(start_x, -2.5, 0.4)
    q = euler2quat(0.1, -0.2, 0.8, axes="sxyz")
    o = world_pose.orientation
    o.w, o.x, o.y, o.z = (float(v) for v in q)
    stamp = TimeMsg(sec=12, nanosec=345)
    fakers.step_perception_and_localization(12_000_000_345, stamp, [world_pose], None)

    assert len(published) == 1
    msg = published[0]
    assert msg.header.frame_id == "map"
    assert msg.header.stamp == stamp
    position = msg.pose.pose.position
    assert [position.x, position.y, position.z] == pytest.approx([expected_x, expected_y, 0.0])
    o = msg.pose.pose.orientation
    assert [o.x, o.y] == pytest.approx([0.0, 0.0])
    assert yaw_from_quaternion(o.w, o.x, o.y, o.z) == pytest.approx(expected_yaw)
    assert list(msg.pose.covariance) == [0.0] * 36
