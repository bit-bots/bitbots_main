"""Simulator-agnostic in-process fakers for motion, 3D perception, localization, and field map.

Keeps all faker algorithms decoupled from both MuJoCo and bitbots_2d_sim by reusing the pure
math/message helpers from ``motion_faker``, ``perception_faker``, ``localization_faker``, and
``field_publisher``, communicating with the host simulator only through ``RobotFakerAdapter``.
"""

from __future__ import annotations

import math
import threading
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from game_controller_hsl_interfaces.msg import GameState
from geometry_msgs.msg import (
    Pose,
    PoseWithCovarianceStamped,
    TransformStamped,
    Twist,
)
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import CameraInfo, Imu
from soccer_vision_3d_msgs.msg import BallArray, RobotArray
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from transforms3d.euler import euler2quat

from bitbots_msgs.action import Kick, LookAt, PlayAnimation
from bitbots_msgs.msg import HeadMode, RobotControlState
from bitbots_mujoco_sim.field_publisher import load_field_map_msg
from bitbots_mujoco_sim.localization_faker import (
    compute_map_pose_from_xy_yaw,
    compute_map_to_odom_from_tuples,
)
from bitbots_mujoco_sim.motion_faker import (
    DEFAULT_BASE_HEIGHT,
    DEFAULT_KICK_ANGLE_NOISE_STDDEV,
    DEFAULT_KICK_BALL_LOST_TIMEOUT,
    DEFAULT_KICK_CONTACT_RADIUS,
    DEFAULT_KICK_HEADING_BIAS,
    DEFAULT_KICK_MAX_REACH,
    DEFAULT_KICK_POST_DURATION,
    DEFAULT_KICK_SPEED_NOISE_STDDEV,
    DEFAULT_KICK_SWING_DURATION,
    DEFAULT_KICK_SWING_ESCAPE_RADIUS,
    DEFAULT_KICK_TIMEOUT,
    DEFAULT_MAX_VEL_X,
    DEFAULT_MAX_VEL_Y,
    DEFAULT_MAX_VEL_YAW,
    DEFAULT_MIN_VEL_X,
    DEFAULT_VX_RISE_TAU,
    DEFAULT_VX_STOP_TAU,
    DEFAULT_VY_TAU,
    DEFAULT_WZ_TAU,
    _ActiveAnimation,
    _ActiveKick,
    _ActiveLookAt,
    clamp_cmd_vel,
    compute_camera_optical_transform_and_rot,
    compute_head_target_for_point,
    compute_kick_approach_and_impulse,
    compute_relative_odom_pose,
    smooth_velocity,
    step_head_controller,
    wrap_angle,
    yaw_from_quaternion,
)
from bitbots_mujoco_sim.perception_faker import (
    PrecomputedRobotPoses,
    build_fake_balls_msg_from_arrays,
    build_fake_robots_msg_precomputed,
)


@dataclass(frozen=True)
class FakeMotionConfig:
    rate: float = 25.0
    base_height: float = DEFAULT_BASE_HEIGHT
    max_vel_x: float = DEFAULT_MAX_VEL_X
    min_vel_x: float = DEFAULT_MIN_VEL_X
    max_vel_y: float = DEFAULT_MAX_VEL_Y
    max_vel_yaw: float = DEFAULT_MAX_VEL_YAW
    vx_rise_tau: float = DEFAULT_VX_RISE_TAU
    vx_stop_tau: float = DEFAULT_VX_STOP_TAU
    vy_tau: float = DEFAULT_VY_TAU
    wz_tau: float = DEFAULT_WZ_TAU
    cmd_vel_timeout: float = 0.5
    head_max_speed: float = 3.0
    animation_duration: float = 0.8
    kick_timeout: float = DEFAULT_KICK_TIMEOUT
    kick_contact_radius: float = DEFAULT_KICK_CONTACT_RADIUS
    kick_max_reach: float = DEFAULT_KICK_MAX_REACH
    kick_swing_duration: float = DEFAULT_KICK_SWING_DURATION
    kick_post_duration: float = DEFAULT_KICK_POST_DURATION
    kick_speed_noise_stddev: float = DEFAULT_KICK_SPEED_NOISE_STDDEV
    kick_angle_noise_stddev: float = DEFAULT_KICK_ANGLE_NOISE_STDDEV
    kick_heading_bias: float = DEFAULT_KICK_HEADING_BIAS
    odom_drift_stddev: float = 0.0

    def __post_init__(self) -> None:
        if self.rate <= 0.0:
            raise ValueError(f"FakeMotionConfig.rate must be strictly positive, got {self.rate}")
        if self.odom_drift_stddev < 0.0:
            raise ValueError(f"FakeMotionConfig.odom_drift_stddev must be non-negative, got {self.odom_drift_stddev}")
        if self.kick_speed_noise_stddev < 0.0:
            raise ValueError(
                f"FakeMotionConfig.kick_speed_noise_stddev must be non-negative, got {self.kick_speed_noise_stddev}"
            )
        if self.kick_angle_noise_stddev < 0.0:
            raise ValueError(
                f"FakeMotionConfig.kick_angle_noise_stddev must be non-negative, got {self.kick_angle_noise_stddev}"
            )


@dataclass(frozen=True)
class FakePerceptionConfig:
    fov_gated: bool = True
    max_range: float = 0.0
    noise_stddev: float = 0.0
    rate: float = 16.67

    def __post_init__(self) -> None:
        if self.max_range < 0.0:
            raise ValueError(f"FakePerceptionConfig.max_range must be non-negative, got {self.max_range}")
        if self.noise_stddev < 0.0:
            raise ValueError(f"FakePerceptionConfig.noise_stddev must be non-negative, got {self.noise_stddev}")
        if self.rate <= 0.0:
            raise ValueError(f"FakePerceptionConfig.rate must be strictly positive, got {self.rate}")


@dataclass(frozen=True)
class FakeLocalizationConfig:
    publish_field_map: bool = True
    map_frame: str = "map"
    odom_frame: str = "odom"
    base_frame: str = "base_link"


@dataclass(frozen=True)
class SimFakersConfig:
    enable_motion: bool = False
    enable_perception: bool = False
    enable_localization: bool = False
    field_name: str = "hsl_kid"
    use_namespace: bool = True
    base_frame: str = "base_link"
    base_footprint_frame: str = "base_footprint"
    odom_frame: str = "odom"
    map_frame: str = "map"
    camera_optical_frame: str = "zed_left_camera_optical_frame"
    imu_frame: str = "imu_frame"
    motion: FakeMotionConfig = field(default_factory=FakeMotionConfig)
    perception: FakePerceptionConfig = field(default_factory=FakePerceptionConfig)
    localization: FakeLocalizationConfig = field(default_factory=FakeLocalizationConfig)

    @property
    def any_enabled(self) -> bool:
        return self.enable_motion or self.enable_perception or self.enable_localization


@dataclass
class RobotFakerAdapter:
    """Narrow interface between a simulator backend and in-process fakers for a single robot."""

    index: int
    namespace: str
    camera_info: CameraInfo
    set_cmd_vel: Callable[[float, float, float], None] | None = None
    set_head_angles: Callable[[float, float], None] | None = None
    apply_kick_impulse: Callable[[float, float, float], None] | None = None
    get_camera_optical_from_base: Callable[[], tuple[np.ndarray, np.ndarray] | None] | None = None


def declare_faker_parameters(node: Node) -> None:
    """Declare standard in-process faker parameters on a simulator ROS node."""
    node.declare_parameter("fake_motion", False)
    node.declare_parameter("fake_motion_odom_drift", 0.0)
    node.declare_parameter("fake_motion_kick_speed_noise", DEFAULT_KICK_SPEED_NOISE_STDDEV)
    node.declare_parameter("fake_motion_kick_angle_noise", DEFAULT_KICK_ANGLE_NOISE_STDDEV)
    node.declare_parameter("fake_perception", False)
    node.declare_parameter("fake_perception_fov_gated", True)
    node.declare_parameter("fake_perception_max_range", 0.0)
    node.declare_parameter("fake_perception_noise_stddev", 0.0)
    node.declare_parameter("fake_perception_rate", 16.67)
    node.declare_parameter("fake_localization", False)
    node.declare_parameter("publish_field_map", True)


def build_fakers_config_from_node(
    node: Node,
    *,
    field_name: str,
    use_namespace: bool,
    camera_optical_frame: str = "zed_left_camera_optical_frame",
    imu_frame: str = "imu_frame",
) -> SimFakersConfig:
    """Read declared in-process faker parameters from a simulator ROS node."""
    return SimFakersConfig(
        enable_motion=bool(node.get_parameter("fake_motion").value),
        enable_perception=bool(node.get_parameter("fake_perception").value),
        enable_localization=bool(node.get_parameter("fake_localization").value),
        field_name=field_name,
        use_namespace=use_namespace,
        camera_optical_frame=camera_optical_frame,
        imu_frame=imu_frame,
        motion=FakeMotionConfig(
            odom_drift_stddev=float(node.get_parameter("fake_motion_odom_drift").value),
            kick_speed_noise_stddev=float(node.get_parameter("fake_motion_kick_speed_noise").value),
            kick_angle_noise_stddev=float(node.get_parameter("fake_motion_kick_angle_noise").value),
        ),
        perception=FakePerceptionConfig(
            fov_gated=bool(node.get_parameter("fake_perception_fov_gated").value),
            max_range=float(node.get_parameter("fake_perception_max_range").value),
            noise_stddev=float(node.get_parameter("fake_perception_noise_stddev").value),
            rate=float(node.get_parameter("fake_perception_rate").value),
        ),
        localization=FakeLocalizationConfig(
            publish_field_map=bool(node.get_parameter("publish_field_map").value),
        ),
    )


def optical_from_base_from_head_angles(head_yaw: float, head_pitch: float) -> tuple[np.ndarray, np.ndarray]:
    """Return (trans, rot_3x3) mapping points from base_link into camera optical frame."""
    t_base_opt, _q_base_opt, r_base_opt = compute_camera_optical_transform_and_rot(head_yaw, head_pitch)
    r_opt_base = r_base_opt.T
    t_opt_base = -r_opt_base @ t_base_opt
    return t_opt_base, r_opt_base


def transform_point_to_base(
    point_xyz: tuple[float, float, float],
    frame_id: str,
    *,
    base_frame: str,
    base_footprint_frame: str,
    odom_frame: str,
    map_frame: str,
    base_height: float,
    odom_pose: tuple[float, float, float, float] | None,
    map_to_odom: tuple[float, float, float, float] | None = None,
) -> np.ndarray | None:
    """Analytically transform a 3D point from a known robot/world frame into ``base_link``.

    Supports ``base_link``, ``base_footprint``, ``odom``, and ``map`` (when ``map_to_odom`` is
    available) without needing a ``tf2_ros.Buffer`` or ``/tf`` subscription inside the simulator.
    """
    px, py, pz = float(point_xyz[0]), float(point_xyz[1]), float(point_xyz[2])
    clean_frame = frame_id.lstrip("/")
    if clean_frame == base_frame:
        return np.array([px, py, pz], dtype=float)
    if clean_frame == base_footprint_frame:
        return np.array([px, py, pz - base_height], dtype=float)
    if clean_frame == odom_frame:
        if odom_pose is None:
            return None
        ox, oy, oz, oyaw = odom_pose
        dx = px - ox
        dy = py - oy
        c = math.cos(oyaw)
        s = math.sin(oyaw)
        return np.array([c * dx + s * dy, -s * dx + c * dy, pz - oz], dtype=float)
    if clean_frame == map_frame:
        if odom_pose is None or map_to_odom is None:
            return None
        mx, my, mz, myaw = map_to_odom
        dx_m = px - mx
        dy_m = py - my
        cm = math.cos(myaw)
        sm = math.sin(myaw)
        p_odom = (cm * dx_m + sm * dy_m, -sm * dx_m + cm * dy_m, pz - mz)
        return transform_point_to_base(
            p_odom,
            odom_frame,
            base_frame=base_frame,
            base_footprint_frame=base_footprint_frame,
            odom_frame=odom_frame,
            map_frame=map_frame,
            base_height=base_height,
            odom_pose=odom_pose,
            map_to_odom=None,
        )
    return None


def _make_transform_msg(
    stamp: TimeMsg,
    frame_id: str,
    child_frame_id: str,
    x: float,
    y: float,
    z: float,
    quat_wxyz: tuple[float, float, float, float] | np.ndarray,
) -> TransformStamped:
    tf_msg = TransformStamped()
    tf_msg.header.stamp = stamp
    tf_msg.header.frame_id = frame_id
    tf_msg.child_frame_id = child_frame_id
    tf_msg.transform.translation.x = float(x)
    tf_msg.transform.translation.y = float(y)
    tf_msg.transform.translation.z = float(z)
    tf_msg.transform.rotation.w = float(quat_wxyz[0])
    tf_msg.transform.rotation.x = float(quat_wxyz[1])
    tf_msg.transform.rotation.y = float(quat_wxyz[2])
    tf_msg.transform.rotation.z = float(quat_wxyz[3])
    return tf_msg


class InProcessFieldPublisher:
    """Publishes the static field OccupancyGrid once on a shared TRANSIENT_LOCAL topic."""

    def __init__(self, node: Node, field_name: str, map_frame: str = "map") -> None:
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._publisher = node.create_publisher(OccupancyGrid, "field/map", qos)
        self._publisher.publish(load_field_map_msg(field_name, map_frame))


class InProcessMotionFaker:
    """Replaces one robot's motion stack (RL motion, HCM, odometry, head mover, URDF TF) with kinematic motion."""

    def __init__(
        self,
        node: Node,
        adapter: RobotFakerAdapter,
        *,
        prefix: str,
        config: FakeMotionConfig,
        base_frame: str,
        base_footprint_frame: str,
        odom_frame: str,
        map_frame: str,
        camera_optical_frame: str,
        imu_frame: str,
        tf_publisher,
        get_sim_time_ns: Callable[[], int],
        get_map_to_odom: Callable[[], tuple[float, float, float, float] | None],
        rng: np.random.Generator,
        callback_group: ReentrantCallbackGroup,
    ) -> None:
        self._node = node
        self._adapter = adapter
        self._prefix = prefix
        self._cfg = config
        self.base_frame = base_frame
        self.base_footprint_frame = base_footprint_frame
        self.odom_frame = odom_frame
        self.map_frame = map_frame
        self.camera_optical_frame = camera_optical_frame
        self.imu_frame = imu_frame
        self._tf_pub = tf_publisher
        self._get_sim_time_ns = get_sim_time_ns
        self._get_map_to_odom = get_map_to_odom
        self._rng = rng
        self._lock = threading.Lock()

        self._step_period_ns = round(1e9 / self._cfg.rate)
        self._last_step_ns: int | None = None

        # External inputs & kinematic state
        self._target_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._current_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_cmd_vel_ns: int | None = None
        self._hcm_deactivated = False
        self._head_mode: int = HeadMode.LOOK_FORWARD
        self._head_yaw = 0.0
        self._head_pitch = 0.25

        # Odom tracking
        self._spawn_pose: tuple[float, float, float] | None = None
        self._odom_drift = np.zeros(3, dtype=float)
        self._current_odom_pose: tuple[float, float, float, float] | None = None

        # Ball filter tracking
        self._latest_ball_msg: PoseWithCovarianceStamped | None = None
        self._prev_ball_odom: tuple[int, float, float] | None = None
        self._ball_vel_odom: tuple[float, float] = (0.0, 0.0)

        # Active action goals
        self._active_kick: _ActiveKick | None = None
        self._active_animation: _ActiveAnimation | None = None
        self._active_look_at: _ActiveLookAt | None = None

        # Pre-allocated reusable message templates (safe since rclpy.publish serializes synchronously)
        self._robot_state_msg = RobotControlState()
        self._imu_msg = Imu()
        self._imu_msg.header.frame_id = self.imu_frame
        self._imu_msg.orientation.w = 1.0
        self._imu_msg.linear_acceleration.z = 9.81
        self._tf_odom_msg = TransformStamped()
        self._tf_odom_msg.header.frame_id = self.odom_frame
        self._tf_odom_msg.child_frame_id = self.base_frame
        self._tf_cam_msg = TransformStamped()
        self._tf_cam_msg.header.frame_id = self.base_frame
        self._tf_cam_msg.child_frame_id = self.camera_optical_frame
        self._tf_msg_two = TFMessage(transforms=[self._tf_odom_msg, self._tf_cam_msg])
        self._tf_msg_one = TFMessage(transforms=[self._tf_cam_msg])
        self._cam_cache_angles: tuple[float, float] | None = None
        self._cam_cache_values: tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray] | None = None

        # Publishers
        self._robot_state_pub = node.create_publisher(RobotControlState, f"{prefix}robot_state", 1)
        self._imu_pub = node.create_publisher(Imu, f"{prefix}imu/data", 1)
        static_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._static_tf_pub = node.create_publisher(TFMessage, f"{prefix}tf_static", static_qos)
        self._publish_static_transforms()

        # Subscriptions
        self._subs = [
            node.create_subscription(Twist, f"{prefix}cmd_vel", self._on_cmd_vel, 1, callback_group=callback_group),
            node.create_subscription(
                HeadMode, f"{prefix}head_mode", self._on_head_mode, 10, callback_group=callback_group
            ),
            node.create_subscription(
                Bool, f"{prefix}hcm_deactivate", self._on_hcm_deactivate, 1, callback_group=callback_group
            ),
            node.create_subscription(Bool, f"{prefix}kick", self._on_walk_kick, 1, callback_group=callback_group),
            node.create_subscription(
                PoseWithCovarianceStamped,
                f"{prefix}ball_position_relative_filtered",
                self._on_ball_filtered,
                1,
                callback_group=callback_group,
            ),
        ]

        # Action servers
        self._kick_server = ActionServer(
            node,
            Kick,
            f"{prefix}rl_kick",
            execute_callback=self._execute_kick,
            goal_callback=self._kick_goal_cb,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=callback_group,
        )
        self._anim_server = ActionServer(
            node,
            PlayAnimation,
            f"{prefix}animation",
            execute_callback=self._execute_animation,
            goal_callback=self._anim_goal_cb,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=callback_group,
        )
        self._look_at_server = ActionServer(
            node,
            LookAt,
            f"{prefix}look_at_goal",
            execute_callback=self._execute_look_at,
            goal_callback=lambda _req: GoalResponse.ACCEPT,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=callback_group,
        )

    def _publish_static_transforms(self) -> None:
        zero_stamp = TimeMsg()
        bf_tf = _make_transform_msg(
            zero_stamp,
            self.base_frame,
            self.base_footprint_frame,
            0.0,
            0.0,
            -self._cfg.base_height,
            (1.0, 0.0, 0.0, 0.0),
        )
        imu_tf = _make_transform_msg(zero_stamp, self.base_frame, self.imu_frame, 0.0, 0.0, 0.0, (1.0, 0.0, 0.0, 0.0))
        self._static_tf_pub.publish(TFMessage(transforms=[bf_tf, imu_tf]))

    def get_odom_pose_tuple(self) -> tuple[float, float, float, float] | None:
        with self._lock:
            return self._current_odom_pose

    def get_odom_pose_msg(self) -> Pose | None:
        odom = self.get_odom_pose_tuple()
        if odom is None:
            return None
        pose = Pose()
        pose.position.x = odom[0]
        pose.position.y = odom[1]
        pose.position.z = odom[2]
        q = euler2quat(0.0, 0.0, odom[3], axes="sxyz")
        pose.orientation.w = float(q[0])
        pose.orientation.x = float(q[1])
        pose.orientation.y = float(q[2])
        pose.orientation.z = float(q[3])
        return pose

    def _get_camera_transforms(
        self, head_yaw: float, head_pitch: float
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        angles = (head_yaw, head_pitch)
        if self._cam_cache_angles == angles and self._cam_cache_values is not None:
            return self._cam_cache_values
        cam_trans, cam_quat, r_base_opt = compute_camera_optical_transform_and_rot(head_yaw, head_pitch)
        r_opt_base = r_base_opt.T
        t_opt_base = -r_opt_base @ cam_trans
        vals = (cam_trans, cam_quat, t_opt_base, r_opt_base)
        self._cam_cache_angles = angles
        self._cam_cache_values = vals
        return vals

    def get_camera_optical_from_base(self) -> tuple[np.ndarray, np.ndarray]:
        with self._lock:
            yaw, pitch = self._head_yaw, self._head_pitch
        _, _, t_opt_base, r_opt_base = self._get_camera_transforms(yaw, pitch)
        return t_opt_base, r_opt_base

    def _on_cmd_vel(self, msg: Twist) -> None:
        now_ns = self._get_sim_time_ns()
        with self._lock:
            if msg.angular.x != 0.0:
                self._target_cmd_vel = (0.0, 0.0, 0.0)
                self._last_cmd_vel_ns = now_ns
                return
            self._target_cmd_vel = clamp_cmd_vel(
                msg.linear.x,
                msg.linear.y,
                msg.angular.z,
                max_vel_x=self._cfg.max_vel_x,
                min_vel_x=self._cfg.min_vel_x,
                max_vel_y=self._cfg.max_vel_y,
                max_vel_yaw=self._cfg.max_vel_yaw,
            )
            self._last_cmd_vel_ns = now_ns

    def _on_head_mode(self, msg: HeadMode) -> None:
        with self._lock:
            self._head_mode = int(msg.head_mode)

    def _on_hcm_deactivate(self, msg: Bool) -> None:
        with self._lock:
            self._hcm_deactivated = bool(msg.data)

    def _on_walk_kick(self, _msg: Bool) -> None:
        if self._adapter.apply_kick_impulse is not None:
            self._adapter.apply_kick_impulse(2.0, 0.0, 0.05)

    def _on_ball_filtered(self, msg: PoseWithCovarianceStamped) -> None:
        with self._lock:
            self._latest_ball_msg = msg
            self._update_ball_velocity_locked(msg)

    def _ball_in_base_locked(self) -> np.ndarray | None:
        msg = self._latest_ball_msg
        if msg is None:
            return None
        cov_x = float(msg.pose.covariance[0])
        cov_y = float(msg.pose.covariance[7])
        if cov_x > 25.0 or cov_y > 25.0:
            return None
        pos = msg.pose.pose.position
        return transform_point_to_base(
            (pos.x, pos.y, pos.z),
            msg.header.frame_id,
            base_frame=self.base_frame,
            base_footprint_frame=self.base_footprint_frame,
            odom_frame=self.odom_frame,
            map_frame=self.map_frame,
            base_height=self._cfg.base_height,
            odom_pose=self._current_odom_pose,
            map_to_odom=self._get_map_to_odom(),
        )

    def _update_ball_velocity_locked(self, msg: PoseWithCovarianceStamped) -> None:
        cov_x = float(msg.pose.covariance[0])
        cov_y = float(msg.pose.covariance[7])
        if cov_x > 25.0 or cov_y > 25.0:
            self._prev_ball_odom = None
            self._ball_vel_odom = (0.0, 0.0)
            return
        if self._current_odom_pose is None:
            return
        ball_base = self._ball_in_base_locked()
        if ball_base is None:
            return
        ox, oy, _, oyaw = self._current_odom_pose
        c, s = math.cos(oyaw), math.sin(oyaw)
        bx_odom = ox + c * float(ball_base[0]) - s * float(ball_base[1])
        by_odom = oy + s * float(ball_base[0]) + c * float(ball_base[1])
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns <= 0:
            stamp_ns = self._get_sim_time_ns()

        if self._prev_ball_odom is not None:
            prev_ns, prev_x, prev_y = self._prev_ball_odom
            dt = (stamp_ns - prev_ns) * 1e-9
            jump = math.hypot(bx_odom - prev_x, by_odom - prev_y)
            if 0.01 <= dt <= 0.30 and jump < 2.0:
                vx_raw = (bx_odom - prev_x) / dt
                vy_raw = (by_odom - prev_y) / dt
                alpha = 0.5
                self._ball_vel_odom = (
                    (1.0 - alpha) * self._ball_vel_odom[0] + alpha * vx_raw,
                    (1.0 - alpha) * self._ball_vel_odom[1] + alpha * vy_raw,
                )
            elif dt > 0.30 or jump >= 2.0 or dt < 0.0:
                self._ball_vel_odom = (0.0, 0.0)
            else:
                return
        self._prev_ball_odom = (stamp_ns, bx_odom, by_odom)

    def _kick_goal_cb(self, _goal_request: Kick.Goal) -> GoalResponse:
        with self._lock:
            if self._active_kick is not None or self._active_animation is not None or self._hcm_deactivated:
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_kick(self, goal_handle) -> Kick.Result:
        req: Kick.Goal = goal_handle.request
        kick_dir_body = math.atan2(float(req.y), float(req.x))
        now_ns = self._get_sim_time_ns()
        timeout_s = float(req.timeout) if req.timeout > 0.0 else self._cfg.kick_timeout
        future: Future = Future()
        with self._lock:
            kick_dir_odom = (
                wrap_angle(self._current_odom_pose[3] + kick_dir_body) if self._current_odom_pose is not None else None
            )
            self._active_kick = _ActiveKick(
                goal_handle=goal_handle,
                future=future,
                kick_dir_odom=kick_dir_odom,
                kick_dir_body_fallback=kick_dir_body,
                strength=float(req.strength),
                start_time_ns=now_ns,
                timeout_ns=round(timeout_s * 1e9) if timeout_s > 0.0 else 0,
                last_ball_seen_ns=now_ns,
            )
        status, result = await future
        if status == "canceled":
            goal_handle.canceled()
        elif status == "aborted":
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return result

    def _anim_goal_cb(self, _goal_request: PlayAnimation.Goal) -> GoalResponse:
        with self._lock:
            if self._active_animation is not None:
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_animation(self, goal_handle) -> PlayAnimation.Result:
        now_ns = self._get_sim_time_ns()
        future: Future = Future()
        with self._lock:
            self._active_animation = _ActiveAnimation(
                goal_handle=goal_handle,
                future=future,
                start_time_ns=now_ns,
                duration_ns=round(max(0.05, self._cfg.animation_duration) * 1e9),
            )
        status, result = await future
        if status == "canceled":
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result

    async def _execute_look_at(self, goal_handle) -> LookAt.Result:
        req: LookAt.Goal = goal_handle.request
        pt = req.look_at_position
        with self._lock:
            odom_pose = self._current_odom_pose
        target_in_base = transform_point_to_base(
            (pt.point.x, pt.point.y, pt.point.z),
            pt.header.frame_id,
            base_frame=self.base_frame,
            base_footprint_frame=self.base_footprint_frame,
            odom_frame=self.odom_frame,
            map_frame=self.map_frame,
            base_height=self._cfg.base_height,
            odom_pose=odom_pose,
            map_to_odom=self._get_map_to_odom(),
        )
        if target_in_base is None:
            self._node.get_logger().warn(
                f"LookAt transform failed for robot '{self._adapter.namespace}': "
                f"cannot transform frame '{pt.header.frame_id}' to '{self.base_frame}'",
                throttle_duration_sec=5.0,
            )
            goal_handle.abort()
            return LookAt.Result(success=False)

        now_ns = self._get_sim_time_ns()
        future: Future = Future()
        with self._lock:
            self._active_look_at = _ActiveLookAt(
                goal_handle=goal_handle,
                future=future,
                target_in_base=target_in_base,
                deadline_ns=now_ns + round(2.0 * 1e9),
            )
        status, result = await future
        if status == "canceled":
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result

    def update_world_pose_planar(self, x: float, y: float, z: float, world_yaw: float, dt: float) -> None:
        """Update tracked odom pose directly from planar world coordinates (x, y, z, yaw)."""
        with self._lock:
            if self._spawn_pose is None:
                self._spawn_pose = (x, y, world_yaw)
            if self._cfg.odom_drift_stddev > 0.0 and any(abs(v) > 1e-3 for v in self._current_cmd_vel):
                self._odom_drift += self._rng.normal(
                    scale=self._cfg.odom_drift_stddev * math.sqrt(max(dt, 1e-4)), size=3
                )
            ox, oy, oz, oyaw = compute_relative_odom_pose(
                self._spawn_pose[0],
                self._spawn_pose[1],
                self._spawn_pose[2],
                x,
                y,
                z,
                world_yaw,
            )
            ox += float(self._odom_drift[0])
            oy += float(self._odom_drift[1])
            oyaw = wrap_angle(oyaw + float(self._odom_drift[2]))
            self._current_odom_pose = (ox, oy, oz, oyaw)

    def update_world_pose(self, world_pose: Pose, dt: float) -> None:
        """Update tracked odom pose from the current ground-truth world pose."""
        p = world_pose.position
        o = world_pose.orientation
        world_yaw = yaw_from_quaternion(o.w, o.x, o.y, o.z)
        self.update_world_pose_planar(float(p.x), float(p.y), float(p.z), world_yaw, dt)

    def step(self, time_ns: int, stamp: TimeMsg, world_pose: Pose) -> None:
        """Advance motion, head control, actions, TF, and IMU if the rate period has elapsed."""
        p = world_pose.position
        o = world_pose.orientation
        self.step_planar(time_ns, stamp, float(p.x), float(p.y), float(p.z), yaw_from_quaternion(o.w, o.x, o.y, o.z))

    def step_planar(self, time_ns: int, stamp: TimeMsg, x: float, y: float, z: float, world_yaw: float) -> None:
        """Advance motion, head control, actions, TF, and IMU from planar (x, y, z, yaw)."""
        if self._last_step_ns is not None and time_ns < self._last_step_ns:
            self._last_step_ns = None
        if self._last_step_ns is not None and (time_ns - self._last_step_ns) < self._step_period_ns:
            # Keep odom pose fresh for localization/perception even between motion control steps.
            self.update_world_pose_planar(x, y, z, world_yaw, 0.0)
            return

        dt = (1.0 / self._cfg.rate) if self._last_step_ns is None else min((time_ns - self._last_step_ns) / 1e9, 0.25)
        self._last_step_ns = time_ns
        sim_time_s = time_ns / 1e9

        self.update_world_pose_planar(x, y, z, world_yaw, dt)

        completions: list[tuple[Future, tuple[str, object]]] = []
        feedbacks: list[tuple[object, object]] = []
        kick_impulse_to_apply: tuple[float, float, float] | None = None

        with self._lock:
            # 1. Advance active animation
            if self._active_animation is not None:
                anim = self._active_animation
                if anim.goal_handle.is_cancel_requested:
                    completions.append((anim.future, ("canceled", PlayAnimation.Result(successful=False))))
                    self._active_animation = None
                else:
                    elapsed = max(0, time_ns - anim.start_time_ns)
                    pct = min(100, int(100 * elapsed / max(1, anim.duration_ns)))
                    feedbacks.append((anim.goal_handle, PlayAnimation.Feedback(percent_done=pct)))
                    if elapsed >= anim.duration_ns:
                        completions.append((anim.future, ("succeeded", PlayAnimation.Result(successful=True))))
                        self._active_animation = None

            # 2. Compute desired planar velocity and robot_state
            ball_base = self._ball_in_base_locked()
            state = RobotControlState.CONTROLLABLE
            desired_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)

            if self._hcm_deactivated:
                desired_vel = (0.0, 0.0, 0.0)
                state = RobotControlState.CONTROLLABLE
            elif self._active_animation is not None:
                desired_vel = (0.0, 0.0, 0.0)
                state = RobotControlState.ANIMATION_RUNNING
            elif self._active_kick is not None:
                state = RobotControlState.KICKING
                desired_vel, kick_impulse_to_apply = self._step_kick_locked(time_ns, ball_base, completions, feedbacks)
            else:
                if self._last_cmd_vel_ns is not None and (time_ns - self._last_cmd_vel_ns) <= round(
                    self._cfg.cmd_vel_timeout * 1e9
                ):
                    desired_vel = self._target_cmd_vel
                if any(abs(v) > 1e-3 for v in desired_vel):
                    state = RobotControlState.WALKING

            self._current_cmd_vel = smooth_velocity(
                self._current_cmd_vel,
                desired_vel,
                dt,
                self._cfg.vx_rise_tau,
                tau_vx_stop=self._cfg.vx_stop_tau,
                tau_vy=self._cfg.vy_tau,
                tau_wz=self._cfg.wz_tau,
            )
            cmd_vel = self._current_cmd_vel

            # 3. Advance folded-in 2-DOF head controller + LookAt action
            look_target: np.ndarray | None = None
            if self._active_look_at is not None:
                la = self._active_look_at
                if la.goal_handle.is_cancel_requested:
                    completions.append((la.future, ("canceled", LookAt.Result(success=False))))
                    self._active_look_at = None
                else:
                    look_target = la.target_in_base

            self._head_yaw, self._head_pitch = step_head_controller(
                self._head_yaw,
                self._head_pitch,
                self._head_mode,
                sim_time_s=sim_time_s,
                dt=dt,
                ball_in_base=ball_base,
                look_at_target=look_target,
                max_speed=self._cfg.head_max_speed,
            )
            head_yaw, head_pitch = self._head_yaw, self._head_pitch

            if self._active_look_at is not None:
                la = self._active_look_at
                tgt_yaw, tgt_pitch = compute_head_target_for_point(la.target_in_base)
                err = math.hypot(tgt_yaw - head_yaw, tgt_pitch - head_pitch)
                if err < 0.05 or time_ns >= la.deadline_ns:
                    completions.append((la.future, ("succeeded", LookAt.Result(success=err < 0.15))))
                    self._active_look_at = None

            odom_pose = self._current_odom_pose

        # Apply commands directly to the simulator backend (outside lock)
        if self._adapter.set_cmd_vel is not None:
            self._adapter.set_cmd_vel(cmd_vel[0], cmd_vel[1], cmd_vel[2])
        if self._adapter.set_head_angles is not None:
            self._adapter.set_head_angles(head_yaw, head_pitch)
        if kick_impulse_to_apply is not None and self._adapter.apply_kick_impulse is not None:
            self._adapter.apply_kick_impulse(*kick_impulse_to_apply)

        # Publish action feedback & resolve finished action futures
        for gh, fb in feedbacks:
            gh.publish_feedback(fb)
        for fut, res in completions:
            if not fut.done():
                fut.set_result(res)

        # Publish robot_state, TF (odom -> base_link, base_link -> camera_optical), and upright IMU
        self._robot_state_msg.state = state
        self._robot_state_pub.publish(self._robot_state_msg)

        cam_trans, cam_quat, _, _ = self._get_camera_transforms(head_yaw, head_pitch)
        self._tf_cam_msg.header.stamp = stamp
        ct = self._tf_cam_msg.transform.translation
        ct.x = float(cam_trans[0])
        ct.y = float(cam_trans[1])
        ct.z = float(cam_trans[2])
        cr = self._tf_cam_msg.transform.rotation
        cr.w = float(cam_quat[0])
        cr.x = float(cam_quat[1])
        cr.y = float(cam_quat[2])
        cr.z = float(cam_quat[3])

        if odom_pose is not None:
            ox, oy, oz, oyaw = odom_pose
            q_odom = euler2quat(0.0, 0.0, oyaw, axes="sxyz")
            self._tf_odom_msg.header.stamp = stamp
            ot = self._tf_odom_msg.transform.translation
            ot.x = ox
            ot.y = oy
            ot.z = oz
            or_ = self._tf_odom_msg.transform.rotation
            or_.w = float(q_odom[0])
            or_.x = float(q_odom[1])
            or_.y = float(q_odom[2])
            or_.z = float(q_odom[3])
            self._tf_pub.publish(self._tf_msg_two)
        else:
            self._tf_pub.publish(self._tf_msg_one)

        if self._imu_pub.get_subscription_count() > 0:
            self._imu_msg.header.stamp = stamp
            self._imu_msg.angular_velocity.z = float(cmd_vel[2])
            self._imu_pub.publish(self._imu_msg)

    def _step_kick_locked(
        self,
        now_ns: int,
        ball_base: np.ndarray | None,
        completions: list[tuple[Future, tuple[str, object]]],
        feedbacks: list[tuple[object, object]],
    ) -> tuple[tuple[float, float, float], tuple[float, float, float] | None]:
        kick = self._active_kick
        assert kick is not None

        if kick.goal_handle.is_cancel_requested:
            completions.append((kick.future, ("canceled", Kick.Result(result=Kick.Result.ABORTED))))
            self._active_kick = None
            return (0.0, 0.0, 0.0), None

        elapsed_ns = max(0, now_ns - kick.start_time_ns)
        remaining_s = max(0.0, (kick.timeout_ns - elapsed_ns) / 1e9) if kick.timeout_ns > 0 else 0.0
        feedbacks.append((kick.goal_handle, Kick.Feedback(time_remaining=remaining_s)))

        if kick.impulse_sent:
            if now_ns >= kick.post_kick_end_ns:
                completions.append((kick.future, ("succeeded", Kick.Result(result=Kick.Result.SUCCESS))))
                self._active_kick = None
            return (0.0, 0.0, 0.0), None

        if kick.timeout_ns > 0 and elapsed_ns >= kick.timeout_ns:
            completions.append((kick.future, ("succeeded", Kick.Result(result=Kick.Result.UNREACHABLE))))
            self._active_kick = None
            return (0.0, 0.0, 0.0), None

        odom_yaw = self._current_odom_pose[3] if self._current_odom_pose is not None else None
        if kick.kick_dir_odom is not None and odom_yaw is not None:
            kick_dir_body = wrap_angle(kick.kick_dir_odom - odom_yaw)
        else:
            kick_dir_body = kick.kick_dir_body_fallback

        ball_xy = (float(ball_base[0]), float(ball_base[1])) if ball_base is not None else None
        if ball_xy is not None:
            kick.last_ball_seen_ns = now_ns
            if math.hypot(ball_xy[0], ball_xy[1]) > self._cfg.kick_max_reach:
                completions.append((kick.future, ("succeeded", Kick.Result(result=Kick.Result.ABORTED))))
                self._active_kick = None
                return (0.0, 0.0, 0.0), None
        elif (now_ns - kick.last_ball_seen_ns) >= round(DEFAULT_KICK_BALL_LOST_TIMEOUT * 1e9):
            completions.append((kick.future, ("succeeded", Kick.Result(result=Kick.Result.ABORTED))))
            self._active_kick = None
            return (0.0, 0.0, 0.0), None

        ball_speed = math.hypot(self._ball_vel_odom[0], self._ball_vel_odom[1])
        effective_ball_speed = (
            max(ball_speed, kick.swing_peak_ball_speed) if kick.swing_start_ns is not None else ball_speed
        )
        approach_vel, impulse = compute_kick_approach_and_impulse(
            ball_xy,
            kick_dir_body,
            kick.strength,
            contact_radius=self._cfg.kick_contact_radius,
            max_reach=self._cfg.kick_max_reach,
            max_vel_x=self._cfg.max_vel_x,
            min_vel_x=self._cfg.min_vel_x,
            max_vel_y=self._cfg.max_vel_y,
            max_vel_yaw=self._cfg.max_vel_yaw,
            kick_speed_noise_stddev=self._cfg.kick_speed_noise_stddev,
            kick_angle_noise_stddev=self._cfg.kick_angle_noise_stddev,
            kick_heading_bias=self._cfg.kick_heading_bias,
            ball_speed_mps=effective_ball_speed,
            rng=self._rng,
        )
        if impulse is not None:
            if kick.swing_start_ns is None:
                kick.swing_start_ns = now_ns
                kick.swing_peak_ball_speed = ball_speed
            else:
                kick.swing_peak_ball_speed = max(kick.swing_peak_ball_speed, ball_speed)
            if (now_ns - kick.swing_start_ns) >= round(max(0.0, self._cfg.kick_swing_duration) * 1e9):
                kick.impulse_sent = True
                kick.post_kick_end_ns = now_ns + round(self._cfg.kick_post_duration * 1e9)
                return (0.0, 0.0, 0.0), impulse
            return (0.0, 0.0, 0.0), None
        if ball_xy is None or math.hypot(ball_xy[0], ball_xy[1]) > DEFAULT_KICK_SWING_ESCAPE_RADIUS:
            kick.swing_start_ns = None
            kick.swing_peak_ball_speed = 0.0
        return (approach_vel if approach_vel is not None else (0.0, 0.0, 0.0)), None

    def destroy(self) -> None:
        self._kick_server.destroy()
        self._anim_server.destroy()
        self._look_at_server.destroy()


class InProcessLocalizationFaker:
    """Replaces one robot's localization with the map -> odom transform and pose from the ground truth.

    The map frame has its origin in the center of the field and its x-axis points towards the opponent goal.
    The robot is assumed to start on its own half, so if it spawns on the positive x half of the simulation world,
    the map frame is rotated by half a turn relative to the world frame.
    """

    def __init__(
        self,
        node: Node,
        *,
        namespace: str,
        prefix: str,
        config: FakeLocalizationConfig,
        tf_publisher,
        motion_faker: InProcessMotionFaker | None,
        callback_group: ReentrantCallbackGroup,
    ) -> None:
        self._node = node
        self._namespace = namespace
        self._cfg = config
        self._tf_pub = tf_publisher
        self._motion_faker = motion_faker
        self._lock = threading.Lock()

        self.flip_side: bool | None = None
        self._last_first_half: bool | None = None
        self._latest_external_odom: tuple[float, float, float, float] | None = None
        self._map_to_odom: tuple[float, float, float, float] | None = None

        self._pose_msg = PoseWithCovarianceStamped()
        self._pose_msg.header.frame_id = self._cfg.map_frame
        self._tf_map_odom_msg = TransformStamped()
        self._tf_map_odom_msg.header.frame_id = self._cfg.map_frame
        self._tf_map_odom_msg.child_frame_id = self._cfg.odom_frame
        self._tf_msg = TFMessage(transforms=[self._tf_map_odom_msg])

        self._pose_pub = node.create_publisher(PoseWithCovarianceStamped, f"{prefix}pose_with_covariance", 1)
        self._subs = []
        if motion_faker is None:
            # When real motion runs in the robot domain, bitbots_odometry publishes odom -> base_link
            # on motion_odometry, avoiding a bidirectional /tf bridge loop.
            self._subs.append(
                node.create_subscription(
                    Odometry, f"{prefix}motion_odometry", self._on_motion_odometry, 1, callback_group=callback_group
                )
            )
        # Fallback for halftime side-flip when autoref is disabled (external GameController).
        self._subs.append(
            node.create_subscription(
                GameState, f"{prefix}gamestate", self._on_gamestate, 1, callback_group=callback_group
            )
        )

    def _on_motion_odometry(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        odom_tuple = (float(p.x), float(p.y), float(p.z), yaw_from_quaternion(o.w, o.x, o.y, o.z))
        with self._lock:
            self._latest_external_odom = odom_tuple

    def _on_gamestate(self, msg: GameState) -> None:
        self._update_first_half(bool(msg.first_half))

    def _update_first_half(self, first_half: bool) -> None:
        with self._lock:
            if self._last_first_half is not None and first_half != self._last_first_half:
                if self.flip_side is not None:
                    self.flip_side = not self.flip_side
                    self._node.get_logger().info(
                        f"[{self._namespace}] Half changed (first_half={first_half}); "
                        f"flipped map side to flip_side={self.flip_side}"
                    )
            self._last_first_half = first_half

    def get_map_to_odom(self) -> tuple[float, float, float, float] | None:
        with self._lock:
            return self._map_to_odom

    def step(self, stamp: TimeMsg, world_pose: Pose, *, first_half: bool | None = None) -> None:
        p = world_pose.position
        o = world_pose.orientation
        self.step_planar(
            stamp,
            float(p.x),
            float(p.y),
            float(p.z),
            yaw_from_quaternion(o.w, o.x, o.y, o.z),
            first_half=first_half,
        )

    def step_planar(
        self,
        stamp: TimeMsg,
        wx: float,
        wy: float,
        wz: float,
        wyaw: float,
        *,
        first_half: bool | None = None,
    ) -> None:
        if first_half is not None:
            self._update_first_half(first_half)

        with self._lock:
            if self.flip_side is None:
                self.flip_side = wx > 0.0
                self._node.get_logger().info(
                    f"[{self._namespace}] Robot started on the {'positive' if self.flip_side else 'negative'} x half"
                )
            flip_side = self.flip_side
            ext_odom = self._latest_external_odom

        mx, my, myaw = compute_map_pose_from_xy_yaw(wx, wy, wyaw, flip_side)
        mq = euler2quat(0.0, 0.0, myaw, axes="sxyz")
        self._pose_msg.header.stamp = stamp
        self._pose_msg.pose.pose.position.x = mx
        self._pose_msg.pose.pose.position.y = my
        self._pose_msg.pose.pose.orientation.w = float(mq[0])
        self._pose_msg.pose.pose.orientation.x = float(mq[1])
        self._pose_msg.pose.pose.orientation.y = float(mq[2])
        self._pose_msg.pose.pose.orientation.z = float(mq[3])
        self._pose_pub.publish(self._pose_msg)

        odom_tuple = self._motion_faker.get_odom_pose_tuple() if self._motion_faker is not None else ext_odom
        if odom_tuple is None:
            self._node.get_logger().warn(
                f"[{self._namespace}] Waiting for odometry ({self._cfg.odom_frame} -> {self._cfg.base_frame}) "
                "before publishing map -> odom transform.",
                throttle_duration_sec=5.0,
            )
            return

        x, y, z, yaw = compute_map_to_odom_from_tuples((wx, wy, wz, wyaw), odom_tuple, flip_side)
        with self._lock:
            self._map_to_odom = (float(x), float(y), float(z), float(yaw))

        q = euler2quat(0.0, 0.0, yaw, axes="sxyz")
        self._tf_map_odom_msg.header.stamp = stamp
        mt = self._tf_map_odom_msg.transform.translation
        mt.x = float(x)
        mt.y = float(y)
        mt.z = float(z)
        mr = self._tf_map_odom_msg.transform.rotation
        mr.w = float(q[0])
        mr.x = float(q[1])
        mr.y = float(q[2])
        mr.z = float(q[3])
        self._tf_pub.publish(self._tf_msg)


class InProcessPerceptionFaker:
    """Replaces one robot's vision and IPM with 3D ball and robot detections from the ground truth."""

    def __init__(
        self,
        node: Node,
        adapter: RobotFakerAdapter,
        *,
        prefix: str,
        config: FakePerceptionConfig,
        base_frame: str,
        motion_faker: InProcessMotionFaker | None,
        rng: np.random.Generator,
    ) -> None:
        self._node = node
        self._adapter = adapter
        self._cfg = config
        self._base_frame = base_frame
        self._motion_faker = motion_faker
        self._rng = rng
        self._publish_period_ns = round(1e9 / self._cfg.rate)
        self._last_publish_ns: int | None = None

        self._balls_pub = node.create_publisher(BallArray, f"{prefix}balls_relative", 1)
        self._robots_pub = node.create_publisher(RobotArray, f"{prefix}robots_relative", 1)

    def step_precomputed(
        self,
        time_ns: int,
        stamp: TimeMsg,
        observer_index: int,
        precomputed: PrecomputedRobotPoses,
        ball_world_pos: np.ndarray | None,
    ) -> None:
        if self._last_publish_ns is not None and time_ns < self._last_publish_ns:
            self._node.get_logger().warn(
                f"[{self._adapter.namespace}] Simulation time jumped back by "
                f"{(self._last_publish_ns - time_ns) / 1e9:.2f} s; resetting perception faker rate limit."
            )
            self._last_publish_ns = None
        if self._last_publish_ns is not None and (time_ns - self._last_publish_ns) < self._publish_period_ns:
            return

        optical_trans: np.ndarray | None = None
        optical_rot: np.ndarray | None = None
        if self._cfg.fov_gated:
            if self._motion_faker is not None:
                optical_trans, optical_rot = self._motion_faker.get_camera_optical_from_base()
            elif self._adapter.get_camera_optical_from_base is not None:
                tf_pair = self._adapter.get_camera_optical_from_base()
                if tf_pair is None:
                    self._node.get_logger().warn(
                        f"[{self._adapter.namespace}] Camera optical transform unavailable; skipping fake perception.",
                        throttle_duration_sec=5.0,
                    )
                    return
                optical_trans, optical_rot = tf_pair
            else:
                self._node.get_logger().error(
                    f"[{self._adapter.namespace}] FOV-gated in-process perception requires either fake_motion "
                    "or a simulator camera optical transform provider.",
                    throttle_duration_sec=5.0,
                )
                return

        self._last_publish_ns = time_ns
        base_pos = precomputed.positions[observer_index]
        base_quat = precomputed.quats[observer_index]
        base_rot = precomputed.rots[observer_index]
        max_range = self._cfg.max_range or None

        balls_msg = build_fake_balls_msg_from_arrays(
            stamp=stamp,
            frame_id=self._base_frame,
            base_pos=base_pos,
            base_rot=base_rot,
            ball_world_pos=ball_world_pos,
            camera_info=self._adapter.camera_info,
            optical_from_base_trans=optical_trans,
            optical_from_base_rot=optical_rot,
            fov_gated=self._cfg.fov_gated,
            max_range=max_range,
            noise_stddev=self._cfg.noise_stddev,
            rng=self._rng,
        )
        self._balls_pub.publish(balls_msg)

        robots_msg = build_fake_robots_msg_precomputed(
            stamp=stamp,
            frame_id=self._base_frame,
            base_pos=base_pos,
            base_quat=base_quat,
            base_rot=base_rot,
            other_positions=precomputed.positions,
            other_quats=precomputed.quats,
            other_torso_positions=precomputed.torso_positions,
            camera_info=self._adapter.camera_info,
            optical_from_base_trans=optical_trans,
            optical_from_base_rot=optical_rot,
            fov_gated=self._cfg.fov_gated,
            max_range=max_range,
            noise_stddev=self._cfg.noise_stddev,
            rng=self._rng,
            exclude_index=observer_index,
        )
        self._robots_pub.publish(robots_msg)

    def step(
        self,
        time_ns: int,
        stamp: TimeMsg,
        observer_index: int,
        robot_poses: list[Pose],
        ball_pose: Pose | None,
    ) -> None:
        precomputed = PrecomputedRobotPoses.from_poses(robot_poses)
        ball_world_pos = (
            np.array([ball_pose.position.x, ball_pose.position.y, ball_pose.position.z], dtype=float)
            if ball_pose is not None
            else None
        )
        self.step_precomputed(time_ns, stamp, observer_index, precomputed, ball_world_pos)


class SimFakerManager:
    """Coordinates optional in-process motion, perception, localization, and field map fakers."""

    def __init__(
        self,
        node: Node,
        adapters: list[RobotFakerAdapter],
        config: SimFakersConfig,
        *,
        rng: np.random.Generator | None = None,
    ) -> None:
        self._node = node
        self.config = config
        self._rng = rng if rng is not None else np.random.default_rng()
        self._cb_group = ReentrantCallbackGroup()
        self._time_lock = threading.Lock()
        self._sim_time_ns: int = 0

        self.field_publisher: InProcessFieldPublisher | None = None
        if config.enable_localization and config.localization.publish_field_map:
            self.field_publisher = InProcessFieldPublisher(node, config.field_name, config.map_frame)

        self.motion_fakers: list[InProcessMotionFaker] = []
        self.localization_fakers: list[InProcessLocalizationFaker] = []
        self.perception_fakers: list[InProcessPerceptionFaker] = []

        tf_qos = QoSProfile(depth=100)
        for adapter in adapters:
            prefix = f"{adapter.namespace}/" if config.use_namespace else ""
            tf_pub = (
                node.create_publisher(TFMessage, f"{prefix}tf", tf_qos)
                if (config.enable_motion or config.enable_localization)
                else None
            )

            # Localization reference is wired after construction via closure so motion_faker
            # can transform map-frame LookAt targets analytically when localization is enabled.
            loc_holder: list[InProcessLocalizationFaker | None] = [None]

            motion_faker: InProcessMotionFaker | None = None
            if config.enable_motion:
                motion_faker = InProcessMotionFaker(
                    node,
                    adapter,
                    prefix=prefix,
                    config=config.motion,
                    base_frame=config.base_frame,
                    base_footprint_frame=config.base_footprint_frame,
                    odom_frame=config.odom_frame,
                    map_frame=config.map_frame,
                    camera_optical_frame=config.camera_optical_frame,
                    imu_frame=config.imu_frame,
                    tf_publisher=tf_pub,
                    get_sim_time_ns=self._get_sim_time_ns,
                    get_map_to_odom=lambda _h=loc_holder: _h[0].get_map_to_odom() if _h[0] is not None else None,
                    rng=self._rng,
                    callback_group=self._cb_group,
                )
                self.motion_fakers.append(motion_faker)

            if config.enable_localization:
                loc_faker = InProcessLocalizationFaker(
                    node,
                    namespace=adapter.namespace,
                    prefix=prefix,
                    config=config.localization,
                    tf_publisher=tf_pub,
                    motion_faker=motion_faker,
                    callback_group=self._cb_group,
                )
                loc_holder[0] = loc_faker
                self.localization_fakers.append(loc_faker)

            if config.enable_perception:
                perc_faker = InProcessPerceptionFaker(
                    node,
                    adapter,
                    prefix=prefix,
                    config=config.perception,
                    base_frame=config.base_frame,
                    motion_faker=motion_faker,
                    rng=self._rng,
                )
                self.perception_fakers.append(perc_faker)

    def _get_sim_time_ns(self) -> int:
        with self._time_lock:
            return self._sim_time_ns

    def set_sim_time_ns(self, time_ns: int) -> None:
        with self._time_lock:
            self._sim_time_ns = time_ns

    def step_motion(self, time_ns: int, stamp: TimeMsg, robot_poses: list[Pose]) -> None:
        """Advance all in-process motion fakers (call before integrating kinematic poses)."""
        self.set_sim_time_ns(time_ns)
        for faker, pose in zip(self.motion_fakers, robot_poses, strict=True):
            faker.step(time_ns, stamp, pose)

    def step_motion_planar(
        self, time_ns: int, stamp: TimeMsg, poses_xyzyaw: list[tuple[float, float, float, float]]
    ) -> None:
        """Advance all in-process motion fakers directly from planar (x, y, z, yaw) tuples."""
        self.set_sim_time_ns(time_ns)
        for faker, (x, y, z, yaw) in zip(self.motion_fakers, poses_xyzyaw, strict=True):
            faker.step_planar(time_ns, stamp, x, y, z, yaw)

    def step_perception_and_localization(
        self,
        time_ns: int,
        stamp: TimeMsg,
        robot_poses: list[Pose],
        ball_pose: Pose | None,
        *,
        first_half: bool | None = None,
    ) -> None:
        """Publish in-process fake localization and fake 3D perception for all robots."""
        self.set_sim_time_ns(time_ns)
        precomputed = PrecomputedRobotPoses.from_poses(robot_poses) if self.perception_fakers else None
        ball_world_pos = (
            np.array([ball_pose.position.x, ball_pose.position.y, ball_pose.position.z], dtype=float)
            if (self.perception_fakers and ball_pose is not None)
            else None
        )
        for idx, pose in enumerate(robot_poses):
            if self.motion_fakers:
                # Keep motion_faker's odom pose aligned with the current pose snapshot.
                self.motion_fakers[idx].update_world_pose(pose, 0.0)
            if self.localization_fakers:
                self.localization_fakers[idx].step(stamp, pose, first_half=first_half)
            if self.perception_fakers:
                assert precomputed is not None
                self.perception_fakers[idx].step_precomputed(time_ns, stamp, idx, precomputed, ball_world_pos)

    def step_perception_and_localization_planar(
        self,
        time_ns: int,
        stamp: TimeMsg,
        poses_xyzyaw: list[tuple[float, float, float, float]],
        ball_xyz: tuple[float, float, float] | None,
        *,
        first_half: bool | None = None,
    ) -> None:
        """Publish in-process fake localization and fake 3D perception from planar (x, y, z, yaw) tuples."""
        self.set_sim_time_ns(time_ns)
        precomputed = PrecomputedRobotPoses.from_planar(poses_xyzyaw) if self.perception_fakers else None
        ball_world_pos = (
            np.array([ball_xyz[0], ball_xyz[1], ball_xyz[2]], dtype=float)
            if (self.perception_fakers and ball_xyz is not None)
            else None
        )
        for idx, (x, y, z, yaw) in enumerate(poses_xyzyaw):
            if self.motion_fakers:
                # Keep motion_faker's odom pose aligned with the current pose snapshot.
                self.motion_fakers[idx].update_world_pose_planar(x, y, z, yaw, 0.0)
            if self.localization_fakers:
                self.localization_fakers[idx].step_planar(stamp, x, y, z, yaw, first_half=first_half)
            if self.perception_fakers:
                assert precomputed is not None
                self.perception_fakers[idx].step_precomputed(time_ns, stamp, idx, precomputed, ball_world_pos)

    def destroy(self) -> None:
        for faker in self.motion_fakers:
            faker.destroy()
