import math
from dataclasses import dataclass

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401 - registers PointStamped / PoseStamped transform support
import tf2_ros
from bitbots_tf_buffer import Buffer
from geometry_msgs.msg import (
    PointStamped,
    PoseStamped,
    PoseWithCovarianceStamped,
    TransformStamped,
    Twist,
    Vector3,
)
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from transforms3d.euler import euler2mat, euler2quat, quat2euler
from transforms3d.quaternions import mat2quat

from bitbots_msgs.action import Kick, LookAt, PlayAnimation
from bitbots_msgs.msg import HeadMode, RobotControlState

# Standing height (meters) of pi_plus base_link above base_footprint.
DEFAULT_BASE_HEIGHT = 0.385

# Exact pi_plus.xml kinematic chain from base_link to head_camera optical frame.
HEAD_YAW_OFFSET = np.array([0.014, -0.00026667, 0.1981], dtype=float)
HEAD_PITCH_OFFSET = np.array([0.0, 0.0, 0.0275], dtype=float)
CAMERA_IN_HEAD_PITCH = np.array([0.048925 + 0.03, 0.0053519 + 0.024, 0.058472], dtype=float)
OPTICAL_FROM_CAMERA_LINK = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=float,
)

# Joint limits (radians) matching pi_plus.xml.
HEAD_YAW_LIMITS = (-1.43, 1.43)
HEAD_PITCH_LIMITS = (-1.23, 1.01)

# Default walking velocity limits matching path_planning_parameters_template.yaml.
DEFAULT_MAX_VEL_X = 1.0
DEFAULT_MIN_VEL_X = -0.9
DEFAULT_MAX_VEL_Y = 0.3
DEFAULT_MAX_VEL_YAW = 1.0

# Kick approach & ball contact defaults matching body_behavior.yaml rl_kick envelope.
DEFAULT_KICK_CONTACT_RADIUS = 0.24
DEFAULT_KICK_MAX_REACH = 1.25
DEFAULT_KICK_TIMEOUT = 2.0
DEFAULT_KICK_STRENGTH_MIN = 0.5
DEFAULT_KICK_STRENGTH_MAX = 6.0


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(w: float, x: float, y: float, z: float) -> float:
    """Extract yaw around the z-axis from a (w, x, y, z) quaternion."""
    return float(quat2euler([w, x, y, z], axes="sxyz")[2])


def clamp_cmd_vel(
    vx: float,
    vy: float,
    wz: float,
    *,
    max_vel_x: float = DEFAULT_MAX_VEL_X,
    min_vel_x: float = DEFAULT_MIN_VEL_X,
    max_vel_y: float = DEFAULT_MAX_VEL_Y,
    max_vel_yaw: float = DEFAULT_MAX_VEL_YAW,
) -> tuple[float, float, float]:
    """Clamp planar velocity commands to the robot's walking envelope."""
    return (
        float(np.clip(vx, min_vel_x, max_vel_x)),
        float(np.clip(vy, -max_vel_y, max_vel_y)),
        float(np.clip(wz, -max_vel_yaw, max_vel_yaw)),
    )


def smooth_velocity(
    current: tuple[float, float, float],
    target: tuple[float, float, float],
    dt: float,
    tau: float,
) -> tuple[float, float, float]:
    """Apply rate-independent first-order exponential velocity smoothing."""
    if tau <= 0.0 or dt <= 0.0:
        return target
    alpha = 1.0 - math.exp(-dt / tau)
    return (
        current[0] + alpha * (target[0] - current[0]),
        current[1] + alpha * (target[1] - current[1]),
        current[2] + alpha * (target[2] - current[2]),
    )


def compute_camera_optical_transform(head_yaw: float, head_pitch: float) -> tuple[np.ndarray, np.ndarray]:
    """Compute translation and (w, x, y, z) quaternion from base_link to zed_left_camera_optical_frame."""
    r_yaw = euler2mat(0.0, 0.0, head_yaw, axes="sxyz")
    r_pitch = euler2mat(0.0, head_pitch, 0.0, axes="sxyz")
    translation = HEAD_YAW_OFFSET + r_yaw @ (HEAD_PITCH_OFFSET + r_pitch @ CAMERA_IN_HEAD_PITCH)
    rotation = r_yaw @ r_pitch @ OPTICAL_FROM_CAMERA_LINK
    quat_wxyz = np.asarray(mat2quat(rotation), dtype=float)
    return translation, quat_wxyz


def compute_head_target_for_point(point_in_base: np.ndarray) -> tuple[float, float]:
    """Compute clamped (head_yaw, head_pitch) in radians to look at a 3D point in base_link."""
    head_origin = HEAD_YAW_OFFSET + HEAD_PITCH_OFFSET
    delta = np.asarray(point_in_base, dtype=float) - head_origin
    horiz_dist = math.hypot(float(delta[0]), float(delta[1]))
    yaw = math.atan2(float(delta[1]), float(delta[0]))
    # Positive head_pitch rotates around +y in base_link, pitching the camera downward toward -z.
    pitch = math.atan2(-float(delta[2]), max(horiz_dist, 1e-4))
    return (
        float(np.clip(yaw, HEAD_YAW_LIMITS[0], HEAD_YAW_LIMITS[1])),
        float(np.clip(pitch, HEAD_PITCH_LIMITS[0], HEAD_PITCH_LIMITS[1])),
    )


def step_head_controller(
    current_yaw: float,
    current_pitch: float,
    mode: int,
    *,
    sim_time_s: float,
    dt: float,
    ball_in_base: np.ndarray | None = None,
    look_at_target: np.ndarray | None = None,
    max_speed: float = 3.0,
) -> tuple[float, float]:
    """Advance the folded-in 2-DOF kinematic head controller by one step."""
    if look_at_target is not None:
        target_yaw, target_pitch = compute_head_target_for_point(look_at_target)
    elif mode == HeadMode.DONT_MOVE:
        return current_yaw, current_pitch
    elif mode == HeadMode.LOOK_FORWARD:
        target_yaw, target_pitch = 0.0, 0.25
    elif mode == HeadMode.TRACK_BALL and ball_in_base is not None:
        target_yaw, target_pitch = compute_head_target_for_point(ball_in_base)
    elif mode in (HeadMode.SEARCH_FRONT, HeadMode.SEARCH_BALL_PENALTY, HeadMode.TRACK_BALL):
        target_yaw = 0.85 * math.sin(1.4 * sim_time_s)
        target_pitch = 0.50 + 0.22 * math.sin(0.7 * sim_time_s)
    else:
        # SEARCH_FIELD_FEATURES and default fallback: wider sweep covering lines and ball
        target_yaw = 1.15 * math.sin(1.1 * sim_time_s)
        target_pitch = 0.42 + 0.25 * math.sin(0.55 * sim_time_s)

    target_yaw = float(np.clip(target_yaw, HEAD_YAW_LIMITS[0], HEAD_YAW_LIMITS[1]))
    target_pitch = float(np.clip(target_pitch, HEAD_PITCH_LIMITS[0], HEAD_PITCH_LIMITS[1]))

    max_step = max(0.0, max_speed * max(0.0, dt))
    new_yaw = current_yaw + float(np.clip(target_yaw - current_yaw, -max_step, max_step))
    new_pitch = current_pitch + float(np.clip(target_pitch - current_pitch, -max_step, max_step))
    return new_yaw, new_pitch


def compute_relative_odom_pose(
    spawn_x: float,
    spawn_y: float,
    spawn_yaw: float,
    world_x: float,
    world_y: float,
    world_z: float,
    world_yaw: float,
) -> tuple[float, float, float, float]:
    """Express the current world pose relative to the spawn pose (the odom frame origin)."""
    dx = world_x - spawn_x
    dy = world_y - spawn_y
    cos_s = math.cos(-spawn_yaw)
    sin_s = math.sin(-spawn_yaw)
    odom_x = cos_s * dx - sin_s * dy
    odom_y = sin_s * dx + cos_s * dy
    odom_yaw = wrap_angle(world_yaw - spawn_yaw)
    return odom_x, odom_y, world_z, odom_yaw


def compute_kick_approach_and_impulse(
    ball_in_base_xy: tuple[float, float] | None,
    kick_dir_body: float,
    strength: float,
    *,
    contact_radius: float = DEFAULT_KICK_CONTACT_RADIUS,
    max_reach: float = DEFAULT_KICK_MAX_REACH,
    max_vel_x: float = DEFAULT_MAX_VEL_X,
    min_vel_x: float = DEFAULT_MIN_VEL_X,
    max_vel_y: float = DEFAULT_MAX_VEL_Y,
    max_vel_yaw: float = DEFAULT_MAX_VEL_YAW,
    kick_speed_noise_stddev: float = 0.0,
    kick_angle_noise_stddev: float = 0.0,
    rng: np.random.Generator | None = None,
) -> tuple[tuple[float, float, float] | None, tuple[float, float, float] | None]:
    """Decide whether to approach the ball or strike it during an active rl_kick goal.

    Returns ``(approach_cmd_vel, ball_impulse_body)`` where at most one entry is non-None:
    - ``(None, impulse)`` once the ball is within ``contact_radius`` of the robot.
    - ``(cmd_vel, None)`` while closing the approach gap toward the ball.
    - ``(None, None)`` if no ball position is available or the ball is beyond ``max_reach``.
    """
    if ball_in_base_xy is None:
        return None, None

    bx, by = float(ball_in_base_xy[0]), float(ball_in_base_xy[1])
    dist = math.hypot(bx, by)
    if dist > max_reach:
        return None, None

    heading_err = wrap_angle(kick_dir_body)
    if dist <= contact_radius:
        speed = float(np.clip(strength, DEFAULT_KICK_STRENGTH_MIN, DEFAULT_KICK_STRENGTH_MAX))
        angle = kick_dir_body
        if rng is not None:
            if kick_speed_noise_stddev > 0.0:
                speed = max(0.2, speed + float(rng.normal(scale=kick_speed_noise_stddev)))
            if kick_angle_noise_stddev > 0.0:
                angle += float(rng.normal(scale=kick_angle_noise_stddev))
        return None, (speed * math.cos(angle), speed * math.sin(angle), 0.1)

    # Close the approach gap (body_behavior triggers rl_kick from ~0.6 m away) while
    # turning toward the requested kick heading.
    vx = 2.0 * bx
    vy = 2.0 * by
    wz = 2.5 * heading_err
    return (
        clamp_cmd_vel(
            vx,
            vy,
            wz,
            max_vel_x=max_vel_x,
            min_vel_x=min_vel_x,
            max_vel_y=max_vel_y,
            max_vel_yaw=max_vel_yaw,
        ),
        None,
    )


@dataclass
class _ActiveKick:
    goal_handle: object
    future: Future
    kick_dir_odom: float | None
    kick_dir_body_fallback: float
    strength: float
    start_time_ns: int
    timeout_ns: int
    impulse_sent: bool = False
    post_kick_end_ns: int = 0


@dataclass
class _ActiveAnimation:
    goal_handle: object
    future: Future
    start_time_ns: int
    duration_ns: int


@dataclass
class _ActiveLookAt:
    goal_handle: object
    future: Future
    target_in_base: np.ndarray
    deadline_ns: int


class MotionFaker(Node):
    """Replaces the robot motion stack (RL motion, HCM, odometry, head mover, URDF TF) with kinematic motion."""

    def __init__(self) -> None:
        super().__init__("motion_faker")

        self.odom_frame = str(self.declare_parameter("odom_frame", "odom").value)
        self.base_frame = str(self.declare_parameter("base_frame", "base_link").value)
        self.base_footprint_frame = str(self.declare_parameter("base_footprint_frame", "base_footprint").value)
        self.camera_optical_frame = str(
            self.declare_parameter("camera_optical_frame", "zed_left_camera_optical_frame").value
        )
        self.imu_frame = str(self.declare_parameter("imu_frame", "imu_frame").value)
        self.base_height = float(self.declare_parameter("base_height", DEFAULT_BASE_HEIGHT).value)

        self.rate = float(self.declare_parameter("rate", 25.0).value)
        self.max_vel_x = float(self.declare_parameter("max_vel_x", DEFAULT_MAX_VEL_X).value)
        self.min_vel_x = float(self.declare_parameter("min_vel_x", DEFAULT_MIN_VEL_X).value)
        self.max_vel_y = float(self.declare_parameter("max_vel_y", DEFAULT_MAX_VEL_Y).value)
        self.max_vel_yaw = float(self.declare_parameter("max_vel_yaw", DEFAULT_MAX_VEL_YAW).value)
        self.smoothing_tau = float(self.declare_parameter("smoothing_tau", 0.06).value)
        self.cmd_vel_timeout = float(self.declare_parameter("cmd_vel_timeout", 0.5).value)

        self.head_max_speed = float(self.declare_parameter("head_max_speed", 3.0).value)
        self.animation_duration = float(self.declare_parameter("animation_duration", 0.8).value)
        self.default_kick_timeout = float(self.declare_parameter("kick_timeout", DEFAULT_KICK_TIMEOUT).value)
        self.kick_contact_radius = float(
            self.declare_parameter("kick_contact_radius", DEFAULT_KICK_CONTACT_RADIUS).value
        )
        self.kick_max_reach = float(self.declare_parameter("kick_max_reach", DEFAULT_KICK_MAX_REACH).value)
        self.kick_post_duration = float(self.declare_parameter("kick_post_duration", 0.25).value)
        self.kick_speed_noise_stddev = float(self.declare_parameter("kick_speed_noise_stddev", 0.0).value)
        self.kick_angle_noise_stddev = float(self.declare_parameter("kick_angle_noise_stddev", 0.0).value)
        self.odom_drift_stddev = float(self.declare_parameter("odom_drift_stddev", 0.0).value)

        if self.rate <= 0.0:
            raise ValueError("Parameter 'rate' must be strictly positive.")

        self._rng = np.random.default_rng()
        self._cb_group = ReentrantCallbackGroup()

        self.tf_buffer = Buffer(Duration(seconds=10.0), self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)

        # Latest external inputs
        self._target_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._current_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_cmd_vel_ns: int | None = None
        self._hcm_deactivated = False
        self._head_mode: int = HeadMode.LOOK_FORWARD
        self._head_yaw = 0.0
        self._head_pitch = 0.25

        # World / odom tracking (updated from ground_truth/pose)
        self._spawn_pose: tuple[float, float, float] | None = None
        self._latest_gt_pose: PoseStamped | None = None
        self._odom_drift = np.zeros(3, dtype=float)  # (dx, dy, dyaw)
        self._latest_ball_msg: PoseWithCovarianceStamped | None = None
        self._last_step_ns: int | None = None

        # Active action goals driven by the sim-clock timer (no blocking sleeps)
        self._active_kick: _ActiveKick | None = None
        self._active_animation: _ActiveAnimation | None = None
        self._active_look_at: _ActiveLookAt | None = None

        # Publishers
        self.robot_state_pub = self.create_publisher(RobotControlState, "robot_state", 1)
        self.imu_pub = self.create_publisher(Imu, "imu/data", 1)
        self.sim_cmd_vel_pub = self.create_publisher(Twist, "fake_motion/cmd_vel", 1)
        self.sim_head_pub = self.create_publisher(Vector3, "fake_motion/head_angles", 1)
        self.sim_kick_pub = self.create_publisher(Vector3, "fake_motion/kick_impulse", 1)

        # Subscriptions
        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 1, callback_group=self._cb_group)
        self.create_subscription(HeadMode, "head_mode", self._on_head_mode, 10, callback_group=self._cb_group)
        self.create_subscription(Bool, "hcm_deactivate", self._on_hcm_deactivate, 1, callback_group=self._cb_group)
        self.create_subscription(Bool, "/kick", self._on_walk_kick, 1, callback_group=self._cb_group)
        self.create_subscription(
            PoseStamped, "ground_truth/pose", self._on_ground_truth, 1, callback_group=self._cb_group
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "ball_position_relative_filtered",
            self._on_ball_filtered,
            1,
            callback_group=self._cb_group,
        )

        # Action servers
        self._kick_server = ActionServer(
            self,
            Kick,
            "rl_kick",
            execute_callback=self._execute_kick,
            goal_callback=self._kick_goal_cb,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self._anim_server = ActionServer(
            self,
            PlayAnimation,
            "animation",
            execute_callback=self._execute_animation,
            goal_callback=self._anim_goal_cb,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self._look_at_server = ActionServer(
            self,
            LookAt,
            "look_at_goal",
            execute_callback=self._execute_look_at,
            goal_callback=lambda _req: GoalResponse.ACCEPT,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )

        self._publish_static_transforms()
        self.create_timer(1.0 / self.rate, self._step, callback_group=self._cb_group, clock=self.get_clock())

    def _publish_static_transforms(self) -> None:
        stamp = self.get_clock().now().to_msg()
        bf_tf = TransformStamped()
        bf_tf.header.stamp = stamp
        bf_tf.header.frame_id = self.base_frame
        bf_tf.child_frame_id = self.base_footprint_frame
        bf_tf.transform.translation.z = -self.base_height
        bf_tf.transform.rotation.w = 1.0

        imu_tf = TransformStamped()
        imu_tf.header.stamp = stamp
        imu_tf.header.frame_id = self.base_frame
        imu_tf.child_frame_id = self.imu_frame
        imu_tf.transform.rotation.w = 1.0

        self.static_tf_broadcaster.sendTransform([bf_tf, imu_tf])

    def _on_cmd_vel(self, msg: Twist) -> None:
        now_ns = self.get_clock().now().nanoseconds
        # Bit-Bots walking stop convention (pathfinding_capsule.py): non-zero angular.x stops walking.
        if msg.angular.x != 0.0:
            self._target_cmd_vel = (0.0, 0.0, 0.0)
            self._last_cmd_vel_ns = now_ns
            return
        self._target_cmd_vel = clamp_cmd_vel(
            msg.linear.x,
            msg.linear.y,
            msg.angular.z,
            max_vel_x=self.max_vel_x,
            min_vel_x=self.min_vel_x,
            max_vel_y=self.max_vel_y,
            max_vel_yaw=self.max_vel_yaw,
        )
        self._last_cmd_vel_ns = now_ns

    def _on_head_mode(self, msg: HeadMode) -> None:
        self._head_mode = int(msg.head_mode)

    def _on_hcm_deactivate(self, msg: Bool) -> None:
        self._hcm_deactivated = bool(msg.data)

    def _on_walk_kick(self, _msg: Bool) -> None:
        # Legacy walk-kick topic; send a gentle forward impulse if ball is at the feet.
        impulse = Vector3(x=2.0, y=0.0, z=0.05)
        self.sim_kick_pub.publish(impulse)

    def _on_ground_truth(self, msg: PoseStamped) -> None:
        self._latest_gt_pose = msg
        p = msg.pose.position
        o = msg.pose.orientation
        yaw = yaw_from_quaternion(o.w, o.x, o.y, o.z)
        if self._spawn_pose is None:
            self._spawn_pose = (float(p.x), float(p.y), yaw)

    def _on_ball_filtered(self, msg: PoseWithCovarianceStamped) -> None:
        self._latest_ball_msg = msg

    def _kick_goal_cb(self, _goal_request: Kick.Goal) -> GoalResponse:
        if self._active_kick is not None or self._active_animation is not None or self._hcm_deactivated:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_kick(self, goal_handle) -> Kick.Result:
        req: Kick.Goal = goal_handle.request
        kick_dir_body = math.atan2(float(req.y), float(req.x))
        kick_dir_odom: float | None = None
        odom_yaw = self._current_odom_yaw()
        if odom_yaw is not None:
            kick_dir_odom = wrap_angle(odom_yaw + kick_dir_body)

        timeout_s = float(req.timeout) if req.timeout > 0.0 else self.default_kick_timeout
        now_ns = self.get_clock().now().nanoseconds
        future: Future = Future()
        self._active_kick = _ActiveKick(
            goal_handle=goal_handle,
            future=future,
            kick_dir_odom=kick_dir_odom,
            kick_dir_body_fallback=kick_dir_body,
            strength=float(req.strength),
            start_time_ns=now_ns,
            timeout_ns=round(timeout_s * 1e9),
        )
        return await future

    def _anim_goal_cb(self, _goal_request: PlayAnimation.Goal) -> GoalResponse:
        if self._active_animation is not None:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_animation(self, goal_handle) -> PlayAnimation.Result:
        now_ns = self.get_clock().now().nanoseconds
        future: Future = Future()
        self._active_animation = _ActiveAnimation(
            goal_handle=goal_handle,
            future=future,
            start_time_ns=now_ns,
            duration_ns=round(max(0.05, self.animation_duration) * 1e9),
        )
        return await future

    async def _execute_look_at(self, goal_handle) -> LookAt.Result:
        req: LookAt.Goal = goal_handle.request
        target_in_base: np.ndarray | None = None
        try:
            transformed: PointStamped = self.tf_buffer.transform(
                req.look_at_position, self.base_frame, timeout=Duration(seconds=0.1)
            )
            target_in_base = np.array([transformed.point.x, transformed.point.y, transformed.point.z], dtype=float)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
            self.get_logger().warn(f"LookAt transform failed: {ex}", throttle_duration_sec=5.0)
            goal_handle.abort()
            return LookAt.Result(success=False)

        now_ns = self.get_clock().now().nanoseconds
        future: Future = Future()
        self._active_look_at = _ActiveLookAt(
            goal_handle=goal_handle,
            future=future,
            target_in_base=target_in_base,
            deadline_ns=now_ns + round(2.0 * 1e9),
        )
        return await future

    def _current_odom_yaw(self) -> float | None:
        if self._latest_gt_pose is None or self._spawn_pose is None:
            return None
        o = self._latest_gt_pose.pose.orientation
        world_yaw = yaw_from_quaternion(o.w, o.x, o.y, o.z)
        return wrap_angle(world_yaw - self._spawn_pose[2] + float(self._odom_drift[2]))

    def _ball_in_base(self) -> np.ndarray | None:
        msg = self._latest_ball_msg
        if msg is None:
            return None
        # Ignore uninitialized/stale high-covariance ball filter estimates.
        cov_x = float(msg.pose.covariance[0])
        cov_y = float(msg.pose.covariance[7])
        if cov_x > 25.0 or cov_y > 25.0:
            return None
        pt = PointStamped()
        pt.header = msg.header
        pt.point = msg.pose.pose.position
        if pt.header.frame_id == self.base_frame:
            return np.array([pt.point.x, pt.point.y, pt.point.z], dtype=float)
        if pt.header.frame_id == self.base_footprint_frame:
            return np.array([pt.point.x, pt.point.y, pt.point.z - self.base_height], dtype=float)
        try:
            # Use latest TF (stamp 0) so minor stamp skew never drops ball tracking
            pt.header.stamp = Time().to_msg()
            transformed = self.tf_buffer.transform(pt, self.base_frame, timeout=Duration(seconds=0.02))
            return np.array([transformed.point.x, transformed.point.y, transformed.point.z], dtype=float)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None

    def _step(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if self._last_step_ns is None or now_ns < self._last_step_ns:
            dt = 1.0 / self.rate
        else:
            dt = min((now_ns - self._last_step_ns) / 1e9, 0.25)
        self._last_step_ns = now_ns
        sim_time_s = now_ns / 1e9

        # 1. Advance active animation
        if self._active_animation is not None:
            anim = self._active_animation
            if anim.goal_handle.is_cancel_requested:
                anim.goal_handle.canceled()
                anim.future.set_result(PlayAnimation.Result(successful=False))
                self._active_animation = None
            else:
                elapsed = max(0, now_ns - anim.start_time_ns)
                pct = min(100, int(100 * elapsed / max(1, anim.duration_ns)))
                anim.goal_handle.publish_feedback(PlayAnimation.Feedback(percent_done=pct))
                if elapsed >= anim.duration_ns:
                    anim.goal_handle.succeed()
                    anim.future.set_result(PlayAnimation.Result(successful=True))
                    self._active_animation = None

        # 2. Compute desired planar velocity and robot_state
        ball_base = self._ball_in_base()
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
            desired_vel = self._step_kick(now_ns, ball_base)
        else:
            if self._last_cmd_vel_ns is not None and (now_ns - self._last_cmd_vel_ns) <= round(
                self.cmd_vel_timeout * 1e9
            ):
                desired_vel = self._target_cmd_vel
            if any(abs(v) > 1e-3 for v in desired_vel):
                state = RobotControlState.WALKING

        self._current_cmd_vel = smooth_velocity(self._current_cmd_vel, desired_vel, dt, self.smoothing_tau)

        # Publish gated velocity to simulator backend
        vel_msg = Twist()
        vel_msg.linear.x = self._current_cmd_vel[0]
        vel_msg.linear.y = self._current_cmd_vel[1]
        vel_msg.angular.z = self._current_cmd_vel[2]
        self.sim_cmd_vel_pub.publish(vel_msg)

        # 3. Advance folded-in 2-DOF head controller + LookAt action
        look_target: np.ndarray | None = None
        if self._active_look_at is not None:
            la = self._active_look_at
            if la.goal_handle.is_cancel_requested:
                la.goal_handle.canceled()
                la.future.set_result(LookAt.Result(success=False))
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
            max_speed=self.head_max_speed,
        )

        if self._active_look_at is not None:
            la = self._active_look_at
            tgt_yaw, tgt_pitch = compute_head_target_for_point(la.target_in_base)
            err = math.hypot(tgt_yaw - self._head_yaw, tgt_pitch - self._head_pitch)
            if err < 0.05 or now_ns >= la.deadline_ns:
                la.goal_handle.succeed()
                la.future.set_result(LookAt.Result(success=err < 0.15))
                self._active_look_at = None

        self.sim_head_pub.publish(Vector3(x=self._head_yaw, y=self._head_pitch, z=0.0))

        # 4. Publish robot_state, minimal TF (odom -> base_link, base_link -> camera_optical), and upright IMU
        self.robot_state_pub.publish(RobotControlState(state=state))
        stamp = now.to_msg()
        self._publish_dynamic_transforms(stamp, dt)
        self._publish_imu(stamp)

    def _step_kick(self, now_ns: int, ball_base: np.ndarray | None) -> tuple[float, float, float]:
        kick = self._active_kick
        assert kick is not None

        if kick.goal_handle.is_cancel_requested:
            kick.goal_handle.canceled()
            kick.future.set_result(Kick.Result(result=Kick.Result.ABORTED))
            self._active_kick = None
            return (0.0, 0.0, 0.0)

        elapsed_ns = max(0, now_ns - kick.start_time_ns)
        remaining_s = max(0.0, (kick.timeout_ns - elapsed_ns) / 1e9)
        kick.goal_handle.publish_feedback(Kick.Feedback(time_remaining=remaining_s))

        if kick.impulse_sent:
            if now_ns >= kick.post_kick_end_ns:
                kick.goal_handle.succeed()
                kick.future.set_result(Kick.Result(result=Kick.Result.SUCCESS))
                self._active_kick = None
            return (0.0, 0.0, 0.0)

        if elapsed_ns >= kick.timeout_ns:
            kick.goal_handle.succeed()
            kick.future.set_result(Kick.Result(result=Kick.Result.UNREACHABLE))
            self._active_kick = None
            return (0.0, 0.0, 0.0)

        odom_yaw = self._current_odom_yaw()
        if kick.kick_dir_odom is not None and odom_yaw is not None:
            kick_dir_body = wrap_angle(kick.kick_dir_odom - odom_yaw)
        else:
            kick_dir_body = kick.kick_dir_body_fallback

        ball_xy = (float(ball_base[0]), float(ball_base[1])) if ball_base is not None else None
        approach_vel, impulse = compute_kick_approach_and_impulse(
            ball_xy,
            kick_dir_body,
            kick.strength,
            contact_radius=self.kick_contact_radius,
            max_reach=self.kick_max_reach,
            max_vel_x=self.max_vel_x,
            min_vel_x=self.min_vel_x,
            max_vel_y=self.max_vel_y,
            max_vel_yaw=self.max_vel_yaw,
            kick_speed_noise_stddev=self.kick_speed_noise_stddev,
            kick_angle_noise_stddev=self.kick_angle_noise_stddev,
            rng=self._rng,
        )
        if impulse is not None:
            self.sim_kick_pub.publish(Vector3(x=impulse[0], y=impulse[1], z=impulse[2]))
            kick.impulse_sent = True
            kick.post_kick_end_ns = now_ns + round(self.kick_post_duration * 1e9)
            return (0.0, 0.0, 0.0)
        return approach_vel if approach_vel is not None else (0.0, 0.0, 0.0)

    def _publish_dynamic_transforms(self, stamp, dt: float) -> None:
        transforms: list[TransformStamped] = []

        if self._latest_gt_pose is not None and self._spawn_pose is not None:
            if self.odom_drift_stddev > 0.0 and any(abs(v) > 1e-3 for v in self._current_cmd_vel):
                self._odom_drift += self._rng.normal(scale=self.odom_drift_stddev * math.sqrt(max(dt, 1e-4)), size=3)
            p = self._latest_gt_pose.pose.position
            o = self._latest_gt_pose.pose.orientation
            world_yaw = yaw_from_quaternion(o.w, o.x, o.y, o.z)
            ox, oy, oz, oyaw = compute_relative_odom_pose(
                self._spawn_pose[0],
                self._spawn_pose[1],
                self._spawn_pose[2],
                float(p.x),
                float(p.y),
                float(p.z),
                world_yaw,
            )
            ox += float(self._odom_drift[0])
            oy += float(self._odom_drift[1])
            oyaw = wrap_angle(oyaw + float(self._odom_drift[2]))

            odom_tf = TransformStamped()
            odom_tf.header.stamp = stamp
            odom_tf.header.frame_id = self.odom_frame
            odom_tf.child_frame_id = self.base_frame
            odom_tf.transform.translation.x = ox
            odom_tf.transform.translation.y = oy
            odom_tf.transform.translation.z = oz
            q_odom = euler2quat(0.0, 0.0, oyaw, axes="sxyz")
            odom_tf.transform.rotation.w = float(q_odom[0])
            odom_tf.transform.rotation.x = float(q_odom[1])
            odom_tf.transform.rotation.y = float(q_odom[2])
            odom_tf.transform.rotation.z = float(q_odom[3])
            transforms.append(odom_tf)

        cam_trans, cam_quat = compute_camera_optical_transform(self._head_yaw, self._head_pitch)
        cam_tf = TransformStamped()
        cam_tf.header.stamp = stamp
        cam_tf.header.frame_id = self.base_frame
        cam_tf.child_frame_id = self.camera_optical_frame
        cam_tf.transform.translation.x = float(cam_trans[0])
        cam_tf.transform.translation.y = float(cam_trans[1])
        cam_tf.transform.translation.z = float(cam_trans[2])
        cam_tf.transform.rotation.w = float(cam_quat[0])
        cam_tf.transform.rotation.x = float(cam_quat[1])
        cam_tf.transform.rotation.y = float(cam_quat[2])
        cam_tf.transform.rotation.z = float(cam_quat[3])
        transforms.append(cam_tf)

        self.tf_broadcaster.sendTransform(transforms)

    def _publish_imu(self, stamp) -> None:
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        imu.orientation.w = 1.0
        imu.angular_velocity.z = float(self._current_cmd_vel[2])
        imu.linear_acceleration.z = 9.81
        self.imu_pub.publish(imu)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotionFaker()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
