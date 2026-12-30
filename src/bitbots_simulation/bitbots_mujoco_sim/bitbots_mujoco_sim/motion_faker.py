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
from transforms3d.euler import euler2quat, quat2euler
from transforms3d.quaternions import mat2quat, qmult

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
OPTICAL_FROM_CAMERA_QUAT = np.asarray(mat2quat(OPTICAL_FROM_CAMERA_LINK), dtype=float)
_HEAD_YAW_OFFSET_TUPLE = (float(HEAD_YAW_OFFSET[0]), float(HEAD_YAW_OFFSET[1]), float(HEAD_YAW_OFFSET[2]))
_HEAD_PITCH_OFFSET_TUPLE = (float(HEAD_PITCH_OFFSET[0]), float(HEAD_PITCH_OFFSET[1]), float(HEAD_PITCH_OFFSET[2]))
_CAMERA_IN_HEAD_PITCH_TUPLE = (
    float(CAMERA_IN_HEAD_PITCH[0]),
    float(CAMERA_IN_HEAD_PITCH[1]),
    float(CAMERA_IN_HEAD_PITCH[2]),
)
_HEAD_ORIGIN_TUPLE = (
    _HEAD_YAW_OFFSET_TUPLE[0] + _HEAD_PITCH_OFFSET_TUPLE[0],
    _HEAD_YAW_OFFSET_TUPLE[1] + _HEAD_PITCH_OFFSET_TUPLE[1],
    _HEAD_YAW_OFFSET_TUPLE[2] + _HEAD_PITCH_OFFSET_TUPLE[2],
)

# Joint limits (radians) matching pi_plus.xml.
HEAD_YAW_LIMITS = (-1.43, 1.43)
HEAD_PITCH_LIMITS = (-1.23, 1.01)

# Default walking velocity limits and per-axis response constants calibrated to the Pi Plus AMP walk policy.
DEFAULT_MAX_VEL_X = 1.76
DEFAULT_MIN_VEL_X = -0.96
DEFAULT_MAX_VEL_Y = 0.84
DEFAULT_MAX_VEL_YAW = 0.93
DEFAULT_YAW_ROLLOFF_START_VX = 1.0
DEFAULT_YAW_ROLLOFF_END_VX = 1.4
DEFAULT_YAW_ROLLOFF_MIN_GAIN = 0.60
DEFAULT_VX_RISE_TAU = 0.34
DEFAULT_VX_STOP_TAU = 0.245
DEFAULT_VY_TAU = 0.135
DEFAULT_WZ_TAU = 0.06

# Kick approach, ball contact, and launch speed defaults calibrated to the Pi Plus AMP kick policy.
DEFAULT_KICK_CONTACT_RADIUS = 0.34
DEFAULT_KICK_SWING_ESCAPE_RADIUS = 0.46
DEFAULT_KICK_MAX_REACH = 1.0
DEFAULT_KICK_TIMEOUT = 0.0
DEFAULT_KICK_SWING_DURATION = 0.32
DEFAULT_KICK_POST_DURATION = 0.35
DEFAULT_KICK_BALL_LOST_TIMEOUT = 0.5
DEFAULT_KICK_APPROACH_MAX_VX = 1.15
DEFAULT_KICK_APPROACH_MIN_VX = -0.35
DEFAULT_KICK_APPROACH_MAX_VY = 0.42
DEFAULT_KICK_ALIGN_TOLERANCE = math.radians(75.0)
DEFAULT_KICK_SETUP_OFFSET = 0.24
DEFAULT_KICK_ORBIT_CLEARANCE = 0.38
DEFAULT_KICK_SPEED_SLOPE = 1.356
DEFAULT_KICK_SPEED_INTERCEPT = -0.583
DEFAULT_KICK_SPEED_MIN = 0.5
DEFAULT_KICK_SPEED_CAP = 7.80
DEFAULT_KICK_SPEED_NOISE_STDDEV = 0.83
DEFAULT_KICK_ANGLE_NOISE_STDDEV = 0.118
DEFAULT_KICK_HEADING_BIAS = 0.045
DEFAULT_MOVING_BALL_DEGRADE_THRESHOLD = 0.40
DEFAULT_MOVING_BALL_SPEED_SLOPE = 0.28
DEFAULT_MOVING_BALL_MIN_SPEED_SCALE = 0.35
DEFAULT_MOVING_BALL_ANGLE_STD_SLOPE = 0.24
DEFAULT_MOVING_BALL_MAX_EXTRA_ANGLE_STD = 0.65


def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else (hi if value > hi else value)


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
    yaw_rolloff_start_vx: float = DEFAULT_YAW_ROLLOFF_START_VX,
    yaw_rolloff_end_vx: float = DEFAULT_YAW_ROLLOFF_END_VX,
    yaw_rolloff_min_gain: float = DEFAULT_YAW_ROLLOFF_MIN_GAIN,
) -> tuple[float, float, float]:
    """Clamp planar velocity commands to the walking envelope and apply high-speed yaw attenuation."""
    vx_c = _clamp(float(vx), min_vel_x, max_vel_x)
    vy_c = _clamp(float(vy), -max_vel_y, max_vel_y)
    wz_c = _clamp(float(wz), -max_vel_yaw, max_vel_yaw)
    if yaw_rolloff_end_vx > yaw_rolloff_start_vx and yaw_rolloff_min_gain < 1.0:
        frac = _clamp((abs(vx_c) - yaw_rolloff_start_vx) / (yaw_rolloff_end_vx - yaw_rolloff_start_vx), 0.0, 1.0)
        wz_c *= 1.0 - frac * (1.0 - yaw_rolloff_min_gain)
    return vx_c, vy_c, wz_c


def _smooth_axis(current: float, target: float, dt: float, tau: float) -> float:
    if tau <= 0.0 or dt <= 0.0:
        return target
    alpha = 1.0 - math.exp(-dt / tau)
    return current + alpha * (target - current)


def smooth_velocity(
    current: tuple[float, float, float],
    target: tuple[float, float, float],
    dt: float,
    tau: float,
    *,
    tau_vx_stop: float | None = None,
    tau_vy: float | None = None,
    tau_wz: float | None = None,
) -> tuple[float, float, float]:
    """Apply rate-independent first-order exponential velocity smoothing (optionally per axis)."""
    if dt <= 0.0:
        return target
    tx_stop = tau if tau_vx_stop is None else tau_vx_stop
    ty = tau if tau_vy is None else tau_vy
    tz = tau if tau_wz is None else tau_wz
    tx = tx_stop if abs(target[0]) < abs(current[0]) else tau
    return (
        _smooth_axis(current[0], target[0], dt, tx),
        _smooth_axis(current[1], target[1], dt, ty),
        _smooth_axis(current[2], target[2], dt, tz),
    )


def compute_kick_launch_speed(
    strength: float,
    *,
    slope: float = DEFAULT_KICK_SPEED_SLOPE,
    intercept: float = DEFAULT_KICK_SPEED_INTERCEPT,
    v_min: float = DEFAULT_KICK_SPEED_MIN,
    v_cap: float = DEFAULT_KICK_SPEED_CAP,
) -> float:
    """Map an rl_kick strength command to nominal stationary ball launch speed."""
    return _clamp(slope * float(strength) + intercept, v_min, v_cap)


def compute_camera_optical_transform_and_rot(
    head_yaw: float, head_pitch: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute (translation, quat_wxyz, rot_3x3) from base_link to zed_left_camera_optical_frame."""
    cy = math.cos(head_yaw)
    sy = math.sin(head_yaw)
    cp = math.cos(head_pitch)
    sp = math.sin(head_pitch)

    cx, cy_off, cz = _CAMERA_IN_HEAD_PITCH_TUPLE
    # p_pitch = HEAD_PITCH_OFFSET + R_y(head_pitch) @ CAMERA_IN_HEAD_PITCH
    px = cp * cx + sp * cz + _HEAD_PITCH_OFFSET_TUPLE[0]
    py = cy_off + _HEAD_PITCH_OFFSET_TUPLE[1]
    pz = -sp * cx + cp * cz + _HEAD_PITCH_OFFSET_TUPLE[2]

    # translation = HEAD_YAW_OFFSET + R_z(head_yaw) @ p_pitch
    tx = _HEAD_YAW_OFFSET_TUPLE[0] + cy * px - sy * py
    ty = _HEAD_YAW_OFFSET_TUPLE[1] + sy * px + cy * py
    tz = _HEAD_YAW_OFFSET_TUPLE[2] + pz
    translation = np.array([tx, ty, tz], dtype=float)

    # R_z(head_yaw) @ R_y(head_pitch) @ OPTICAL_FROM_CAMERA_LINK
    rot = np.array(
        [
            [sy, -cy * sp, cy * cp],
            [-cy, -sy * sp, sy * cp],
            [0.0, -cp, -sp],
        ],
        dtype=float,
    )
    q_head = euler2quat(0.0, head_pitch, head_yaw, axes="sxyz")
    quat_wxyz = np.asarray(qmult(q_head, OPTICAL_FROM_CAMERA_QUAT), dtype=float)
    return translation, quat_wxyz, rot


def compute_camera_optical_transform(head_yaw: float, head_pitch: float) -> tuple[np.ndarray, np.ndarray]:
    """Compute translation and (w, x, y, z) quaternion from base_link to zed_left_camera_optical_frame."""
    translation, quat_wxyz, _ = compute_camera_optical_transform_and_rot(head_yaw, head_pitch)
    return translation, quat_wxyz


def compute_head_target_for_point(point_in_base: np.ndarray) -> tuple[float, float]:
    """Compute clamped (head_yaw, head_pitch) in radians to look at a 3D point in base_link."""
    dx = float(point_in_base[0]) - _HEAD_ORIGIN_TUPLE[0]
    dy = float(point_in_base[1]) - _HEAD_ORIGIN_TUPLE[1]
    dz = float(point_in_base[2]) - _HEAD_ORIGIN_TUPLE[2]
    horiz_dist = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    # Positive head_pitch rotates around +y in base_link, pitching the camera downward toward -z.
    pitch = math.atan2(-dz, max(horiz_dist, 1e-4))
    return (
        _clamp(yaw, HEAD_YAW_LIMITS[0], HEAD_YAW_LIMITS[1]),
        _clamp(pitch, HEAD_PITCH_LIMITS[0], HEAD_PITCH_LIMITS[1]),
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

    target_yaw = _clamp(target_yaw, HEAD_YAW_LIMITS[0], HEAD_YAW_LIMITS[1])
    target_pitch = _clamp(target_pitch, HEAD_PITCH_LIMITS[0], HEAD_PITCH_LIMITS[1])

    max_step = max(0.0, max_speed * max(0.0, dt))
    new_yaw = current_yaw + _clamp(target_yaw - current_yaw, -max_step, max_step)
    new_pitch = current_pitch + _clamp(target_pitch - current_pitch, -max_step, max_step)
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
    kick_heading_bias: float = 0.0,
    kick_align_tolerance: float = DEFAULT_KICK_ALIGN_TOLERANCE,
    ball_speed_mps: float = 0.0,
    rng: np.random.Generator | None = None,
) -> tuple[tuple[float, float, float] | None, tuple[float, float, float] | None]:
    """Decide whether to orbit/approach the ball or strike it during an active rl_kick goal.

    Returns ``(approach_cmd_vel, ball_impulse_body)`` where at most one entry is non-None:
    - ``(None, impulse)`` once the ball is within ``contact_radius``, on the kick side of the
      robot, and within ``kick_align_tolerance`` of ``kick_dir_body``.
    - ``(cmd_vel, None)`` while orbiting around or closing onto the ball.
    - ``(None, None)`` if no ball position is available or the ball is beyond ``max_reach``.
    """
    if ball_in_base_xy is None:
        return None, None

    bx, by = float(ball_in_base_xy[0]), float(ball_in_base_xy[1])
    dist = math.hypot(bx, by)
    if dist > max_reach:
        return None, None

    heading_err = wrap_angle(kick_dir_body)
    cos_k = math.cos(kick_dir_body)
    sin_k = math.sin(kick_dir_body)
    # Projection of robot->ball vector onto the kick direction and its left perpendicular.
    along = bx * cos_k + by * sin_k
    perp = -bx * sin_k + by * cos_k

    if dist <= contact_radius and along >= 0.05 and abs(heading_err) <= kick_align_tolerance:
        speed = compute_kick_launch_speed(strength)
        extra_angle_std = 0.0
        if ball_speed_mps > DEFAULT_MOVING_BALL_DEGRADE_THRESHOLD:
            excess = ball_speed_mps - DEFAULT_MOVING_BALL_DEGRADE_THRESHOLD
            speed_scale = max(
                DEFAULT_MOVING_BALL_MIN_SPEED_SCALE,
                1.0 - DEFAULT_MOVING_BALL_SPEED_SLOPE * excess,
            )
            speed *= speed_scale
            extra_angle_std = min(
                DEFAULT_MOVING_BALL_MAX_EXTRA_ANGLE_STD,
                DEFAULT_MOVING_BALL_ANGLE_STD_SLOPE * excess,
            )
        angle = kick_dir_body + kick_heading_bias
        total_angle_std = math.hypot(kick_angle_noise_stddev, extra_angle_std)
        if rng is not None:
            if kick_speed_noise_stddev > 0.0:
                speed = max(0.2, speed + float(rng.normal(scale=kick_speed_noise_stddev)))
            if total_angle_std > 0.0:
                angle += float(rng.normal(scale=total_angle_std))
        return None, (speed * math.cos(angle), speed * math.sin(angle), 0.1)

    # Steer behind the ball along -kick_dir; when on the wrong side of the ball, add a lateral
    # orbit offset so the robot steps around the ball instead of pushing through it.
    setup_x = bx - DEFAULT_KICK_SETUP_OFFSET * cos_k
    setup_y = by - DEFAULT_KICK_SETUP_OFFSET * sin_k
    if along < 0.08 and abs(perp) < 0.30:
        orbit_sign = -1.0 if perp > 0.0 else 1.0
        target_x = setup_x + orbit_sign * DEFAULT_KICK_ORBIT_CLEARANCE * (-sin_k)
        target_y = setup_y + orbit_sign * DEFAULT_KICK_ORBIT_CLEARANCE * cos_k
    elif abs(heading_err) <= kick_align_tolerance and along >= 0.08:
        target_x, target_y = bx, by
    else:
        target_x, target_y = setup_x, setup_y

    vx = 1.8 * target_x
    vy = 1.8 * target_y
    wz = 2.0 * heading_err
    return (
        clamp_cmd_vel(
            vx,
            vy,
            wz,
            max_vel_x=min(max_vel_x, DEFAULT_KICK_APPROACH_MAX_VX),
            min_vel_x=max(min_vel_x, DEFAULT_KICK_APPROACH_MIN_VX),
            max_vel_y=min(max_vel_y, DEFAULT_KICK_APPROACH_MAX_VY),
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
    timeout_ns: int  # <= 0 disables timeout (runs until kick finishes or ball leaves reach)
    impulse_sent: bool = False
    post_kick_end_ns: int = 0
    swing_start_ns: int | None = None
    swing_peak_ball_speed: float = 0.0
    last_ball_seen_ns: int = 0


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
        self.vx_rise_tau = float(self.declare_parameter("vx_rise_tau", DEFAULT_VX_RISE_TAU).value)
        self.vx_stop_tau = float(self.declare_parameter("vx_stop_tau", DEFAULT_VX_STOP_TAU).value)
        self.vy_tau = float(self.declare_parameter("vy_tau", DEFAULT_VY_TAU).value)
        self.wz_tau = float(self.declare_parameter("wz_tau", DEFAULT_WZ_TAU).value)
        self.cmd_vel_timeout = float(self.declare_parameter("cmd_vel_timeout", 0.5).value)

        self.head_max_speed = float(self.declare_parameter("head_max_speed", 3.0).value)
        self.animation_duration = float(self.declare_parameter("animation_duration", 0.8).value)
        self.default_kick_timeout = float(self.declare_parameter("kick_timeout", DEFAULT_KICK_TIMEOUT).value)
        self.kick_contact_radius = float(
            self.declare_parameter("kick_contact_radius", DEFAULT_KICK_CONTACT_RADIUS).value
        )
        self.kick_max_reach = float(self.declare_parameter("kick_max_reach", DEFAULT_KICK_MAX_REACH).value)
        self.kick_swing_duration = float(
            self.declare_parameter("kick_swing_duration", DEFAULT_KICK_SWING_DURATION).value
        )
        self.kick_post_duration = float(self.declare_parameter("kick_post_duration", DEFAULT_KICK_POST_DURATION).value)
        self.kick_speed_noise_stddev = float(
            self.declare_parameter("kick_speed_noise_stddev", DEFAULT_KICK_SPEED_NOISE_STDDEV).value
        )
        self.kick_angle_noise_stddev = float(
            self.declare_parameter("kick_angle_noise_stddev", DEFAULT_KICK_ANGLE_NOISE_STDDEV).value
        )
        self.kick_heading_bias = float(self.declare_parameter("kick_heading_bias", DEFAULT_KICK_HEADING_BIAS).value)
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
        self._prev_ball_odom: tuple[int, float, float] | None = None
        self._ball_vel_odom: tuple[float, float] = (0.0, 0.0)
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
        self._update_ball_velocity(msg)

    def _update_ball_velocity(self, msg: PoseWithCovarianceStamped) -> None:
        """Estimate ground-frame ball velocity from consecutive filtered ball observations."""
        cov_x = float(msg.pose.covariance[0])
        cov_y = float(msg.pose.covariance[7])
        if cov_x > 25.0 or cov_y > 25.0:
            self._prev_ball_odom = None
            self._ball_vel_odom = (0.0, 0.0)
            return
        if self._latest_gt_pose is None or self._spawn_pose is None:
            return
        ball_base = self._ball_in_base()
        if ball_base is None:
            return
        p = self._latest_gt_pose.pose.position
        o = self._latest_gt_pose.pose.orientation
        world_yaw = yaw_from_quaternion(o.w, o.x, o.y, o.z)
        ox, oy, _, oyaw = compute_relative_odom_pose(
            self._spawn_pose[0], self._spawn_pose[1], self._spawn_pose[2], float(p.x), float(p.y), float(p.z), world_yaw
        )
        c, s = math.cos(oyaw), math.sin(oyaw)
        bx_odom = ox + c * float(ball_base[0]) - s * float(ball_base[1])
        by_odom = oy + s * float(ball_base[0]) + c * float(ball_base[1])
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns <= 0:
            stamp_ns = self.get_clock().now().nanoseconds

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
        status, result = await future
        if status == "canceled":
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result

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
        status, result = await future
        if status == "canceled":
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result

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
                anim.future.set_result(("canceled", PlayAnimation.Result(successful=False)))
                self._active_animation = None
            else:
                elapsed = max(0, now_ns - anim.start_time_ns)
                pct = min(100, int(100 * elapsed / max(1, anim.duration_ns)))
                anim.goal_handle.publish_feedback(PlayAnimation.Feedback(percent_done=pct))
                if elapsed >= anim.duration_ns:
                    anim.future.set_result(("succeeded", PlayAnimation.Result(successful=True)))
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

        self._current_cmd_vel = smooth_velocity(
            self._current_cmd_vel,
            desired_vel,
            dt,
            self.vx_rise_tau,
            tau_vx_stop=self.vx_stop_tau,
            tau_vy=self.vy_tau,
            tau_wz=self.wz_tau,
        )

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
                la.future.set_result(("canceled", LookAt.Result(success=False)))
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
                la.future.set_result(("succeeded", LookAt.Result(success=err < 0.15)))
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
            kick.future.set_result(("canceled", Kick.Result(result=Kick.Result.ABORTED)))
            self._active_kick = None
            return (0.0, 0.0, 0.0)

        elapsed_ns = max(0, now_ns - kick.start_time_ns)
        remaining_s = max(0.0, (kick.timeout_ns - elapsed_ns) / 1e9) if kick.timeout_ns > 0 else 0.0
        kick.goal_handle.publish_feedback(Kick.Feedback(time_remaining=remaining_s))

        if kick.impulse_sent:
            if now_ns >= kick.post_kick_end_ns:
                kick.future.set_result(("succeeded", Kick.Result(result=Kick.Result.SUCCESS)))
                self._active_kick = None
            return (0.0, 0.0, 0.0)

        if kick.timeout_ns > 0 and elapsed_ns >= kick.timeout_ns:
            kick.future.set_result(("succeeded", Kick.Result(result=Kick.Result.UNREACHABLE)))
            self._active_kick = None
            return (0.0, 0.0, 0.0)

        odom_yaw = self._current_odom_yaw()
        if kick.kick_dir_odom is not None and odom_yaw is not None:
            kick_dir_body = wrap_angle(kick.kick_dir_odom - odom_yaw)
        else:
            kick_dir_body = kick.kick_dir_body_fallback

        ball_xy = (float(ball_base[0]), float(ball_base[1])) if ball_base is not None else None
        if ball_xy is not None:
            kick.last_ball_seen_ns = now_ns
            if math.hypot(ball_xy[0], ball_xy[1]) > self.kick_max_reach:
                kick.future.set_result(("succeeded", Kick.Result(result=Kick.Result.ABORTED)))
                self._active_kick = None
                return (0.0, 0.0, 0.0)
        elif (now_ns - kick.last_ball_seen_ns) >= round(DEFAULT_KICK_BALL_LOST_TIMEOUT * 1e9):
            kick.future.set_result(("succeeded", Kick.Result(result=Kick.Result.ABORTED)))
            self._active_kick = None
            return (0.0, 0.0, 0.0)

        ball_speed = math.hypot(self._ball_vel_odom[0], self._ball_vel_odom[1])
        effective_ball_speed = (
            max(ball_speed, kick.swing_peak_ball_speed) if kick.swing_start_ns is not None else ball_speed
        )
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
            kick_heading_bias=self.kick_heading_bias,
            ball_speed_mps=effective_ball_speed,
            rng=self._rng,
        )
        if impulse is not None:
            if kick.swing_start_ns is None:
                kick.swing_start_ns = now_ns
                kick.swing_peak_ball_speed = ball_speed
            else:
                kick.swing_peak_ball_speed = max(kick.swing_peak_ball_speed, ball_speed)
            if (now_ns - kick.swing_start_ns) >= round(max(0.0, self.kick_swing_duration) * 1e9):
                self.sim_kick_pub.publish(Vector3(x=impulse[0], y=impulse[1], z=impulse[2]))
                kick.impulse_sent = True
                kick.post_kick_end_ns = now_ns + round(self.kick_post_duration * 1e9)
            return (0.0, 0.0, 0.0)
        if ball_xy is None or math.hypot(ball_xy[0], ball_xy[1]) > DEFAULT_KICK_SWING_ESCAPE_RADIUS:
            kick.swing_start_ns = None
            kick.swing_peak_ball_speed = 0.0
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
