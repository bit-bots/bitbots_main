import math
from dataclasses import dataclass

import numpy as np
from rclpy.task import Future
from transforms3d.euler import euler2quat, quat2euler
from transforms3d.quaternions import mat2quat, qmult

from bitbots_msgs.msg import HeadMode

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
