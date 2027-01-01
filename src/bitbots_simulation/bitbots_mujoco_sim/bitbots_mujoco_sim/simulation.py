import math
import queue
import re
import signal
import threading
import time
from collections.abc import Callable
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from game_controller import Command, PlayerPose, Side
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist, Vector3
from mujoco import viewer
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import Float32
from std_srvs.srv import Empty, Trigger
from transforms3d.euler import euler2quat, quat2euler
from transforms3d.quaternions import qmult

from bitbots_msgs.msg import JointCommand
from bitbots_msgs.srv import MoveBall, SimulatorPush
from bitbots_mujoco_sim.autoref import Autoref, AutorefConfig, GameStateSnapshot, PlayerPenaltyStatus
from bitbots_mujoco_sim.autoref_broadcaster import (
    DEFAULT_BROADCAST_HOST,
    DEFAULT_BROADCAST_PORT,
    DEFAULT_RETURN_PORT,
    GameControllerBroadcaster,
    GameControllerReturnReceiver,
)
from bitbots_mujoco_sim.autoref_gui import AutorefGui, format_hud_text
from bitbots_mujoco_sim.autoref_penalties import (
    BodyPart,
    PenaltyDetectorManager,
    RobotPhysicalState,
    SimAutorefFeatures,
    StepContacts,
    canonical_player_pair,
    classify_body_part,
)
from bitbots_mujoco_sim.camera import CAMERA_HEIGHT, CAMERA_WIDTH
from bitbots_mujoco_sim.game_setup import (
    GOAL_FRAME_PREFIX,
    RobotMetadata,
    compute_robot_metadata,
    load_field_dimensions,
)
from bitbots_mujoco_sim.motion_faker import DEFAULT_BASE_HEIGHT, HEAD_PITCH_LIMITS, HEAD_YAW_LIMITS
from bitbots_mujoco_sim.robot import Robot
from bitbots_mujoco_sim.segmentation_vision import SegmentationVision
from bitbots_mujoco_sim.sim_fakers import (
    RobotFakerAdapter,
    SimFakerManager,
    build_fakers_config_from_node,
    declare_faker_parameters,
)
from bitbots_mujoco_sim.world import (
    KINEMATIC_CAPSULE_MODEL,
    PIPLUS_MODEL,
    PIPLUS_XML,
    ROBOT_MODEL_XMLS,
    generate_world_xml,
    parse_num_robots,
)

# Converts MuJoCo camera frame (+x right, +y up, -z forward) to ROS optical frame (+x right, +y down, +z forward).
_MUJOCO_CAM_TO_ROS_OPTICAL = np.diag([1.0, -1.0, -1.0])

BALL_BODY_NAME = "ball"
BALL_JOINT_NAME = "ball-root"
BALL_GEOM_NAME = "ball"

# Target publishing / update periods (seconds) for physics-step event scheduling.
AUTOREF_TARGET_PERIOD = 0.02
CLOCK_TARGET_PERIOD = 0.01
CAMERA_TARGET_PERIOD = 0.06
# Default autoref step divisor for the standard physics timestep.
AUTOREF_STEP_FREQUENCY = 4
# Maximum instantaneous real-time multiplier allowed when catching up after a slow frame,
# preventing physics hyper-bursts that starve asynchronous ROS controllers while still
# allowing fast non-camera steps to absorb staggered camera steps smoothly.
MAX_STEP_BURST_FACTOR = 2.0


class StepPacer:
    """Rate-limits consecutive simulation steps to prevent catch-up bursts after slow frames."""

    def __init__(
        self,
        timestep: float,
        max_burst_factor: float = MAX_STEP_BURST_FACTOR,
        *,
        clock: Callable[[], float] = time.perf_counter,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        if timestep <= 0.0:
            raise ValueError(f"timestep must be positive, got {timestep}")
        if max_burst_factor <= 0.0:
            raise ValueError(f"max_burst_factor must be positive, got {max_burst_factor}")
        self._timestep = timestep
        self._max_burst_factor = max_burst_factor
        self._clock = clock
        self._sleep = sleep
        self._last_step_start: float | None = None

    def wait_if_needed(self, target_speed: float = 1.0) -> float:
        """Sleep if needed so consecutive steps do not exceed target_speed * max_burst_factor.

        Returns the wall-clock duration slept in seconds.
        """
        now = self._clock()
        slept = 0.0
        if target_speed > 0.0 and self._last_step_start is not None:
            min_interval = self._timestep / (target_speed * self._max_burst_factor)
            remaining = (self._last_step_start + min_interval) - now
            if remaining > 0.0:
                self._sleep(remaining)
                slept = remaining
                now = self._clock()
        self._last_step_start = now
        return slept


# Kinematic simulation defaults (50 Hz physics step aligned with 16.67 Hz camera / ground truth).
KINEMATIC_TIMESTEP = 0.02
KINEMATIC_BALL_SOLREF = (0.04, 1.0)
KINEMATIC_ROBOT_RADIUS = 0.15
KINEMATIC_KICK_REACH = 0.55
KINEMATIC_GAIT_CADENCE_HZ = 2.0


def compute_kinematic_foot_slides(
    gait_phase: float,
    cmd_vx: float,
    cmd_vy: float,
    *,
    walking: bool,
) -> tuple[tuple[float, float, float, float], tuple[float, float, float, float]]:
    """Compute (qpos, qvel) for kinematic_capsule's 4 foot slide joints (lx, ly, rx, ry)."""
    if not walking:
        return (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)
    omega = math.tau * KINEMATIC_GAIT_CADENCE_HZ
    ax = max(-0.08, min(0.12, 0.10 * (cmd_vx / 0.6)))
    if abs(ax) < 0.03:
        ax = 0.03 if cmd_vx >= 0.0 else -0.03
    ay = max(-0.07, min(0.07, 0.07 * (cmd_vy / 0.5)))

    s_l = math.sin(gait_phase)
    c_l = math.cos(gait_phase)
    # Right foot is pi out of phase -> sin(ph+pi) = -s_l, cos(ph+pi) = -c_l
    qpos = (ax * s_l, ay * s_l, -ax * s_l, -ay * s_l)
    qvel = (ax * omega * c_l, ay * omega * c_l, -ax * omega * c_l, -ay * omega * c_l)
    return qpos, qvel


def compute_kinematic_piplus_legs(
    gait_phase: float,
    cmd_vx: float,
    cmd_vy: float,
    *,
    walking: bool,
) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Compute (qpos, qvel) for pi_plus's 10 kinematic leg joints.

    Joint order matches Robot.kin_leg_qpos:
      (l_hip_pitch, l_calf, l_ankle_pitch, l_hip_roll, l_ankle_roll,
       r_hip_pitch, r_calf, r_ankle_pitch, r_hip_roll, r_ankle_roll)
    """
    if not walking:
        zeros = (0.0,) * 10
        return zeros, zeros

    omega = math.tau * KINEMATIC_GAIT_CADENCE_HZ
    ax = max(-0.08, min(0.12, 0.10 * (cmd_vx / 0.6)))
    if abs(ax) < 0.03:
        ax = 0.03 if cmd_vx >= 0.0 else -0.03
    ay = max(-0.07, min(0.07, 0.07 * (cmd_vy / 0.5)))

    # 1 rad hip pitch shifts the foot ~0.28 m in x; 1 rad hip roll shifts ~0.28 m in y.
    hip_amp = ax / 0.28
    roll_amp = ay / 0.28
    base_knee = 0.15
    swing_knee_half = 0.38  # knee flexes smoothly between 0.15 and 0.91 rad (~3.2 cm foot lift on forward swing)

    # Left leg (phase = gait_phase, axes: hip_pitch=+y, calf=-y, ankle_pitch=+y)
    s_l = math.sin(gait_phase)
    c_l = math.cos(gait_phase)
    l_knee = base_knee + swing_knee_half * (1.0 + c_l)
    l_knee_dot = -swing_knee_half * omega * s_l
    l_hip_fwd = hip_amp * s_l + 0.40 * l_knee - 0.15
    l_hip_fwd_dot = hip_amp * omega * c_l + 0.40 * l_knee_dot
    l_hip_pitch = -l_hip_fwd
    l_hip_pitch_dot = -l_hip_fwd_dot
    l_calf = -l_knee
    l_calf_dot = -l_knee_dot
    l_ank_raw = -(l_knee - l_hip_fwd)
    l_ankle_pitch = max(-0.80, min(0.80, l_ank_raw))
    l_ankle_pitch_dot = -(l_knee_dot - l_hip_fwd_dot) if -0.80 < l_ank_raw < 0.80 else 0.0
    # Clamp hip_roll to safe joint range (l_hip_roll range is [-0.15, 3.1])
    l_roll_raw = roll_amp * s_l
    l_hip_roll = max(-0.12, min(0.35, l_roll_raw))
    l_hip_roll_dot = roll_amp * omega * c_l if -0.12 < l_roll_raw < 0.35 else 0.0
    l_ankle_roll = -l_hip_roll
    l_ankle_roll_dot = -l_hip_roll_dot

    # Right leg (phase = gait_phase + pi, axes: hip_pitch=-y, calf=+y, ankle_pitch=-y)
    s_r = -s_l
    c_r = -c_l
    r_knee = base_knee + swing_knee_half * (1.0 + c_r)
    r_knee_dot = -swing_knee_half * omega * s_r
    r_hip_fwd = hip_amp * s_r + 0.40 * r_knee - 0.15
    r_hip_fwd_dot = hip_amp * omega * c_r + 0.40 * r_knee_dot
    r_hip_pitch = r_hip_fwd
    r_hip_pitch_dot = r_hip_fwd_dot
    r_calf = r_knee
    r_calf_dot = r_knee_dot
    r_ank_raw = r_knee - r_hip_fwd
    r_ankle_pitch = max(-0.80, min(0.80, r_ank_raw))
    r_ankle_pitch_dot = (r_knee_dot - r_hip_fwd_dot) if -0.80 < r_ank_raw < 0.80 else 0.0
    # r_hip_roll range is [-3.1, 0.15]
    r_roll_raw = roll_amp * s_r
    r_hip_roll = max(-0.35, min(0.12, r_roll_raw))
    r_hip_roll_dot = roll_amp * omega * c_r if -0.35 < r_roll_raw < 0.12 else 0.0
    r_ankle_roll = -r_hip_roll
    r_ankle_roll_dot = -r_hip_roll_dot

    qpos = (
        l_hip_pitch,
        l_calf,
        l_ankle_pitch,
        l_hip_roll,
        l_ankle_roll,
        r_hip_pitch,
        r_calf,
        r_ankle_pitch,
        r_hip_roll,
        r_ankle_roll,
    )
    qvel = (
        l_hip_pitch_dot,
        l_calf_dot,
        l_ankle_pitch_dot,
        l_hip_roll_dot,
        l_ankle_roll_dot,
        r_hip_pitch_dot,
        r_calf_dot,
        r_ankle_pitch_dot,
        r_hip_roll_dot,
        r_ankle_roll_dot,
    )
    return qpos, qvel


# Vertical distance (meters) of web viewer plane images from their plane, to avoid z-fighting
# with the geometry that mjviser draws at the plane's height.
PLANE_OVERLAY_Z_OFFSET = 0.01


class Simulation(Node):
    """Manages the MuJoCo simulation state and its components."""

    def __init__(self):
        super().__init__("sim_interface", enable_logger_service=True)
        self.declare_parameter("world_file", "")
        self.declare_parameter("use_namespace", True)
        self.declare_parameter("web", False)
        self.declare_parameter("headless", False)
        self.declare_parameter("real_time_factor", 1.0)
        self.declare_parameter("fieldname", "hsl_kid")
        self.declare_parameter("num_robots", "1")
        self.declare_parameter("autoref", True)
        self.declare_parameter("autoref_competition", "small_advanced")
        self.declare_parameter("autoref_auto_start", True)
        self.declare_parameter("autoref_auto_start_delay", 0.0)
        self.declare_parameter("autoref_auto_switch_half", False)
        self.declare_parameter("autoref_wait_for_robots", True)
        self.declare_parameter("autoref_broadcast_host", DEFAULT_BROADCAST_HOST)
        self.declare_parameter("autoref_broadcast_port", DEFAULT_BROADCAST_PORT)
        self.declare_parameter("autoref_return_port", DEFAULT_RETURN_PORT)
        self.declare_parameter("robot_radius", 0.2)

        # These default value are oriented on some real world data in standstill.
        # They are a bit worse than what was observed there.
        # No systematic bias could be observed, so they are kept at zero as of now.
        self.declare_parameter("imu_accelerometer_gaussian_stddev", 0.05)
        self.declare_parameter("imu_gyro_gaussian_stddev", 0.005)

        self.declare_parameter("imu_accelerometer_bias_stddev", 0.0)
        self.declare_parameter("imu_gyro_bias_stddev", 0.0)

        # The orientation noise IRL seems to be extremely close to 0 in standstill.
        # Further measurements may reveal some larger deviations, but for now we just use 0.
        self.declare_parameter("orientation_gaussian_stddev", 0.0)
        self.declare_parameter("orientation_bias_stddev", 0.0)

        self.declare_parameter("imu_frame", "imu_frame")
        self.declare_parameter("camera_optical_frame", "zed_left_camera_optical_frame")
        self.declare_parameter("camera_active", True)
        self.declare_parameter("segmentation_vision", False)
        self.declare_parameter("segmentation_scale", 0.5)
        self.declare_parameter("kinematic_motion", False)
        self.declare_parameter("kinematic_robot_model", "capsule")
        self.declare_parameter("robot_type", PIPLUS_MODEL)
        declare_faker_parameters(self)

        self.package_path = get_package_share_directory("bitbots_mujoco_sim")
        self.fake_motion_active: bool = self.get_parameter("fake_motion").get_parameter_value().bool_value
        self.kinematic_motion: bool = (
            self.get_parameter("kinematic_motion").get_parameter_value().bool_value or self.fake_motion_active
        )
        self.kinematic_robot_model: str = self.get_parameter("kinematic_robot_model").get_parameter_value().string_value
        self.robot_type: str = self.get_parameter("robot_type").get_parameter_value().string_value
        self.field_name: str = self.get_parameter("fieldname").get_parameter_value().string_value
        self.teams: tuple[int, int] = parse_num_robots(
            self.get_parameter("num_robots").get_parameter_value().string_value
        )
        world_file = self.get_parameter("world_file").get_parameter_value().string_value
        if not world_file:
            world_file = self._generate_default_world()

        self.use_namespace: bool = self.get_parameter("use_namespace").get_parameter_value().bool_value
        self.camera_active: bool = self.get_parameter("camera_active").get_parameter_value().bool_value
        self.segmentation_vision_active: bool = (
            self.get_parameter("segmentation_vision").get_parameter_value().bool_value
        )
        self.segmentation_scale: float = self.get_parameter("segmentation_scale").get_parameter_value().double_value
        self.imu_accelerometer_gaussian_stddev = (
            self.get_parameter("imu_accelerometer_gaussian_stddev").get_parameter_value().double_value
        )
        self.imu_accelerometer_bias_stddev = (
            self.get_parameter("imu_accelerometer_bias_stddev").get_parameter_value().double_value
        )
        self.imu_gyro_gaussian_stddev = (
            self.get_parameter("imu_gyro_gaussian_stddev").get_parameter_value().double_value
        )
        self.imu_gyro_bias_stddev = self.get_parameter("imu_gyro_bias_stddev").get_parameter_value().double_value
        self.orientation_gaussian_stddev = (
            self.get_parameter("orientation_gaussian_stddev").get_parameter_value().double_value
        )
        self.orientation_bias_stddev = self.get_parameter("orientation_bias_stddev").get_parameter_value().double_value
        self._rng = np.random.default_rng()

        self.imu_frame_id = self.get_parameter("imu_frame").get_parameter_value().string_value
        self.camera_optical_frame_id = self.get_parameter("camera_optical_frame").get_parameter_value().string_value
        self.model: mujoco.MjModel = mujoco.MjModel.from_xml_path(world_file)
        if self.kinematic_motion:
            self.model.opt.timestep = KINEMATIC_TIMESTEP
            ball_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, BALL_GEOM_NAME)
            if ball_geom_id >= 0:
                self.model.geom_solref[ball_geom_id] = KINEMATIC_BALL_SOLREF
                # Bit 0 collides with floor/goals; bit 1 collides with kinematic robot feet (contype=0, conaffinity=2).
                self.model.geom_contype[ball_geom_id] = 3
                self.model.geom_conaffinity[ball_geom_id] = 1
        self._apply_jersey_overrides()
        self.data: mujoco.MjData = mujoco.MjData(self.model)
        self.field_dimensions = load_field_dimensions(self.field_name, self.model)
        robot_indices = self._find_robot_indices()
        robot_metadata = compute_robot_metadata(
            self.teams,
            self.field_dimensions.length,
            self.field_dimensions.width,
        )
        if len(robot_indices) != len(robot_metadata):
            raise ValueError(
                f"World XML contains {len(robot_indices)} robot(s), "
                f"but num_robots={self.teams} expects {len(robot_metadata)}"
            )
        # Share a single EGL/OpenGL renderer across all robots to avoid context switching and duplicate VRAM.
        # Skip instantiating the renderer altogether when offscreen camera rendering is disabled.
        self.camera_renderer: mujoco.Renderer | None = (
            mujoco.Renderer(self.model, height=CAMERA_HEIGHT, width=CAMERA_WIDTH)
            if self.camera_active and robot_indices
            else None
        )
        self.robots: list[RobotSimulation] = [
            RobotSimulation(
                self,
                Robot(
                    self.model,
                    self.data,
                    idx,
                    noise_config={
                        "gyro_gaussian_stddev": self.imu_gyro_gaussian_stddev,
                        "gyro_bias_stddev": self.imu_gyro_bias_stddev,
                        "accelerometer_gaussian_stddev": self.imu_accelerometer_gaussian_stddev,
                        "accelerometer_bias_stddev": self.imu_accelerometer_bias_stddev,
                        "orientation_gaussian_stddev": self.orientation_gaussian_stddev,
                        "orientation_bias_stddev": self.orientation_bias_stddev,
                    },
                    rng=self._rng,
                    metadata=meta,
                    camera_renderer=self.camera_renderer,
                    create_camera_renderer=self.camera_active,
                    kinematic=self.kinematic_motion,
                ),
            )
            for idx, meta in zip(robot_indices, robot_metadata, strict=True)
        ]

        if self.kinematic_motion:
            self._init_kinematic_poses()
        else:
            self._apply_home_keyframe()

        # Determine pitch bounds from the pitch plane geom for kinematic boundary clamping.
        pitch_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "pitch")
        if pitch_geom_id >= 0:
            self._pitch_half_x = float(self.model.geom_size[pitch_geom_id, 0]) - KINEMATIC_ROBOT_RADIUS
            self._pitch_half_y = float(self.model.geom_size[pitch_geom_id, 1]) - KINEMATIC_ROBOT_RADIUS
        else:
            self._pitch_half_x = 5.5
            self._pitch_half_y = 4.0

        self.segmentation_vision: SegmentationVision | None = (
            SegmentationVision(
                self,
                self.model,
                self.data,
                robot_namespaces={robot_sim.robot.index: robot_sim.namespace for robot_sim in self.robots},
                use_namespace=self.use_namespace,
                camera_optical_frame_id=self.camera_optical_frame_id,
                render_scale=self.segmentation_scale,
            )
            if self.segmentation_vision_active and self.robots
            else None
        )

        fakers_config = build_fakers_config_from_node(
            self,
            field_name=self.field_name,
            use_namespace=self.use_namespace,
            camera_optical_frame=self.camera_optical_frame_id,
            imu_frame=self.imu_frame_id,
        )
        self.fakers: SimFakerManager | None = None
        if fakers_config.any_enabled and self.robots:
            adapters = [
                RobotFakerAdapter(
                    index=robot_sim.robot.index,
                    namespace=robot_sim.namespace,
                    camera_info=robot_sim._cam_info_msg,
                    set_cmd_vel=robot_sim.set_kinematic_cmd_vel,
                    set_head_angles=robot_sim.set_kinematic_head,
                    apply_kick_impulse=robot_sim.set_pending_kick,
                    get_camera_optical_from_base=robot_sim.get_camera_optical_from_base,
                )
                for robot_sim in self.robots
            ]
            self.fakers = SimFakerManager(self, adapters, fakers_config, rng=self._rng)

        self.time = 0.0
        self.time_message = Time(seconds=0, nanoseconds=0).to_msg()
        self._clock_msg = Clock()
        self._clock_msg.clock = self.time_message
        self.timestep = self.model.opt.timestep
        self._timestep_ns = round(self.timestep * 1e9)
        self.step_number = 0
        self.paused = False
        self._target_rtf: float = self.get_parameter("real_time_factor").get_parameter_value().double_value
        self.real_time_factor = (self._target_rtf if self._target_rtf > 0.0 else 1.0) / 0.94
        self.measured_rtf = 1.0
        self.clock_publisher = self.create_publisher(Clock, "clock", 1)
        self.ground_truth_ball_publisher = self.create_publisher(PoseStamped, "ground_truth/ball", 1)
        self.ground_truth_robots_publisher = self.create_publisher(PoseArray, "ground_truth/robots", 1)
        self.whistle_publisher = self.create_publisher(TimeMsg, "whistle_detected", 1)
        self.create_subscription(Float32, "real_time_factor", self.real_time_factor_callback, 1)

        # The ball is a free-floating body shared by all robots, so its reset lives on the
        # simulation node rather than per-robot. Use a global topic so the teleop keyboard
        # script reaches it regardless of any node namespace.
        self.ball_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, BALL_BODY_NAME)
        self.ball_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, BALL_JOINT_NAME)
        self._ball_qpos_adr = int(self.model.jnt_qposadr[self.ball_joint_id]) if self.ball_joint_id >= 0 else -1
        self._ball_qvel_adr = int(self.model.jnt_dofadr[self.ball_joint_id]) if self.ball_joint_id >= 0 else -1
        self.create_service(Empty, "/reset_ball", self.reset_ball_callback)
        self.create_service(MoveBall, "/move_ball", self.move_ball_callback)

        self.robot_radius: float = self.get_parameter("robot_radius").get_parameter_value().double_value
        self._autoref_auto_start: bool = self.get_parameter("autoref_auto_start").get_parameter_value().bool_value
        self._autoref_auto_start_delay: float = (
            self.get_parameter("autoref_auto_start_delay").get_parameter_value().double_value
        )
        if self._autoref_auto_start_delay < 0.0:
            raise ValueError(f"autoref_auto_start_delay must be non-negative, got {self._autoref_auto_start_delay}")
        self._autoref_auto_switch_half: bool = (
            self.get_parameter("autoref_auto_switch_half").get_parameter_value().bool_value
        )
        self._autoref_wait_for_robots: bool = (
            self.get_parameter("autoref_wait_for_robots").get_parameter_value().bool_value
        )
        self._pending_auto_kickoff_at: float | None = None
        self._robots_by_player: dict[tuple[Side, int], RobotSimulation] = {
            (robot_sim.metadata.side, robot_sim.metadata.bot_id): robot_sim
            for robot_sim in self.robots
            if robot_sim.metadata is not None
        }
        self._present_players: set[tuple[Side, int]] = set(self._robots_by_player.keys())
        self._responded_players: set[tuple[Side, int]] = set()
        self._ball_geom_ids: frozenset[int] = self._build_ball_geom_ids()
        self._goal_geom_ids: frozenset[int] = self._build_goal_geom_ids()
        self._geom_to_player: dict[int, tuple[Side, int]] = self._build_geom_to_player_map()
        self._geom_to_body_part: dict[int, BodyPart] = self._build_geom_to_body_part_map()
        self._pending_ball_contacts: list[tuple[Side, int]] = []
        self._pending_ball_arm_contacts: dict[tuple[Side, int], tuple[float, float, float]] = {}
        self._pending_ball_leg_contacts: set[tuple[Side, int]] = set()
        self._pending_goal_contacts: set[tuple[Side, int]] = set()
        self._pending_opponent_contacts: dict[tuple[tuple[Side, int], tuple[Side, int]], float] = {}
        self._contact_force_buf = np.zeros(6, dtype=float)
        self.autoref: Autoref | None = None
        self.penalty_detectors: PenaltyDetectorManager | None = None
        self.autoref_broadcaster: GameControllerBroadcaster | None = None
        self.autoref_return_receiver: GameControllerReturnReceiver | None = None
        self._autoref_action_queue: queue.Queue[Callable[[Autoref], None]] = queue.Queue()
        self._last_autoref_packet: bytes | None = None
        self._last_autoref_snapshot: GameStateSnapshot | None = None
        if self.get_parameter("autoref").get_parameter_value().bool_value:
            if self.ball_joint_id < 0 or not self._ball_geom_ids:
                raise ValueError(f"Autoref requires a '{BALL_JOINT_NAME}' joint with collision geoms in the world")
            competition = self.get_parameter("autoref_competition").get_parameter_value().string_value
            self.autoref = Autoref(
                self.field_dimensions,
                robot_metadata=robot_metadata,
                config=AutorefConfig(competition=competition),
            )
            self.penalty_detectors = PenaltyDetectorManager(self.field_dimensions, logger=self.get_logger())
            broadcast_host = self.get_parameter("autoref_broadcast_host").get_parameter_value().string_value
            broadcast_port = self.get_parameter("autoref_broadcast_port").get_parameter_value().integer_value
            self.autoref_broadcaster = GameControllerBroadcaster(host=broadcast_host, port=broadcast_port)
            if self._autoref_wait_for_robots:
                return_port = self.get_parameter("autoref_return_port").get_parameter_value().integer_value
                self.autoref_return_receiver = GameControllerReturnReceiver(port=return_port)
            self._register_autoref_services()
            self._update_autoref_snapshot()
        self.early_events = []
        self._autoref_step_frequency = max(1, round(AUTOREF_TARGET_PERIOD / self.timestep))
        if self.kinematic_motion:
            self.penalty_detectors = None
            self.early_events.append({"frequency": 1, "handler": self._step_kinematic_motion})
            clock_step_freq = 1
            camera_step_freq = max(1, round(CAMERA_TARGET_PERIOD / self.timestep))
            self._camera_step_frequency = camera_step_freq
            self._camera_slot_stride = clock_step_freq
            self._camera_schedule = self._build_camera_schedule(camera_step_freq // clock_step_freq)
            self.events = [
                # Keep /clock at the kinematic step rate; stagger cameras across clock-aligned slots.
                {"frequency": clock_step_freq, "handler": self.publish_clock_event},
                {"frequency": self._camera_slot_stride, "handler": self._publish_cameras},
                {"frequency": camera_step_freq, "handler": self._publish_ground_truth},
            ]
        else:
            clock_step_freq = max(1, round(CLOCK_TARGET_PERIOD / self.timestep))
            camera_step_freq = max(
                clock_step_freq,
                round(CAMERA_TARGET_PERIOD / (self.timestep * clock_step_freq)) * clock_step_freq,
            )
            self._camera_step_frequency = camera_step_freq
            self._camera_slot_stride = clock_step_freq
            self._camera_schedule = self._build_camera_schedule(camera_step_freq // clock_step_freq)
            self.events = [
                # Publish /clock, sensors, staggered cameras, and ground truth on aligned step
                # multiples so every message stamp matches a /clock tick and per-step camera load
                # is spread evenly across the camera period.
                {"frequency": clock_step_freq, "handler": self.publish_clock_event},
                {"frequency": clock_step_freq, "handler": self._publish_robot_states},
                {"frequency": self._camera_slot_stride, "handler": self._publish_cameras},
                {"frequency": camera_step_freq, "handler": self._publish_ground_truth},
            ]
        if self.autoref is not None:
            self.early_events.append({"frequency": 1, "handler": self._drain_autoref_actions})
            self.events.append({"frequency": 1, "handler": self._collect_step_contacts})
            self.events.append({"frequency": self._autoref_step_frequency, "handler": self.step_autoref_event})
        if self.fakers is not None and self.fakers.motion_fakers:
            self.events.append({"frequency": 1, "handler": self._step_in_process_motion_fakers})

    def _apply_jersey_overrides(self) -> None:
        """Replace default robot materials with dynamically generated jersey overrides if present."""
        for geom_id in range(self.model.ngeom):
            cur_mat_id = self.model.geom_matid[geom_id]
            if cur_mat_id >= 0:
                cur_mat_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_MATERIAL, cur_mat_id)
                override_mat_name = f"{cur_mat_name}_override"
                override_mat_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_MATERIAL, override_mat_name)
                if override_mat_id != -1:
                    self.model.geom_matid[geom_id] = override_mat_id

    def _apply_home_keyframe(self) -> None:
        """Apply the 'home' keyframe joint values to all robots, leaving freejoints untouched.

        Since attached sub-model keyframes are not merged into the compiled world model, we load
        the active robot model XML separately to read its home keyframe.
        """
        robot_xml = ROBOT_MODEL_XMLS.get(self.robot_type, PIPLUS_XML)
        robot_model_path = str(Path(self.package_path) / "xml" / robot_xml)
        robot_model = mujoco.MjModel.from_xml_path(robot_model_path)
        key_id = mujoco.mj_name2id(robot_model, mujoco.mjtObj.mjOBJ_KEY, "home")
        if key_id < 0:
            return

        # Build a map from bare joint name → keyframe qpos value using the standalone robot model
        home_qpos: dict[str, float] = {}
        home_z: float | None = None
        for i in range(robot_model.njnt):
            jnt = robot_model.joint(i)
            if jnt.type == mujoco.mjtJoint.mjJNT_FREE:
                # qpos layout for freejoint: [x, y, z, qw, qx, qy, qz] — grab z (offset 2)
                home_z = float(robot_model.key_qpos[key_id, jnt.qposadr[0] + 2])
                continue
            home_qpos[jnt.name] = robot_model.key_qpos[key_id, jnt.qposadr[0]]

        for robot_sim in self.robots:
            # Set z spawn height from keyframe while preserving x/y placement and orientation
            if home_z is not None:
                freejoint_name = f"robot_{robot_sim.robot.index}_floating_base_joint"
                freejoint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, freejoint_name)
                if freejoint_id >= 0:
                    self.data.qpos[self.model.joint(freejoint_id).qposadr[0] + 2] = home_z

            for joint in robot_sim.robot.joints:
                # joint.ros_name is the bare name (e.g. "r_hip_pitch_joint") matching the robot model
                value = home_qpos.get(joint.ros_name)
                if value is None:
                    continue
                self.data.qpos[joint.joint_instance.qposadr[0]] = value
                # For position actuators ctrl is the target position — same as the initial qpos
                self.data.ctrl[joint.actuator_instance.id] = value
        mujoco.mj_forward(self.model, self.data)

    def _generate_default_world(self) -> str:
        if self.kinematic_motion:
            if self.kinematic_robot_model == "capsule":
                robot_type = KINEMATIC_CAPSULE_MODEL
            elif self.kinematic_robot_model in ROBOT_MODEL_XMLS:
                robot_type = self.kinematic_robot_model
            else:
                robot_type = self.robot_type
        else:
            robot_type = self.robot_type
        return str(generate_world_xml(self.teams, self.package_path, robot_type, field_name=self.field_name))

    def _init_kinematic_poses(self) -> None:
        """Initialize kinematic pose tracking from each robot's spawned MuJoCo freejoint pose."""
        mujoco.mj_forward(self.model, self.data)
        for robot_sim in self.robots:
            adr = robot_sim.robot.freejoint_qpos_adr
            if adr < 0:
                continue
            q = self.data.qpos[adr + 3 : adr + 7]
            yaw = float(quat2euler([q[0], q[1], q[2], q[3]], axes="sxyz")[2])
            robot_sim.kin_x = float(self.data.qpos[adr])
            robot_sim.kin_y = float(self.data.qpos[adr + 1])
            robot_sim.kin_z = DEFAULT_BASE_HEIGHT
            robot_sim.kin_yaw = yaw
            self._write_kinematic_robot_state(robot_sim, vx_world=0.0, vy_world=0.0, wz=0.0)
        mujoco.mj_forward(self.model, self.data)

    def _write_kinematic_robot_state(
        self,
        robot_sim: "RobotSimulation",
        *,
        vx_world: float,
        vy_world: float,
        wz: float,
        include_gait_vel: bool = True,
    ) -> None:
        rob = robot_sim.robot
        if rob.freejoint_qpos_adr >= 0:
            adr = rob.freejoint_qpos_adr
            self.data.qpos[adr] = robot_sim.kin_x
            self.data.qpos[adr + 1] = robot_sim.kin_y
            self.data.qpos[adr + 2] = robot_sim.kin_z
            quat = euler2quat(0.0, 0.0, robot_sim.kin_yaw, axes="sxyz")
            self.data.qpos[adr + 3 : adr + 7] = quat
        if rob.freejoint_dof_adr >= 0:
            dadr = rob.freejoint_dof_adr
            self.data.qvel[dadr] = vx_world
            self.data.qvel[dadr + 1] = vy_world
            self.data.qvel[dadr + 2] = 0.0
            self.data.qvel[dadr + 3] = 0.0
            self.data.qvel[dadr + 4] = 0.0
            self.data.qvel[dadr + 5] = wz
        if rob.head_yaw_qpos_adr >= 0:
            self.data.qpos[rob.head_yaw_qpos_adr] = robot_sim.kin_head_yaw
            self.data.qvel[rob.head_yaw_dof_adr] = 0.0
        if rob.head_pitch_qpos_adr >= 0:
            self.data.qpos[rob.head_pitch_qpos_adr] = robot_sim.kin_head_pitch
            self.data.qvel[rob.head_pitch_dof_adr] = 0.0
        if len(rob.kin_foot_slide_qpos) > 0:
            vx, vy, _ = robot_sim.kin_cmd_vel
            qpos, qvel = compute_kinematic_foot_slides(robot_sim.kin_gait_phase, vx, vy, walking=robot_sim.kin_walking)
            self.data.qpos[rob.kin_foot_slide_qpos] = qpos
            self.data.qvel[rob.kin_foot_slide_dof] = qvel if include_gait_vel else 0.0
        if len(rob.kin_leg_qpos) > 0:
            vx, vy, _ = robot_sim.kin_cmd_vel
            qpos, qvel = compute_kinematic_piplus_legs(robot_sim.kin_gait_phase, vx, vy, walking=robot_sim.kin_walking)
            self.data.qpos[rob.kin_leg_qpos] = qpos
            self.data.qvel[rob.kin_leg_dof] = qvel if include_gait_vel else 0.0
        if len(rob.pinned_qpos_indices) > 0:
            self.data.qpos[rob.pinned_qpos_indices] = 0.0
            self.data.qvel[rob.pinned_dof_indices] = 0.0

    def _step_kinematic_motion(self) -> None:
        """Integrate planar robot poses, advance leg gait, resolve overlaps, and apply kicks."""
        dt = self.timestep
        omega = math.tau * KINEMATIC_GAIT_CADENCE_HZ
        world_vels: list[tuple[float, float, float]] = []

        for robot_sim in self.robots:
            # Respect interactive web-viewer drag targets if active
            adr = robot_sim.robot.freejoint_qpos_adr
            if hasattr(self, "_drag_targets") and adr in self._drag_targets:
                robot_sim.kin_x = float(self._drag_targets[adr][0])
                robot_sim.kin_y = float(self._drag_targets[adr][1])
                robot_sim.kin_walking = False
                world_vels.append((0.0, 0.0, 0.0))
                continue

            vx, vy, wz = robot_sim.kin_cmd_vel
            move_mag = math.hypot(vx, vy) + 0.2 * abs(wz)
            robot_sim.kin_walking = move_mag > 0.05
            if robot_sim.kin_walking:
                robot_sim.kin_gait_phase = (robot_sim.kin_gait_phase + omega * dt) % math.tau
            cos_y = math.cos(robot_sim.kin_yaw)
            sin_y = math.sin(robot_sim.kin_yaw)
            vx_w = cos_y * vx - sin_y * vy
            vy_w = sin_y * vx + cos_y * vy
            robot_sim.kin_x = float(np.clip(robot_sim.kin_x + vx_w * dt, -self._pitch_half_x, self._pitch_half_x))
            robot_sim.kin_y = float(np.clip(robot_sim.kin_y + vy_w * dt, -self._pitch_half_y, self._pitch_half_y))
            robot_sim.kin_yaw = math.atan2(math.sin(robot_sim.kin_yaw + wz * dt), math.cos(robot_sim.kin_yaw + wz * dt))
            world_vels.append((vx_w, vy_w, wz))

        # Separate overlapping robots so they cannot walk through each other.
        min_dist = 2.0 * KINEMATIC_ROBOT_RADIUS
        n_robots = len(self.robots)
        for i in range(n_robots):
            for j in range(i + 1, n_robots):
                dx = self.robots[j].kin_x - self.robots[i].kin_x
                dy = self.robots[j].kin_y - self.robots[i].kin_y
                dist = math.hypot(dx, dy)
                if dist < min_dist:
                    if dist < 1e-6:
                        nx, ny = 1.0, 0.0
                    else:
                        nx, ny = dx / dist, dy / dist
                    push = 0.5 * (min_dist - dist)
                    self.robots[i].kin_x -= nx * push
                    self.robots[i].kin_y -= ny * push
                    self.robots[j].kin_x += nx * push
                    self.robots[j].kin_y += ny * push

        # Write kinematic robot poses and apply any pending kick impulses to the ball.
        ball_qpos_adr = int(self.model.jnt_qposadr[self.ball_joint_id]) if self.ball_joint_id >= 0 else -1
        ball_dof_adr = int(self.model.jnt_dofadr[self.ball_joint_id]) if self.ball_joint_id >= 0 else -1

        for robot_sim, (vx_w, vy_w, wz) in zip(self.robots, world_vels, strict=True):
            self._write_kinematic_robot_state(robot_sim, vx_world=vx_w, vy_world=vy_w, wz=wz)
            pending_kick = robot_sim.pop_pending_kick()
            if pending_kick is not None and ball_qpos_adr >= 0 and ball_dof_adr >= 0:
                bx = float(self.data.qpos[ball_qpos_adr])
                by = float(self.data.qpos[ball_qpos_adr + 1])
                if math.hypot(bx - robot_sim.kin_x, by - robot_sim.kin_y) <= KINEMATIC_KICK_REACH:
                    cos_y = math.cos(robot_sim.kin_yaw)
                    sin_y = math.sin(robot_sim.kin_yaw)
                    kvx = cos_y * pending_kick[0] - sin_y * pending_kick[1]
                    kvy = sin_y * pending_kick[0] + cos_y * pending_kick[1]
                    self.data.qvel[ball_dof_adr] = kvx
                    self.data.qvel[ball_dof_adr + 1] = kvy
                    self.data.qvel[ball_dof_adr + 2] = pending_kick[2]
                    if robot_sim.metadata is not None:
                        self._pending_ball_contacts.append((robot_sim.metadata.side, robot_sim.metadata.bot_id))

    def _repin_kinematic_robots(self) -> None:
        """Re-pin kinematic robot poses after mj_step so ball contacts never tip robots over."""
        for robot_sim in self.robots:
            self._write_kinematic_robot_state(robot_sim, vx_world=0.0, vy_world=0.0, wz=0.0, include_gait_vel=False)
        mujoco.mj_kinematics(self.model, self.data)

    def _find_robot_indices(self) -> list[int]:
        """Find all robot instances by looking for bodies named 'robot_<index>_base_link'."""
        body_names = [self.model.body(i).name for i in range(self.model.nbody)]
        pattern = re.compile(r"^robot_(\d+)_base_link$")
        return sorted(int(match.group(1)) for name in body_names if (match := pattern.match(name)))

    def _key_callback(self, key: int) -> None:
        # Exceptions in this callback completly deadlock the process.
        if key == ord(" "):
            self.paused = not self.paused

    def run(self) -> None:
        if self.get_parameter("headless").get_parameter_value().bool_value:
            self._run_headless()
        elif self.get_parameter("web").get_parameter_value().bool_value:
            self._run_web_viewer()
        else:
            self._run_native_viewer()

    def _run_headless(
        self,
        *,
        max_steps: int | None = None,
        clock: Callable[[], float] = time.perf_counter,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        """Run the simulation loop without any viewer (no mjviser, no GLFW)."""
        print("Starting headless simulation...")
        interrupted = False
        prev_sigint = None
        is_main_thread = threading.current_thread() is threading.main_thread()
        if is_main_thread:
            prev_sigint = signal.getsignal(signal.SIGINT)

            def _on_sigint(_signum, _frame):
                nonlocal interrupted
                interrupted = True

            signal.signal(signal.SIGINT, _on_sigint)

        pacer = StepPacer(self.timestep, clock=clock, sleep=sleep)
        next_step_wall = clock()
        steps_run = 0
        try:
            while not interrupted and rclpy.ok():
                if max_steps is not None and steps_run >= max_steps:
                    break
                if self.paused:
                    sleep(0.01)
                    next_step_wall = clock()
                    continue

                target_rtf = self._target_rtf
                if target_rtf > 0.0:
                    pacer.wait_if_needed(target_rtf)

                step_start = clock()
                self.step()
                steps_run += 1

                if target_rtf > 0.0:
                    step_period = self.timestep / target_rtf
                    next_step_wall += step_period
                    now = clock()
                    if next_step_wall > now:
                        sleep(next_step_wall - now)
                        now = clock()
                    elif now - next_step_wall > step_period * 2.0:
                        # Drop stale wall-time backlog when overloaded so we do not queue
                        # unbounded catch-up bursts.
                        next_step_wall = now
                    total_wall = now - step_start
                else:
                    total_wall = clock() - step_start

                if total_wall > 0.0:
                    self.measured_rtf = 0.01 * (self.timestep / total_wall) + 0.99 * self.measured_rtf
        except KeyboardInterrupt:
            pass
        finally:
            if is_main_thread and prev_sigint is not None:
                signal.signal(signal.SIGINT, prev_sigint)

    def _run_native_viewer(self) -> None:
        print("Starting simulation viewer...")
        with viewer.launch_passive(
            self.model, self.data, key_callback=self._key_callback, show_left_ui=False, show_right_ui=False
        ) as view:
            # pos="7.709 -7.854 6.511" xyaxes="0.726 0.687 -0.000 -0.357 0.377 0.855
            view.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            view.cam.lookat[0] = 0.0
            view.cam.lookat[1] = 0.0
            view.cam.lookat[2] = 0.0
            view.cam.distance = 12.0
            view.cam.azimuth = 135.0
            view.cam.elevation = -30.0
            hud_step_freq = max(1, round(1.0 / (30.0 * self.timestep)))
            while view.is_running():
                if not self.paused:
                    start_time = time.perf_counter()
                    self.step()
                    if self.step_number % hud_step_freq == 0:  # approx 30 fps
                        texts = [(None, mujoco.mjtGridPos.mjGRID_TOPLEFT, f"RTF: {self.measured_rtf:.2f}x", "")]
                        if self._last_autoref_snapshot is not None:
                            texts.append(
                                (
                                    None,
                                    mujoco.mjtGridPos.mjGRID_TOPRIGHT,
                                    format_hud_text(self._last_autoref_snapshot),
                                    "",
                                )
                            )
                        view.set_texts(texts)
                    view.sync(state_only=True)
                    stop_time = time.perf_counter()
                    elapsed = stop_time - start_time
                    expected_step_time = self.timestep / self.real_time_factor
                    time.sleep(max(0.0, expected_step_time - elapsed))
                    total_wall_time = time.perf_counter() - start_time
                    if total_wall_time > 0:
                        # weighted ema so it does not fluctuate too much
                        self.measured_rtf = 0.01 * (self.timestep / total_wall_time) + 0.99 * self.measured_rtf
                else:
                    view.sync()

    def _run_web_viewer(self) -> None:
        from mjviser import Viewer

        print("Starting web simulation viewer (mjviser)...")
        # Holds the textured ball overlays, populated by _add_ball_textures below.
        self._ball_overlays: list[tuple[object, int]] = []
        # Active x-y drag targets, keyed by (qpos_adr, qvel_adr) of a free joint.
        # Each maps to the world-frame (x, y) the joint should be pinned to while
        # the user drags its overlay. Applied inside the sim loop by _apply_drag_targets.
        self._drag_targets: dict[tuple[int, int], np.ndarray] = {}
        # Full free-joint poses for robots rotated in place with Shift + drag.
        self._rotation_targets: dict[tuple[int, int], np.ndarray] = {}
        # Pin dragged bodies to their target every step so they follow the cursor
        # instead of racing with mj_step (mirrors the reset/move_ball early events).
        self.early_events.append({"frequency": 1, "handler": self._apply_drag_targets})

        autoref_gui: AutorefGui | None = None

        def render(scene) -> None:
            # Skip viser scene graph updates while no browser client is connected.
            if not scene.server.get_clients():
                return
            # Default mjviser rendering: push the latest MuJoCo state to the scene.
            scene.update_from_mjdata(self.data)
            # Then keep our textured ball overlays in sync with the simulated balls.
            self._update_ball_overlays(scene)
            if autoref_gui is not None:
                autoref_gui.update(self._last_autoref_snapshot)

        pacer = StepPacer(self.timestep)

        def step_paced(_model, _data) -> None:
            pacer.wait_if_needed(viewer.speed)
            self.step()

        viewer = Viewer(
            self.model,
            self.data,
            step_fn=step_paced,
            render_fn=render,
        )
        viewer.scene.server.on_client_connect(lambda _client: setattr(viewer, "_dirty", True))
        self._add_field_textures(viewer.scene.server)
        self._add_ball_textures(viewer.scene.server)
        self._add_body_drag(viewer.scene)
        if self.autoref is not None:
            sim_features = self.penalty_detectors.features if self.penalty_detectors is not None else None

            def _toggle_sim_feature(flag: SimAutorefFeatures, enabled: bool) -> None:
                def _apply(_autoref: Autoref) -> None:
                    if self.penalty_detectors is None:
                        return
                    current = self.penalty_detectors.features
                    self.penalty_detectors.features = (current | flag) if enabled else (current & ~flag)

                self.enqueue_autoref_action(_apply)

            autoref_gui = AutorefGui(
                viewer.scene.server.gui,
                initial_features=self.autoref.features,
                enqueue_action=self.enqueue_autoref_action,
                initial_snapshot=self._last_autoref_snapshot,
                present_players=self._present_players,
                initial_sim_features=sim_features,
                on_sim_feature_toggle=_toggle_sim_feature if sim_features is not None else None,
            )
        viewer.run()

    def _add_field_textures(self, server) -> None:
        """Render plane geoms with a material (e.g. the soccer field) as flat images in viser.

        mjviser draws plane geoms as a plain grid, which discards the material defined
        in the world XML. Textured planes are re-added as a viser image on top of the
        grid. Untextured planes replace the grid with an image in the material color
        that lies slightly below the plane, so that separate meshes resting on it, such
        as the field lines, stay visible.
        """
        for geom_id in range(self.model.ngeom):
            if self.model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_PLANE:
                continue
            matid = int(self.model.geom_matid[geom_id])
            if matid < 0:
                continue
            geom_name = self.model.geom(geom_id).name or f"plane_{geom_id}"
            texid = int(self.model.mat_texid[matid, int(mujoco.mjtTextureRole.mjTEXROLE_RGB)])
            if texid < 0:
                color = np.round(self.model.mat_rgba[matid, :3] * 255.0).astype(np.uint8)
                image: np.ndarray | None = np.tile(color, (2, 2, 1))
                z_offset = -PLANE_OVERLAY_Z_OFFSET
                # The semi-transparent grid would otherwise cover the image and wash out its color.
                body_name = self.model.body(int(self.model.geom_bodyid[geom_id])).name
                server.scene.remove_by_name(f"/fixed_bodies/{body_name}/{geom_name}")
            elif self.model.tex_type[texid] == mujoco.mjtTexture.mjTEXTURE_2D:
                image = self._extract_texture_rgb(texid)
                z_offset = PLANE_OVERLAY_Z_OFFSET
            else:
                continue
            if image is None:
                continue

            # Plane geom size is (x half-extent, y half-extent, grid spacing).
            half_x = float(self.model.geom_size[geom_id, 0])
            half_y = float(self.model.geom_size[geom_id, 1])
            pos = self.model.geom_pos[geom_id]
            # Parent under mjviser's "/fixed_bodies" frame so the image inherits the
            # camera-tracking offset that frame carries; otherwise the texture stays at
            # the world origin and appears glued to the tracked robot's base link.
            server.scene.add_image(
                f"/fixed_bodies/field_textures/{geom_name}",
                image,
                2 * half_x,
                2 * half_y,
                position=(float(pos[0]), float(pos[1]), float(pos[2]) + z_offset),
                cast_shadow=False,
            )

    def _extract_texture_rgb(self, texid: int) -> np.ndarray | None:
        """Read a MuJoCo 2D texture out of the model as an RGB(A) image array."""
        width = int(self.model.tex_width[texid])
        height = int(self.model.tex_height[texid])
        channels = int(self.model.tex_nchannel[texid])
        if channels not in (3, 4):
            return None
        adr = int(self.model.tex_adr[texid])
        data = self.model.tex_data[adr : adr + width * height * channels]
        # MuJoCo stores textures with a bottom-left origin; flip to the top-left
        # origin expected by image consumers.
        return np.flipud(data.reshape(height, width, channels)).astype(np.uint8)

    def _add_ball_textures(self, server) -> None:
        """Render cube-textured sphere geoms (e.g. the ball) with their texture in viser.

        mjviser draws sphere primitives with a single flat color, so the ball's cube
        texture is lost and it shows up as a plain sphere. For each such geom we add a
        slightly larger sphere mesh whose vertices are colored by sampling the cube map,
        and track its pose every frame via _update_ball_overlays.
        """
        import trimesh

        for geom_id in range(self.model.ngeom):
            if self.model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_SPHERE:
                continue
            matid = int(self.model.geom_matid[geom_id])
            if matid < 0:
                continue
            texid = int(self.model.mat_texid[matid, int(mujoco.mjtTextureRole.mjTEXROLE_RGB)])
            if texid < 0 or self.model.tex_type[texid] != mujoco.mjtTexture.mjTEXTURE_CUBE:
                continue

            faces = self._extract_cube_faces(texid)
            if faces is None:
                continue

            # Sit just outside mjviser's flat-colored sphere so it is fully covered.
            radius = float(self.model.geom_size[geom_id, 0]) * 1.01
            mesh = trimesh.creation.icosphere(subdivisions=4, radius=radius)
            directions = mesh.vertices / np.linalg.norm(mesh.vertices, axis=1, keepdims=True)
            colors = self._sample_cube(faces, directions)
            mesh.visual = trimesh.visual.ColorVisuals(mesh=mesh, vertex_colors=colors)

            geom_name = self.model.geom(geom_id).name or f"sphere_{geom_id}"
            handle = server.scene.add_mesh_trimesh(f"/ball_textures/{geom_name}", mesh)
            self._ball_overlays.append((handle, geom_id))
            self._make_ball_draggable(handle, geom_id)

    def _make_ball_draggable(self, handle, geom_id: int) -> None:
        """Let the user drag a textured ball overlay in the world x-y plane."""
        # The ball body carries its own free joint, so resolve directly from the geom.
        body_id = int(self.model.geom_bodyid[geom_id])
        self._register_free_joint_drag(handle, lambda _event, _b=body_id: self._free_joint_key_for_body(_b))

    def _add_body_drag(self, scene) -> None:
        """Drag dynamic bodies in x-y, or Shift-drag robots to rotate in place.

        mjviser renders each moving body as a batched mesh handle grouped by shared
        geometry (``scene._mesh_groups``); dragging one instance reports which body
        was grabbed via ``event.instance_index``. We resolve that body up to the
        free joint of its kinematic root (a robot's floating base, or the ball
        itself) and drag that whole articulated system as a rigid unit.
        """
        robot_keys = {
            self._free_joint_key_for_body(self.model.body(f"robot_{robot_sim.robot.index}_base_link").id)
            for robot_sim in self.robots
        }
        robot_keys.discard(None)
        for mesh_group in scene._mesh_groups:
            body_ids = mesh_group.body_ids

            def resolve(event, _body_ids=body_ids) -> tuple[int, int] | None:
                idx = event.instance_index or 0
                # Instances are laid out env-major; a single-env sim keeps idx in range,
                # but modulo keeps us safe if the batched layout ever spans envs.
                body_id = int(_body_ids[idx % len(_body_ids)])
                return self._free_joint_key_for_body(body_id)

            self._register_free_joint_drag(mesh_group.handle, resolve, rotation_keys=robot_keys)

    def _free_joint_key_for_body(self, body_id: int) -> tuple[int, int] | None:
        """Return (qpos_adr, qvel_adr) of the nearest free joint at or above a body.

        Walks up the kinematic tree so grabbing any link of a robot resolves to the
        floating base that actually moves the whole robot. Returns None for bodies
        that have no free joint in their ancestry (e.g. world-fixed geometry).
        """
        bid = int(body_id)
        while bid > 0:
            jnt_adr = int(self.model.body_jntadr[bid])
            for j in range(jnt_adr, jnt_adr + int(self.model.body_jntnum[bid])):
                if int(self.model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
                    return int(self.model.jnt_qposadr[j]), int(self.model.jnt_dofadr[j])
            bid = int(self.model.body_parentid[bid])
        return None

    def _register_free_joint_drag(
        self,
        handle,
        resolve_key: Callable[[object], tuple[int, int] | None],
        *,
        rotation_keys: set[tuple[int, int]] | None = None,
    ) -> None:
        """Wire left-drag to translation and Shift-left-drag to robot rotation.

        Follows viser's scene_node_drag example: a left-drag fires start/update/end
        events, and we map the cursor motion onto the ground plane by taking only its
        x-y component. ``resolve_key`` maps a drag-start event to the target free
        joint's (qpos_adr, qvel_adr). The joint is pinned to the cursor inside the sim
        loop (see _apply_drag_targets) so it tracks without racing with mj_step;
        vertical cursor motion is ignored, keeping the object on the ground.
        For joints in ``rotation_keys``, Shift-drag instead holds the initial
        position and tilt while turning the robot's heading toward the x-y drag
        direction. Modifier changes end the old segment and start a new one.
        """
        # Per-drag state, frozen at "start" and read on every "update"/"end".
        state: dict[str, object] = {}

        @handle.on_drag
        async def _(event) -> None:
            if event.phase == "start":
                key = resolve_key(event)
                if key is None:
                    return
                state["key"] = key
                # start_position and end_position share the same (camera-tracking)
                # frame, so their x-y difference is a pure ground-plane displacement.
                state["grab_xy"] = np.array(event.start_position[:2], dtype=float)
                state["obj_xy"] = self.data.qpos[key[0] : key[0] + 2].copy()
            elif event.phase == "update":
                if "key" not in state:
                    return
                delta_xy = np.array(event.end_position[:2], dtype=float) - state["grab_xy"]
                self._drag_targets[state["key"]] = state["obj_xy"] + delta_xy
            elif event.phase == "end":
                if "key" in state:
                    self._drag_targets.pop(state["key"], None)
                state.clear()

        if not rotation_keys:
            return

        rotation_state: dict[str, object] = {}

        @handle.on_drag("left", modifier="shift")
        async def _(event) -> None:
            if event.phase == "start":
                key = resolve_key(event)
                if key not in rotation_keys:
                    return
                rotation_state["key"] = key
                rotation_state["grab_xy"] = np.array(event.start_position[:2], dtype=float)
                pose = self.data.qpos[key[0] : key[0] + 7].copy()
                rotation_state["pose"] = pose
                # MuJoCo free-joint quaternions use (w, x, y, z); forward is +x.
                _, _, rotation_state["yaw"] = quat2euler(pose[3:7])
                self._rotation_targets[key] = pose.copy()
            elif event.phase == "update":
                if "key" not in rotation_state:
                    return
                delta_xy = np.array(event.end_position[:2], dtype=float) - rotation_state["grab_xy"]
                # A zero-length drag has no heading: keep the last orientation.
                if np.linalg.norm(delta_xy) < 1e-6:
                    return
                yaw = np.arctan2(delta_xy[1], delta_xy[0])
                delta_yaw = yaw - rotation_state["yaw"]
                delta_quat = euler2quat(0, 0, delta_yaw)
                pose = rotation_state["pose"].copy()
                # Left-multiply by a world-z rotation, preserving roll and pitch.
                pose[3:7] = qmult(delta_quat, pose[3:7])
                self._rotation_targets[rotation_state["key"]] = pose
            elif event.phase == "end":
                if "key" in rotation_state:
                    self._rotation_targets.pop(rotation_state["key"], None)
                rotation_state.clear()

    def _apply_drag_targets(self) -> None:
        """Pin dragged joints to their x-y targets or their rotation poses."""
        if not self._drag_targets and not self._rotation_targets:
            return
        # Snapshot: drag callbacks run on viser's thread and may add/remove keys.
        for (qpos_adr, qvel_adr), xy in list(self._drag_targets.items()):
            self.data.qpos[qpos_adr : qpos_adr + 2] = xy
            # Zero the joint's velocity so the dragged body does not drift or topple.
            self.data.qvel[qvel_adr : qvel_adr + 6] = 0.0
        for (qpos_adr, qvel_adr), pose in list(self._rotation_targets.items()):
            self.data.qpos[qpos_adr : qpos_adr + 7] = pose
            self.data.qvel[qvel_adr : qvel_adr + 6] = 0.0

    def _update_ball_overlays(self, scene) -> None:
        """Move each textured ball overlay to follow its geom's current pose."""
        for handle, geom_id in self._ball_overlays:
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, self.data.geom_xmat[geom_id])
            # scene._scene_offset carries the camera-tracking shift mjviser applies to
            # dynamic geoms, so adding it keeps the ball aligned when tracking is on.
            handle.position = self.data.geom_xpos[geom_id] + scene._scene_offset
            handle.wxyz = quat

    def _extract_cube_faces(self, texid: int) -> np.ndarray | None:
        """Read a MuJoCo cube texture as a (6, w, w, 3) array of RGB faces.

        Faces follow MuJoCo's storage order (+X, -X, +Y, -Y, +Z, -Z).
        """
        width = int(self.model.tex_width[texid])
        height = int(self.model.tex_height[texid])
        channels = int(self.model.tex_nchannel[texid])
        if channels < 3 or height != 6 * width:
            return None
        adr = int(self.model.tex_adr[texid])
        data = self.model.tex_data[adr : adr + width * height * channels]
        return data.reshape(6, width, width, channels)[..., :3].astype(np.uint8)

    @staticmethod
    def _sample_cube(faces: np.ndarray, directions: np.ndarray) -> np.ndarray:
        """Sample a cube map (6, w, w, 3) at unit direction vectors -> (N, 3) colors."""
        size = faces.shape[1]
        x, y, z = directions[:, 0], directions[:, 1], directions[:, 2]
        abs_x, abs_y, abs_z = np.abs(x), np.abs(y), np.abs(z)
        n = directions.shape[0]
        face = np.zeros(n, dtype=int)
        s_coord = np.zeros(n)
        t_coord = np.zeros(n)
        major = np.ones(n)

        # Standard cube-map projection: the dominant axis selects the face, the other
        # two components give the in-face (s, t) coordinates.
        x_dom = (abs_x >= abs_y) & (abs_x >= abs_z)
        pos, neg = x_dom & (x > 0), x_dom & (x <= 0)
        face[pos], s_coord[pos], t_coord[pos], major[pos] = 0, -z[pos], -y[pos], abs_x[pos]
        face[neg], s_coord[neg], t_coord[neg], major[neg] = 1, z[neg], -y[neg], abs_x[neg]

        y_dom = (~x_dom) & (abs_y >= abs_z)
        pos, neg = y_dom & (y > 0), y_dom & (y <= 0)
        face[pos], s_coord[pos], t_coord[pos], major[pos] = 2, x[pos], z[pos], abs_y[pos]
        face[neg], s_coord[neg], t_coord[neg], major[neg] = 3, x[neg], -z[neg], abs_y[neg]

        z_dom = (~x_dom) & (~y_dom)
        pos, neg = z_dom & (z > 0), z_dom & (z <= 0)
        face[pos], s_coord[pos], t_coord[pos], major[pos] = 4, x[pos], -y[pos], abs_z[pos]
        face[neg], s_coord[neg], t_coord[neg], major[neg] = 5, -x[neg], -y[neg], abs_z[neg]

        s = np.clip((s_coord / major + 1.0) * 0.5, 0.0, 1.0)
        t = np.clip((t_coord / major + 1.0) * 0.5, 0.0, 1.0)
        col = np.clip((s * (size - 1)).astype(int), 0, size - 1)
        row = np.clip(((1.0 - t) * (size - 1)).astype(int), 0, size - 1)
        return faces[face, row, col]

    def step(self) -> None:
        self.step_number += 1
        step_ns = self.step_number * self._timestep_ns
        sec, nanosec = divmod(step_ns, 1_000_000_000)
        self.time = step_ns * 1e-9
        self.time_message.sec = sec
        self.time_message.nanosec = nanosec
        for event_config in self.early_events:
            if self.step_number % event_config["frequency"] == 0:
                event_config["handler"]()
        mujoco.mj_step(self.model, self.data)
        if self.kinematic_motion:
            self._repin_kinematic_robots()
        for event_config in self.events:
            if self.step_number % event_config["frequency"] == 0:
                event_config["handler"]()

    def real_time_factor_callback(self, msg: Float32) -> None:
        self._target_rtf = float(msg.data)
        if msg.data > 0.0:
            self.real_time_factor = msg.data / 0.94  # add a small buffer to try to achieve the requested RTF

    def reset_ball_callback(self, request: Empty.Request, response: Empty.Response) -> Empty.Response:
        """Reset the ball to its initial pose and zero its velocity."""
        if self.ball_joint_id < 0:
            self.get_logger().warn(f"No '{BALL_JOINT_NAME}' joint in the world; cannot reset ball.")
            return response

        qpos_adr = int(self.model.jnt_qposadr[self.ball_joint_id])
        qvel_adr = int(self.model.jnt_dofadr[self.ball_joint_id])

        def reset() -> None:
            # A free joint has 7 position (3 translation + 4 quaternion) and 6 velocity values.
            self.data.qpos[qpos_adr : qpos_adr + 7] = self.model.qpos0[qpos_adr : qpos_adr + 7]
            self.data.qvel[qvel_adr : qvel_adr + 6] = 0.0
            self.early_events.remove(reset_event)

        # Run the state write inside the simulation loop so it does not race with mj_step.
        reset_event = {"frequency": 1, "handler": reset}
        self.early_events.append(reset_event)
        return response

    def move_ball_callback(self, request: MoveBall.Request, response: MoveBall.Response) -> MoveBall.Response:
        """Move the ball by a relative offset (world frame) and zero its velocity."""
        if self.ball_joint_id < 0:
            self.get_logger().warn(f"No '{BALL_JOINT_NAME}' joint in the world; cannot move ball.")
            return response

        qpos_adr = int(self.model.jnt_qposadr[self.ball_joint_id])
        qvel_adr = int(self.model.jnt_dofadr[self.ball_joint_id])
        offset = np.array([request.offset.x, request.offset.y, request.offset.z], dtype=float)

        def move() -> None:
            # The first 3 free-joint qpos entries are the world-frame translation.
            self.data.qpos[qpos_adr : qpos_adr + 3] += offset
            self.data.qvel[qvel_adr : qvel_adr + 6] = 0.0
            self.early_events.remove(move_event)

        # Run the state write inside the simulation loop so it does not race with mj_step.
        move_event = {"frequency": 1, "handler": move}
        self.early_events.append(move_event)
        return response

    def publish_clock_event(self) -> None:
        self._clock_msg.clock = self.time_message
        self.clock_publisher.publish(self._clock_msg)

    def _publish_robot_states(self) -> None:
        for robot in self.robots:
            robot.publish_ros_joint_states_event()
            robot.publish_imu_event()

    def _publish_ground_truth(self) -> None:
        robots_msg = PoseArray()
        robots_msg.header.stamp = self.time_message
        robots_msg.header.frame_id = "world"
        for robot in self.robots:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = self.data.xpos[robot.robot.base_body_id]
            pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = self.data.xquat[
                robot.robot.base_body_id
            ]
            robots_msg.poses.append(pose)
        self.ground_truth_robots_publisher.publish(robots_msg)

        ball_msg: PoseStamped | None = None
        if self.ball_body_id >= 0:
            ball_msg = PoseStamped()
            ball_msg.header.stamp = self.time_message
            ball_msg.header.frame_id = "world"
            ball_msg.pose.position.x, ball_msg.pose.position.y, ball_msg.pose.position.z = self.data.xpos[
                self.ball_body_id
            ]
            (
                ball_msg.pose.orientation.w,
                ball_msg.pose.orientation.x,
                ball_msg.pose.orientation.y,
                ball_msg.pose.orientation.z,
            ) = self.data.xquat[self.ball_body_id]
            self.ground_truth_ball_publisher.publish(ball_msg)

        for robot in self.robots:
            robot.publish_ground_truth_event()

        if self.fakers is not None:
            first_half = (
                bool(self._last_autoref_snapshot.first_half) if self._last_autoref_snapshot is not None else None
            )
            self.fakers.step_perception_and_localization(
                self.step_number * self._timestep_ns,
                self.time_message,
                robots_msg.poses,
                ball_msg.pose if ball_msg is not None else None,
                first_half=first_half,
            )

    def _step_in_process_motion_fakers(self) -> None:
        if self.fakers is None or not self.fakers.motion_fakers:
            return
        robot_poses: list[Pose] = []
        for robot in self.robots:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = self.data.xpos[robot.robot.base_body_id]
            pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = self.data.xquat[
                robot.robot.base_body_id
            ]
            robot_poses.append(pose)
        self.fakers.step_motion(self.step_number * self._timestep_ns, self.time_message, robot_poses)

    def _build_camera_schedule(self, num_slots: int) -> tuple[tuple["RobotSimulation", ...], ...]:
        """Distribute robots round-robin across clock-aligned slots within one camera period."""
        slot_count = max(1, num_slots)
        buckets: list[list[RobotSimulation]] = [[] for _ in range(slot_count)]
        for idx, robot in enumerate(self.robots):
            buckets[idx % slot_count].append(robot)
        return tuple(tuple(bucket) for bucket in buckets)

    def _publish_cameras(self) -> None:
        slot = (self.step_number // self._camera_slot_stride) % len(self._camera_schedule)
        for robot in self._camera_schedule[slot]:
            robot.publish_camera_event()
            if self.segmentation_vision is not None:
                self.segmentation_vision.publish_for_robot(
                    robot.robot.index, robot.robot.camera.name, self.time_message
                )

    def _build_ball_geom_ids(self) -> frozenset[int]:
        """Collect all collision geom IDs attached to the ball body."""
        if self.ball_joint_id < 0:
            return frozenset()
        ball_body_id = int(self.model.jnt_bodyid[self.ball_joint_id])
        geom_start = int(self.model.body_geomadr[ball_body_id])
        geom_count = int(self.model.body_geomnum[ball_body_id])
        return frozenset(
            geom_id
            for geom_id in range(geom_start, geom_start + geom_count)
            if self.model.geom_contype[geom_id] != 0 or self.model.geom_conaffinity[geom_id] != 0
        )

    def _build_geom_to_player_map(self) -> dict[int, tuple[Side, int]]:
        """Map every robot collision geom ID to its owning (Side, player_number)."""
        base_body_to_player = {robot_sim.robot.base_body_id: key for key, robot_sim in self._robots_by_player.items()}
        geom_to_player: dict[int, tuple[Side, int]] = {}
        for geom_id in range(self.model.ngeom):
            if self.model.geom_contype[geom_id] == 0 and self.model.geom_conaffinity[geom_id] == 0:
                continue
            body_id = int(self.model.geom_bodyid[geom_id])
            while body_id > 0:
                player = base_body_to_player.get(body_id)
                if player is not None:
                    geom_to_player[geom_id] = player
                    break
                body_id = int(self.model.body_parentid[body_id])
        return geom_to_player

    def _build_goal_geom_ids(self) -> frozenset[int]:
        """Collect all collision geom IDs attached to goal_frame* bodies."""
        geom_ids: list[int] = []
        for body_id in range(self.model.nbody):
            if not (self.model.body(body_id).name or "").startswith(GOAL_FRAME_PREFIX):
                continue
            geom_start = int(self.model.body_geomadr[body_id])
            geom_count = int(self.model.body_geomnum[body_id])
            for geom_id in range(geom_start, geom_start + geom_count):
                if self.model.geom_contype[geom_id] != 0 or self.model.geom_conaffinity[geom_id] != 0:
                    geom_ids.append(geom_id)
        return frozenset(geom_ids)

    def _build_geom_to_body_part_map(self) -> dict[int, BodyPart]:
        """Classify each mapped robot collision geom into arm/hand, leg/foot, or torso/head."""
        result: dict[int, BodyPart] = {}
        for geom_id in self._geom_to_player:
            body_name = self.model.body(int(self.model.geom_bodyid[geom_id])).name or ""
            result[geom_id] = classify_body_part(body_name)
        return result

    def _collect_step_contacts(self) -> None:
        """Accumulate ball-robot, robot-goal, and opponent robot-robot contacts from MuJoCo."""
        ball_geoms = self._ball_geom_ids
        goal_geoms = self._goal_geom_ids
        geom_to_player = self._geom_to_player
        geom_to_part = self._geom_to_body_part
        step_ball_contacts: set[tuple[Side, int]] = set()
        ball_pos: tuple[float, float, float] | None = None

        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            g1 = int(contact.geom1)
            g2 = int(contact.geom2)
            p1 = geom_to_player.get(g1)
            p2 = geom_to_player.get(g2)

            if g1 in ball_geoms and p2 is not None:
                step_ball_contacts.add(p2)
                part = geom_to_part[g2]
                if part == BodyPart.ARM_HAND:
                    if ball_pos is None:
                        ball_pos = self._get_ball_position()
                    self._pending_ball_arm_contacts.setdefault(p2, ball_pos)
                elif part == BodyPart.LEG_FOOT:
                    self._pending_ball_leg_contacts.add(p2)
            elif g2 in ball_geoms and p1 is not None:
                step_ball_contacts.add(p1)
                part = geom_to_part[g1]
                if part == BodyPart.ARM_HAND:
                    if ball_pos is None:
                        ball_pos = self._get_ball_position()
                    self._pending_ball_arm_contacts.setdefault(p1, ball_pos)
                elif part == BodyPart.LEG_FOOT:
                    self._pending_ball_leg_contacts.add(p1)
            elif g1 in goal_geoms and p2 is not None:
                self._pending_goal_contacts.add(p2)
            elif g2 in goal_geoms and p1 is not None:
                self._pending_goal_contacts.add(p1)
            elif p1 is not None and p2 is not None and p1[0] != p2[0]:
                mujoco.mj_contactForce(self.model, self.data, i, self._contact_force_buf)
                force_mag = float(np.linalg.norm(self._contact_force_buf[:3]))
                pair = canonical_player_pair(p1, p2)
                if force_mag > self._pending_opponent_contacts.get(pair, -1.0):
                    self._pending_opponent_contacts[pair] = force_mag

        for player in sorted(step_ball_contacts, key=lambda p: (0 if p[0] == Side.HOME else 1, p[1])):
            if not self._pending_ball_contacts or self._pending_ball_contacts[-1] != player:
                self._pending_ball_contacts.append(player)

    def _consume_step_contacts(self) -> tuple[tuple[tuple[Side, int], ...], StepContacts]:
        ball_contacts = tuple(self._pending_ball_contacts)
        step_contacts = StepContacts(
            ball_arm_contacts=dict(self._pending_ball_arm_contacts),
            ball_leg_contacts=frozenset(self._pending_ball_leg_contacts),
            goal_contacts=frozenset(self._pending_goal_contacts),
            opponent_contacts=dict(self._pending_opponent_contacts),
        )
        self._pending_ball_contacts.clear()
        self._pending_ball_arm_contacts.clear()
        self._pending_ball_leg_contacts.clear()
        self._pending_goal_contacts.clear()
        self._pending_opponent_contacts.clear()
        return ball_contacts, step_contacts

    def _get_robot_physical_states(self) -> dict[tuple[Side, int], RobotPhysicalState]:
        states: dict[tuple[Side, int], RobotPhysicalState] = {}
        for (side, bot_id), robot_sim in self._robots_by_player.items():
            states[(side, bot_id)] = robot_sim.robot.get_physical_state(side, bot_id)
        return states

    def _get_ball_position(self) -> tuple[float, float, float]:
        pos = self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 3]
        return float(pos[0]), float(pos[1]), float(pos[2])

    def _get_player_poses(self) -> dict[tuple[Side, int], PlayerPose]:
        poses: dict[tuple[Side, int], PlayerPose] = {}
        for robot_sim in self.robots:
            meta = robot_sim.metadata
            if meta is None:
                continue
            x, y, yaw = robot_sim.robot.get_pose_2d()
            poses[(meta.side, meta.bot_id)] = PlayerPose(x, y, yaw, self.robot_radius)
        return poses

    def _place_ball(self, x: float, y: float, z: float) -> None:
        """Move the ball free joint to (x, y, z) and zero its velocity."""
        self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 3] = (x, y, z)
        self.data.qvel[self._ball_qvel_adr : self._ball_qvel_adr + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def _place_player(self, side: Side, player: int, x: float, y: float, theta: float) -> None:
        robot_sim = self._robots_by_player.get((side, player))
        if robot_sim is None:
            self.get_logger().warn(f"[Autoref] Cannot place absent player {side} #{player}")
            return
        robot_sim.robot.place_upright(x, y, theta)
        if self.kinematic_motion:
            robot_sim.kin_x = x
            robot_sim.kin_y = y
            robot_sim.kin_yaw = theta

    def _place_player_for_walk_in(self, side: Side, player: int) -> None:
        robot_sim = self._robots_by_player.get((side, player))
        if robot_sim is None or robot_sim.metadata is None:
            self.get_logger().warn(f"[Autoref] Cannot place absent player {side} #{player} for walk-in")
            return
        x, y, yaw = robot_sim.metadata.walk_in_pose
        # Walk-in poses are generated for the first half (HOME defending -x). Mirror across
        # the field origin whenever sides have been swapped so HOME defends +x ("left" goal).
        if self.autoref is not None and self.autoref.snapshot(true_data=True).home_defends_left_goal:
            x = -x
            y = -y
            yaw = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
        robot_sim.robot.place_upright(x, y, yaw)
        if self.kinematic_motion:
            robot_sim.kin_x = x
            robot_sim.kin_y = y
            robot_sim.kin_yaw = yaw
        side_name = str(side).removeprefix("Side.")
        self.get_logger().info(f"[Autoref] PlaceForWalkIn {side_name} #{player} -> ({x:.2f}, {y:.2f}, {yaw:.2f})")

    def _execute_autoref_commands(self, commands: list[Command]) -> None:
        for command in commands:
            if isinstance(command, Command.PlaceBall):
                self._place_ball(command.x, command.y, command.z)
                self.get_logger().info(f"[Autoref] PlaceBall ({command.x:.2f}, {command.y:.2f}, {command.z:.2f})")
            elif isinstance(command, Command.PlacePlayer):
                self._place_player(command.side, command.player, command.x, command.y, command.theta)
                side_name = str(command.side).removeprefix("Side.")
                self.get_logger().info(
                    f"[Autoref] PlacePlayer {side_name} #{command.player} -> "
                    f"({command.x:.2f}, {command.y:.2f}, {command.theta:.2f})"
                )
            elif isinstance(command, Command.PlaceForWalkIn):
                self._place_player_for_walk_in(command.side, command.player)
            elif isinstance(command, Command.WalkInComplete):
                if self._autoref_auto_start and self.autoref is not None:
                    self._pending_auto_kickoff_at = self.time + self._autoref_auto_start_delay
                    if self._autoref_auto_start_delay > 0.0:
                        self.get_logger().info(
                            f"[Autoref] Walk-in complete; scheduling kick-off in {self._autoref_auto_start_delay:.1f}s"
                        )
            elif isinstance(command, Command.Whistle):
                self.whistle_publisher.publish(self.time_message)
                self.get_logger().info("[Autoref] Whistle!")
            else:
                self.get_logger().warn(f"[Autoref] Unhandled command: {command!r}")

    @staticmethod
    def _state_log_key(snap: GameStateSnapshot) -> tuple:
        return (
            snap.phase,
            snap.state,
            snap.set_play,
            snap.stopped,
            snap.first_half,
            snap.home_score,
            snap.away_score,
            snap.kicking_side,
        )

    def _present_penalties(self, snap: GameStateSnapshot) -> dict[tuple[Side, int], PlayerPenaltyStatus]:
        return {(p.side, p.player): p for p in snap.penalties if (p.side, p.player) in self._present_players}

    def _log_penalty_changes(self, prev: GameStateSnapshot | None, snap: GameStateSnapshot) -> bool:
        """Log penalty and unpenalty transitions for present players; return True if any changed."""
        prev_penalties = self._present_penalties(prev) if prev is not None else {}
        curr_penalties = self._present_penalties(snap)
        changed = False
        for key, status in curr_penalties.items():
            old = prev_penalties.get(key)
            if old is None or old.penalty != status.penalty:
                side_name = str(status.side).removeprefix("Side.")
                self.get_logger().info(
                    f"[Autoref] Penalized {side_name} #{status.player}: "
                    f"{status.penalty} ({status.secs_till_unpenalized}s)"
                )
                changed = True
        for key, old in prev_penalties.items():
            if key not in curr_penalties:
                side_name = str(old.side).removeprefix("Side.")
                self.get_logger().info(f"[Autoref] Unpenalized {side_name} #{old.player} (was {old.penalty})")
                changed = True
        return changed

    def _update_autoref_snapshot(self) -> bool:
        """Refresh the cached snapshot and log transitions; return True if key state or penalties changed."""
        if self.autoref is None:
            return False
        raw_packet = self.autoref.control_message(packet_number=0, true_data=True)
        if raw_packet == self._last_autoref_packet:
            return False
        self._last_autoref_packet = raw_packet
        snap = self.autoref.snapshot(true_data=True)
        prev = self._last_autoref_snapshot
        self._last_autoref_snapshot = snap
        state_changed = prev is None or self._state_log_key(snap) != self._state_log_key(prev)
        if state_changed:
            half = "1st half" if snap.first_half else "2nd half"
            kicking = f" ({str(snap.kicking_side).removeprefix('Side.')})" if snap.kicking_side is not None else ""
            stopped = " | STOPPED" if snap.stopped else ""
            mins, secs = divmod(abs(snap.secs_remaining), 60)
            sign = "-" if snap.secs_remaining < 0 else ""
            self.get_logger().info(
                f"[Autoref] {half} | {snap.phase} | {snap.state} | {snap.set_play}{kicking}{stopped} "
                f"| Score {snap.home_score}:{snap.away_score} | {sign}{mins:02d}:{secs:02d}"
            )
        penalties_changed = self._log_penalty_changes(prev, snap)
        return state_changed or penalties_changed

    def _broadcast_autoref_state(self, *, force: bool = False) -> None:
        if self.autoref is None or self.autoref_broadcaster is None:
            return
        stopped = self._last_autoref_snapshot.stopped if self._last_autoref_snapshot is not None else False
        try:
            sent = self.autoref_broadcaster.maybe_send(self.time, self.autoref, stopped=stopped, force=force)
            if sent:
                self.get_logger().debug(
                    f"[Autoref] Broadcast GameController packet to "
                    f"{self.autoref_broadcaster.host}:{self.autoref_broadcaster.port} (stopped={stopped}, force={force})"
                )
        except OSError as exc:
            self.get_logger().warn(
                f"Failed to broadcast GameController packet to "
                f"{self.autoref_broadcaster.host}:{self.autoref_broadcaster.port}: {exc}",
                throttle_duration_sec=5.0,
            )

    def _register_autoref_services(self) -> None:
        """Expose ROS Trigger services for controlling the automatic referee."""
        service_actions: list[tuple[str, Callable[[Autoref], bool]]] = [
            ("/autoref/start_kickoff", lambda autoref: autoref.start_kick_off()),
            ("/autoref/wait_for_set", lambda autoref: autoref.wait_for_set_play()),
            ("/autoref/start_playing", lambda autoref: autoref.free_set_play()),
            ("/autoref/stop_play", lambda autoref: autoref.stop_play()),
            ("/autoref/resume_play", lambda autoref: autoref.resume_play()),
            ("/autoref/switch_half", lambda autoref: autoref.switch_half()),
        ]
        for service_name, action_fn in service_actions:
            self.create_service(
                Trigger,
                service_name,
                lambda _req, resp, _name=service_name, _fn=action_fn: self._call_autoref_service(_name, _fn, resp),
            )

    def _call_autoref_service(
        self,
        service_name: str,
        action_fn: Callable[[Autoref], bool],
        response: Trigger.Response | None = None,
        timeout: float = 1.0,
    ) -> Trigger.Response:
        """Execute an autoref action on the simulation thread and report whether it was legal."""
        resp = response if response is not None else Trigger.Response()
        if self.autoref is None:
            resp.success = False
            resp.message = "Autoref is disabled"
            return resp

        done = threading.Event()
        result: list[bool] = []

        def _run(autoref: Autoref) -> None:
            result.append(action_fn(autoref))
            done.set()

        self.enqueue_autoref_action(_run)
        if not done.wait(timeout=timeout):
            resp.success = False
            resp.message = f"Timed out waiting for simulation step to apply {service_name} (is simulation paused?)"
            return resp

        applied = result[0]
        resp.success = applied
        resp.message = f"Applied {service_name}" if applied else f"Action {service_name} is not legal in current state"
        if applied:
            self.get_logger().info(f"[Autoref] Service {service_name} applied")
        else:
            self.get_logger().debug(f"[Autoref] Service {service_name} rejected (not legal in current state)")
        return resp

    def _poll_robot_responses(self) -> None:
        """Record any present robots that have replied to GameController packets."""
        if self.autoref is None or self.autoref_return_receiver is None:
            return
        team_to_side = {
            self.autoref.config.home_team_number: Side.HOME,
            self.autoref.config.away_team_number: Side.AWAY,
        }
        for team_number, player_number in self.autoref_return_receiver.poll():
            side = team_to_side.get(team_number)
            if side is None:
                self.get_logger().debug(
                    f"[Autoref] Ignored return packet from unknown team #{team_number} player #{player_number}"
                )
                continue
            key = (side, player_number)
            side_name = str(side).removeprefix("Side.")
            if key in self._present_players and key not in self._responded_players:
                self._responded_players.add(key)
                self.get_logger().info(
                    f"[Autoref] Robot {side_name} #{player_number} responded to GameController "
                    f"({len(self._responded_players)}/{len(self._present_players)})"
                )
            else:
                self.get_logger().debug(f"[Autoref] Observed return packet from {side_name} #{player_number}")

    def _all_robots_responded(self) -> bool:
        return not self._autoref_wait_for_robots or self._present_players.issubset(self._responded_players)

    def _handle_autoref_lifecycle(self) -> None:
        """Apply host-driven match lifecycle transitions (auto kick-off and auto halftime switch)."""
        if self.autoref is None:
            return
        if self._pending_auto_kickoff_at is not None and self.time + 1e-9 >= self._pending_auto_kickoff_at:
            if not self._all_robots_responded():
                missing = sorted(
                    self._present_players - self._responded_players,
                    key=lambda p: (0 if p[0] == Side.HOME else 1, p[1]),
                )
                missing_str = ", ".join(f"{str(side).removeprefix('Side.')} #{num}" for side, num in missing)
                self.get_logger().info(
                    f"[Autoref] Waiting for robots to respond to GameController "
                    f"({len(self._responded_players)}/{len(self._present_players)}; waiting for: {missing_str})",
                    throttle_duration_sec=5.0,
                )
            else:
                self._pending_auto_kickoff_at = None
                if self.autoref.start_kick_off():
                    self.get_logger().info("[Autoref] Started scheduled kick-off")
        if self._autoref_auto_switch_half:
            snap = self._last_autoref_snapshot
            if snap is not None and snap.first_half and snap.state == "FINISHED" and self.autoref.switch_half():
                self.get_logger().info("[Autoref] First half finished; automatically switched to second half")

    def enqueue_autoref_action(self, action: Callable[[Autoref], None]) -> None:
        """Schedule a callback to run on the simulation thread that owns the GameController."""
        self._autoref_action_queue.put(action)

    def _drain_autoref_actions(self) -> None:
        if self.autoref is None:
            return
        ran_any = False
        while True:
            try:
                action = self._autoref_action_queue.get_nowait()
            except queue.Empty:
                break
            action(self.autoref)
            ran_any = True
        if ran_any:
            state_changed = self._update_autoref_snapshot()
            self._broadcast_autoref_state(force=state_changed)

    def step_autoref_event(self) -> None:
        if self.autoref is None:
            return
        self._poll_robot_responses()
        ball_contacts, step_contacts = self._consume_step_contacts()
        if ball_contacts:
            contact_labels = ", ".join(f"{str(side).removeprefix('Side.')} #{num}" for side, num in ball_contacts)
            self.get_logger().debug(f"[Autoref] Observed ball contact(s): {contact_labels}")
        dt = self._autoref_step_frequency * self.timestep
        ball_pos = self._get_ball_position()
        commands = self.autoref.step(
            dt,
            ball_pos,
            self._get_player_poses(),
            ball_contacts=ball_contacts,
        )
        self._execute_autoref_commands(commands)
        state_changed = self._update_autoref_snapshot()
        if self.penalty_detectors is not None and self._last_autoref_snapshot is not None:
            penalty_commands = self.penalty_detectors.update(
                dt,
                self.autoref,
                self._last_autoref_snapshot,
                ball_pos,
                self._get_robot_physical_states(),
                step_contacts,
            )
            self._execute_autoref_commands(penalty_commands)
            state_changed |= self._update_autoref_snapshot()
        self._handle_autoref_lifecycle()
        state_changed |= self._update_autoref_snapshot()
        self._broadcast_autoref_state(force=state_changed)

    def destroy_node(self) -> bool:
        if self.camera_renderer is not None:
            self.camera_renderer.close()
            self.camera_renderer = None
        if self.segmentation_vision is not None:
            self.segmentation_vision.close()
            self.segmentation_vision = None
        if self.fakers is not None:
            self.fakers.destroy()
            self.fakers = None
        if self.autoref_broadcaster is not None:
            self.autoref_broadcaster.close()
        if self.autoref_return_receiver is not None:
            self.autoref_return_receiver.close()
        return super().destroy_node()

    def publish(self, executor: Callable[["RobotSimulation"], None]) -> None:
        for robot in self.robots:
            executor(robot)


class RobotSimulation:
    """Holds the simulation state for a single robot instance."""

    def __init__(self, simulation: Simulation, robot: Robot):
        self.simulation = simulation
        self.robot = robot
        self.model = simulation.model
        self.data = simulation.data

        def _topic(name: str) -> str:
            return f"{self.namespace}/{name}" if simulation.use_namespace else name

        self.node_publishers = {
            "camera_info": self.simulation.create_publisher(CameraInfo, _topic("zed/zed_node/rgb/camera_info"), 1),
            "ground_truth": self.simulation.create_publisher(PoseStamped, _topic("ground_truth/pose"), 1),
        }
        if not simulation.kinematic_motion:
            self.node_publishers["joint_states"] = self.simulation.create_publisher(
                JointState, _topic("joint_states"), 1
            )
            self.node_publishers["imu"] = self.simulation.create_publisher(Imu, _topic("imu/data"), 1)
        if simulation.camera_active:
            self.node_publishers["camera_proc"] = self.simulation.create_publisher(
                Image, _topic("zed/zed_node/rgb/image_rect_color"), 1
            )

        self.kin_x = 0.0
        self.kin_y = 0.0
        self.kin_z = DEFAULT_BASE_HEIGHT
        self.kin_yaw = 0.0
        self.kin_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.kin_gait_phase = 0.0
        self.kin_walking = False
        self.kin_head_yaw = 0.0
        self.kin_head_pitch = 0.25
        self._pending_kick: tuple[float, float, float] | None = None

        if simulation.kinematic_motion and not simulation.fake_motion_active:
            self.simulation.create_subscription(
                Twist, _topic("fake_motion/cmd_vel"), self._kinematic_cmd_vel_callback, 1
            )
            self.simulation.create_subscription(
                Vector3, _topic("fake_motion/head_angles"), self._kinematic_head_callback, 1
            )
            self.simulation.create_subscription(
                Vector3, _topic("fake_motion/kick_impulse"), self._kinematic_kick_callback, 1
            )
        elif not simulation.kinematic_motion:
            self.simulation.create_subscription(JointCommand, _topic("joint_command"), self.joint_command_callback, 1)
        self.simulation.create_service(SimulatorPush, _topic("simulator_push"), self.simulator_push_callback)

        if not simulation.kinematic_motion:
            # Pre-cache joint index arrays and reusable messages to avoid per-step Python overhead
            self._qpos_indices = np.array([joint.qpos_adr for joint in self.robot.joints], dtype=np.intp)
            self._dof_indices = np.array([joint.dof_adr for joint in self.robot.joints], dtype=np.intp)
            self._act_indices = np.array([joint.actuator_id for joint in self.robot.joints], dtype=np.intp)
            self._js_msg = JointState()
            self._js_msg.name = [joint.ros_name for joint in self.robot.joints]

            self._accel_sensor = self.robot.sensors.accelerometer
            self._gyro_sensor = self.robot.sensors.gyro
            self._orient_sensor = self.robot.sensors.orientation
            self._imu_msg = Imu()
            self._imu_msg.header.frame_id = self.simulation.imu_frame_id

        camera = self.robot.camera
        self._img_msg = Image()
        self._img_msg.header.frame_id = self.simulation.camera_optical_frame_id
        self._img_msg.encoding = "rgb8"
        self._img_msg.height = camera.height
        self._img_msg.width = camera.width
        self._img_msg.step = 3 * camera.width

        self._cam_info_msg = CameraInfo()
        self._cam_info_msg.header.frame_id = self.simulation.camera_optical_frame_id
        self._cam_info_msg.height = camera.height
        self._cam_info_msg.width = camera.width
        self._cam_info_msg.distortion_model = "plumb_bob"
        self._cam_info_msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        self._cam_info_msg.k = [camera.fx, 0.0, camera.cx, 0.0, camera.fy, camera.cy, 0.0, 0.0, 1.0]
        self._cam_info_msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self._cam_info_msg.p = [camera.fx, 0.0, camera.cx, 0.0, 0.0, camera.fy, camera.cy, 0.0, 0.0, 0.0, 1.0, 0.0]

    @property
    def domain(self) -> int:
        return self.robot.domain

    @property
    def namespace(self) -> str:
        return self.robot.namespace

    @property
    def metadata(self) -> RobotMetadata | None:
        return self.robot.metadata

    def set_kinematic_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        self.kin_cmd_vel = (float(vx), float(vy), float(wz))

    def set_kinematic_head(self, yaw: float, pitch: float) -> None:
        self.kin_head_yaw = float(np.clip(yaw, HEAD_YAW_LIMITS[0], HEAD_YAW_LIMITS[1]))
        self.kin_head_pitch = float(np.clip(pitch, HEAD_PITCH_LIMITS[0], HEAD_PITCH_LIMITS[1]))

    def set_pending_kick(self, vx: float, vy: float, vz: float) -> None:
        self._pending_kick = (float(vx), float(vy), float(vz))

    def get_camera_optical_from_base(self) -> tuple[np.ndarray, np.ndarray]:
        """Return (trans, rot_3x3) mapping points from base_link into ROS camera optical frame."""
        cam_id = self.robot.camera.id
        base_id = self.robot.base_body_id
        r_wb = self.data.xmat[base_id].reshape(3, 3)
        t_wb = self.data.xpos[base_id]
        r_w_opt = self.data.cam_xmat[cam_id].reshape(3, 3) @ _MUJOCO_CAM_TO_ROS_OPTICAL
        t_w_cam = self.data.cam_xpos[cam_id]
        r_opt_base = r_w_opt.T @ r_wb
        t_opt_base = r_w_opt.T @ (t_wb - t_w_cam)
        return t_opt_base, r_opt_base

    def _kinematic_cmd_vel_callback(self, msg: Twist) -> None:
        self.set_kinematic_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z)

    def _kinematic_head_callback(self, msg: Vector3) -> None:
        self.set_kinematic_head(msg.x, msg.y)

    def _kinematic_kick_callback(self, msg: Vector3) -> None:
        self.set_pending_kick(msg.x, msg.y, msg.z)

    def pop_pending_kick(self) -> tuple[float, float, float] | None:
        kick = self._pending_kick
        self._pending_kick = None
        return kick

    def joint_command_callback(self, command: JointCommand) -> None:
        if not command.joint_names:
            return
        for i, name in enumerate(command.joint_names):
            joint = self.robot.joints.get(name)
            if joint is None:
                continue
            kp = command.kp[i] if i < len(command.kp) and command.kp[i] > 0 else None
            kd = command.kd[i] if i < len(command.kd) and command.kd[i] > 0 else None
            joint.set_gains(kp, kd)
            joint.position = command.positions[i]

    def publish_ros_joint_states_event(self) -> None:
        js = self._js_msg
        js.header.stamp = self.simulation.time_message
        js.position = self.data.qpos[self._qpos_indices].tolist()
        js.velocity = self.data.qvel[self._dof_indices].tolist()
        js.effort = self.data.actuator_force[self._act_indices].tolist()
        self.node_publishers["joint_states"].publish(js)

    def publish_imu_event(self) -> None:
        imu = self._imu_msg
        imu.header.stamp = self.simulation.time_message

        acc = self._accel_sensor.noisy_data
        ax, ay, az = float(acc[0]), float(acc[1]), float(acc[2])
        if ax == 0.0 and ay == 0.0 and az == 0.0:
            az = 0.001
        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az

        gyro = self._gyro_sensor.noisy_data
        imu.angular_velocity.x = float(gyro[0])
        imu.angular_velocity.y = float(gyro[1])
        imu.angular_velocity.z = float(gyro[2])

        orient = self._orient_sensor.noisy_data
        imu.orientation.w = float(orient[0])
        imu.orientation.x = float(orient[1])
        imu.orientation.y = float(orient[2])
        imu.orientation.z = float(orient[3])
        self.node_publishers["imu"].publish(imu)

    def publish_ground_truth_event(self) -> None:
        """Publish the true pose of the robot's base link in the simulation world frame."""
        pose = PoseStamped()
        pose.header.stamp = self.simulation.time_message
        pose.header.frame_id = "world"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.data.xpos[self.robot.base_body_id]
        pose.pose.orientation.w, pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z = (
            self.data.xquat[self.robot.base_body_id]
        )
        self.node_publishers["ground_truth"].publish(pose)

    def publish_camera_event(self) -> None:
        stamp = self.simulation.time_message

        if self.simulation.camera_active:
            self._img_msg.header.stamp = stamp
            self._img_msg.data = self.robot.camera.render()
            self.node_publishers["camera_proc"].publish(self._img_msg)

        self._cam_info_msg.header.stamp = stamp
        self.node_publishers["camera_info"].publish(self._cam_info_msg)

    def simulator_push_callback(
        self, request: SimulatorPush.Request, response: SimulatorPush.Response
    ) -> SimulatorPush.Response:
        force_vector = np.array([request.force.x, request.force.y, request.force.z], dtype=float)
        if request.relative:
            rotation_matrix = np.zeros((3, 3), dtype=float)
            mujoco.mju_quat2Mat(rotation_matrix.reshape(9), self.data.xquat[self.robot.base_body_id])
            force_vector = rotation_matrix @ force_vector

        force = np.concatenate([force_vector, np.zeros(3, dtype=float)])
        self.data.xfrc_applied[self.robot.base_body_id] = force

        def apply_force() -> None:
            self.data.xfrc_applied[self.robot.base_body_id] = force
            if reset_event["end_time"] > self.simulation.time:
                return
            if np.all(self.data.xfrc_applied[self.robot.base_body_id] == force):
                self.data.xfrc_applied[self.robot.base_body_id] = np.zeros(6)
            self.simulation.early_events.remove(reset_event)

        reset_event = {"frequency": 1, "handler": apply_force, "end_time": self.simulation.time + 0.5}
        self.simulation.early_events.append(reset_event)
        return response or SimulatorPush.Response()
