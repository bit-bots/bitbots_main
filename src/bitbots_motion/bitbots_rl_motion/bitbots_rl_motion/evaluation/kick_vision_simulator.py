"""Full-system headless MuJoCo kick simulator coupled to the real ROS 2 vision, IPM, TF, and ball-filter stack.

Unlike `kick_simulator.py` (which feeds ground-truth MuJoCo ball coordinates directly to the kick
policy), `VisionKickSim` loads the textured `kid_field.xml` soccer world, renders the robot's
`head_camera` images at camera rate, and drives the actual ROS 2 perception pipeline in a
step-locked isolated local ROS domain:

  MuJoCo (`kid_field.xml`)
    -> `/clock`, `/joint_states`, `/imu/data`, `/zed/zed_node/rgb/image_rect_color`, `/zed/zed_node/rgb/camera_info`
    -> `robot_state_publisher` + `bitbots_extrinsic_calibration` + `humanoid_base_footprint` + `bitbots_odometry`
    -> `bitbots_vision` (actual C++ RF-DETR node) -> `/balls_in_image`
    -> `soccer_ipm` (actual IPM node) -> `/balls_relative`
    -> `bitbots_ball_filter` (actual ball filter) -> `/ball_position_relative_filtered`
    -> `KickPolicyRunner` (observing filtered ball transformed via TF2, matching `PiplusAmpKickNode`)
"""

from __future__ import annotations

import math
import os
import re
import signal
import subprocess
import tempfile
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import mujoco
import numpy as np
from transforms3d.euler import euler2quat, quat2euler
from transforms3d.quaternions import quat2mat

from bitbots_rl_motion.evaluation.kick_policy import KickPolicyConfig, KickPolicyRunner
from bitbots_rl_motion.evaluation.kick_simulator import (
    BALL_PARK_XY,
    BALL_RADIUS,
    MIN_LAUNCH_SPEED_FOR_ANGLE,
    BallRolloutSim,
    KickStanceSnapshot,
    _wrap_deg,
    _wrap_rad,
)
from bitbots_rl_motion.evaluation.policy import NonFinitePolicyError, WalkPolicyConfig, WalkPolicyRunner
from bitbots_rl_motion.evaluation.simulator import (
    ALLOWED_GROUND_CONTACT_BODIES,
    FallCriteria,
    NoiseConfig,
    StanceSettlingError,
    StanceSpec,
    load_animation_joint_positions_rad,
    resolve_robot_xml_path,
    resolve_walkready_animation_path,
)

HeadModeName = Literal["track_ball", "gt_track", "fixed"]

# ZED mini camera intrinsics mirrored from bitbots_mujoco_sim/camera.py.
CAMERA_WIDTH = 672
CAMERA_HEIGHT = 376
CAMERA_FX = 362.6533508300781
CAMERA_FY = 362.6533508300781
CAMERA_CX = (CAMERA_WIDTH - 1) / 2.0
CAMERA_CY = (CAMERA_HEIGHT - 1) / 2.0

# Joint limits of pi_plus head joints (rad), mirrored from pi_plus.xml.
HEAD_YAW_LIMITS = (-1.43, 1.43)
HEAD_PITCH_LIMITS = (-1.23, 1.01)

# Default ROS 2 joint order published by bitbots_mujoco_sim/robot.py.
ALL_ROBOT_JOINT_NAMES: tuple[str, ...] = (
    "head_yaw_joint",
    "head_pitch_joint",
    "r_shoulder_pitch_joint",
    "r_shoulder_roll_joint",
    "r_upper_arm_joint",
    "r_elbow_joint",
    "l_shoulder_pitch_joint",
    "l_shoulder_roll_joint",
    "l_upper_arm_joint",
    "l_elbow_joint",
    "r_hip_pitch_joint",
    "r_hip_roll_joint",
    "r_thigh_joint",
    "r_calf_joint",
    "r_ankle_pitch_joint",
    "r_ankle_roll_joint",
    "l_hip_pitch_joint",
    "l_hip_roll_joint",
    "l_thigh_joint",
    "l_calf_joint",
    "l_ankle_pitch_joint",
    "l_ankle_roll_joint",
)


def resolve_pkg_share(package_name: str, fallback_rel: str) -> Path:
    """Resolve a ROS 2 package share directory, falling back to the workspace source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory

        candidate = Path(get_package_share_directory(package_name))
        if candidate.is_dir():
            return candidate
    except Exception:
        pass
    workspace_candidate = Path(__file__).resolve().parents[5] / fallback_rel
    if workspace_candidate.is_dir():
        return workspace_candidate
    raise FileNotFoundError(f"Could not locate package '{package_name}' share directory or '{workspace_candidate}'.")


def resolve_kid_field_xml_path() -> Path:
    share = resolve_pkg_share("bitbots_mujoco_sim", "bitbots_simulation/bitbots_mujoco_sim")
    path = share / "xml" / "kid_field.xml"
    if not path.is_file():
        raise FileNotFoundError(f"kid_field.xml not found at {path}")
    return path


def resolve_default_vision_config_path() -> Path:
    share = resolve_pkg_share("bitbots_vision", "bitbots_vision")
    path = share / "config" / "visionparams.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"visionparams.yaml not found at {path}")
    return path


def resolve_default_ipm_config_path() -> Path:
    share = resolve_pkg_share("bitbots_ipm", "bitbots_misc/bitbots_ipm")
    path = share / "config" / "soccer_ipm.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"soccer_ipm.yaml not found at {path}")
    return path


def resolve_default_extrinsic_config_path() -> Path:
    share = resolve_pkg_share("bitbots_extrinsic_calibration", "bitbots_misc/bitbots_extrinsic_calibration")
    path = share / "config" / "default.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"extrinsic calibration default.yaml not found at {path}")
    return path


def resolve_default_odometry_config_path() -> Path:
    share = resolve_pkg_share("bitbots_odometry", "bitbots_navigation/bitbots_odometry")
    path = share / "config" / "odometry_config_default.yaml"
    if not path.is_file():
        raise FileNotFoundError(f"odometry_config_default.yaml not found at {path}")
    return path


def resolve_urdf_xacro_path() -> Path:
    share = resolve_pkg_share("piplus_description", "bitbots_robot/piplus_description")
    path = share / "urdf" / "pi_plus_22dof.urdf.xacro"
    if not path.is_file():
        raise FileNotFoundError(f"pi_plus_22dof.urdf.xacro not found at {path}")
    return path


@dataclass(frozen=True)
class VisionStackConfig:
    """Configuration for the real ROS 2 vision + IPM + ball-filter pipeline and head control."""

    world_xml_path: Path | None = None
    vision_config_path: Path | None = None
    ipm_config_path: Path | None = None
    extrinsic_config_path: Path | None = None
    odometry_config_path: Path | None = None
    ball_diameter: float | None = None
    ball_conf_threshold: float | None = None
    camera_period_steps: int = 3
    pre_kick_frames: int = 5
    head_mode: HeadModeName = "track_ball"
    head_yaw_rad: float = 0.0
    head_pitch_rad: float = 0.85
    head_max_speed_rad_s: float = 3.0
    abort_on_ball_loss: bool = True
    robot_spawn_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ros_domain_id: int | None = None
    rmw_implementation: str = "rmw_cyclonedds_cpp"
    frame_timeout_sec: float = 10.0

    def __post_init__(self) -> None:
        if self.camera_period_steps < 1:
            raise ValueError(f"camera_period_steps must be >= 1, got {self.camera_period_steps}.")
        if self.pre_kick_frames < 1:
            raise ValueError(f"pre_kick_frames must be >= 1, got {self.pre_kick_frames}.")
        if self.head_mode not in ("track_ball", "gt_track", "fixed"):
            raise ValueError(f"Unsupported head_mode '{self.head_mode}'.")
        if self.head_max_speed_rad_s <= 0.0:
            raise ValueError(f"head_max_speed_rad_s must be > 0, got {self.head_max_speed_rad_s}.")
        if self.ball_diameter is not None and self.ball_diameter <= 0.0:
            raise ValueError(f"ball_diameter must be > 0, got {self.ball_diameter}.")
        if self.ball_conf_threshold is not None and not (0.0 <= self.ball_conf_threshold <= 1.0):
            raise ValueError(f"ball_conf_threshold must be in [0, 1], got {self.ball_conf_threshold}.")
        if self.frame_timeout_sec <= 0.0:
            raise ValueError(f"frame_timeout_sec must be > 0, got {self.frame_timeout_sec}.")


@dataclass(frozen=True)
class VisionKickRolloutResult:
    """Outcome of a single full-system kick trial including vision, IPM, and ball-filter error metrics."""

    ball_pos_rel: tuple[float, float]
    kick_angle_deg: float
    kick_strength: float
    survived: bool
    fall_reason: str | None
    time_to_fall: float | None
    ball_contacted: bool
    kick_succeeded: bool
    time_to_contact: float | None
    peak_ball_speed: float
    peak_ball_speed_3d: float
    speed_error: float | None
    launch_angle_deg: float | None
    angle_error_deg: float | None
    ball_displacement: float
    ball_end_pos_rel: tuple[float, float]
    max_ball_height: float
    max_tilt_deg: float
    min_base_z: float
    duration_sec: float
    # End-to-end perception / IPM / filter metrics
    ball_acquired: bool
    kick_abort_reason: str | None
    ball_lost_during_kick: bool
    vision_frames: int
    vision_detections: int
    ipm_projections: int
    vision_detection_rate: float
    ipm_projection_rate: float
    pre_kick_error_m: float | None
    mean_ipm_error_m: float | None
    max_ipm_error_m: float | None
    mean_ipm_bias_x_m: float | None
    mean_ipm_bias_y_m: float | None
    mean_filter_error_m: float | None
    max_filter_error_m: float | None
    ball_rest_pos_rel: tuple[float, float] | None = None
    ball_rest_displacement: float | None = None
    perceived_ball_xy: tuple[float, float] | None = None


def _build_field_world_model(world_xml_path: Path, robot_xml_path: Path | None = None) -> mujoco.MjModel:
    """Compile `kid_field.xml` with absolute asset/include paths from a temporary file."""
    xml_dir = world_xml_path.parent.resolve()
    raw = world_xml_path.read_text(encoding="utf-8")
    substituted = raw.replace("{{NUM_ROBOTS}}", "1").replace("{{OFFSET}}", "6.0").replace("{{ROBOT_TYPE}}", "piplus")

    # Resolve relative assetdir, include files, and model files to absolute paths so a /tmp XML compiles cleanly.
    substituted = re.sub(
        r'assetdir="([^"]+)"',
        lambda m: f'assetdir="{(xml_dir / m.group(1)).resolve()}"',
        substituted,
    )

    def _resolve_file_attr(match: re.Match[str]) -> str:
        tag = match.group(1)
        rel = match.group(2)
        if tag == "model" and robot_xml_path is not None and rel.endswith("pi_plus.xml"):
            target = robot_xml_path.resolve()
        else:
            target = (xml_dir / rel).resolve()
        return f'<{tag} file="{target}"'

    substituted = re.sub(r'<(include|model)\s+file="([^"]+)"', _resolve_file_attr, substituted)

    with tempfile.NamedTemporaryFile(mode="w", suffix=".xml", prefix="bitbots_kick_vision_", delete=False) as tmp:
        tmp.write(substituted)
        tmp_path = Path(tmp.name)

    try:
        return mujoco.MjModel.from_xml_path(str(tmp_path))
    finally:
        tmp_path.unlink(missing_ok=True)


def _stamp_to_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _ns_to_time_msg(sim_time_ns: int) -> Any:
    from builtin_interfaces.msg import Time as TimeMsg

    msg = TimeMsg()
    msg.sec = int(sim_time_ns // 1_000_000_000)
    msg.nanosec = int(sim_time_ns % 1_000_000_000)
    return msg


def _compute_head_angles_for_target(
    camera_pos_world: np.ndarray,
    torso_pos_world: np.ndarray,
    torso_rot_world: np.ndarray,
    target_world: np.ndarray,
) -> tuple[float, float]:
    """Compute desired `(head_yaw, head_pitch)` in `torso_link` frame to point the camera at `target_world`."""
    # Vector from camera origin expressed in torso_link frame.
    rel_torso = torso_rot_world.T @ (target_world - camera_pos_world)
    dx = float(rel_torso[0])
    dy = float(rel_torso[1])
    dz = float(rel_torso[2])
    horiz = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx) if horiz > 1e-4 else 0.0
    # In pi_plus.xml, head_pitch_joint rotates around +Y (positive pitch tilts camera downward toward -Z).
    pitch = math.atan2(-dz, max(horiz, 1e-4))
    yaw = max(HEAD_YAW_LIMITS[0], min(HEAD_YAW_LIMITS[1], yaw))
    pitch = max(HEAD_PITCH_LIMITS[0], min(HEAD_PITCH_LIMITS[1], pitch))
    return yaw, pitch


def _slew_toward(current: float, target: float, max_delta: float) -> float:
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + math.copysign(max_delta, diff)


class _ManagedProcess:
    """Subprocess running in its own process group with bounded stderr capture."""

    def __init__(self, name: str, cmd: list[str], env: dict[str, str]) -> None:
        self.name = name
        self.cmd = cmd
        self._log_file = tempfile.NamedTemporaryFile(mode="w+", prefix=f"kick_vis_{name}_", suffix=".log", delete=False)
        self.log_path = Path(self._log_file.name)
        self.proc = subprocess.Popen(
            cmd,
            env=env,
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def poll(self) -> int | None:
        return self.proc.poll()

    def tail_log(self, max_lines: int = 25) -> str:
        self._log_file.flush()
        try:
            lines = self.log_path.read_text(encoding="utf-8", errors="replace").splitlines()
            return "\n".join(lines[-max_lines:])
        except OSError:
            return ""

    def stop(self) -> None:
        if self.proc.poll() is None:
            for sig, wait_s in ((signal.SIGINT, 2.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
                try:
                    os.killpg(self.proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.proc.wait(timeout=wait_s)
                    break
                except subprocess.TimeoutExpired:
                    continue
        self._log_file.close()
        self.log_path.unlink(missing_ok=True)


class VisionKickSim:
    """Headless MuJoCo + real ROS 2 vision/IPM/ball-filter harness for end-to-end kick evaluation.

    Use as a context manager (`with VisionKickSim(...) as sim:`) or call `close()` explicitly
    so all spawned ROS 2 perception subprocesses are cleanly terminated.
    """

    def __init__(
        self,
        kick_config: KickPolicyConfig,
        *,
        vision_config: VisionStackConfig | None = None,
        robot_xml_path: Path | None = None,
        fall_criteria: FallCriteria | None = None,
        noise_config: NoiseConfig | None = None,
        intra_op_threads: int = 1,
    ) -> None:
        self.kick_config = kick_config
        self.vision_config = vision_config or VisionStackConfig()
        self.robot_xml_path = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()
        self.world_xml_path = (self.vision_config.world_xml_path or resolve_kid_field_xml_path()).expanduser().resolve()
        self.fall_criteria = fall_criteria or FallCriteria()
        self.noise_config = noise_config or NoiseConfig()
        self._intra_op_threads = intra_op_threads

        self.model = _build_field_world_model(self.world_xml_path, self.robot_xml_path)
        self.data = mujoco.MjData(self.model)
        self._ball_rollout = BallRolloutSim()
        self.renderer = mujoco.Renderer(self.model, height=CAMERA_HEIGHT, width=CAMERA_WIDTH)
        self.policy = KickPolicyRunner(kick_config, intra_op_threads=intra_op_threads)

        self._default_gainprm = self.model.actuator_gainprm.copy()
        self._default_biasprm = self.model.actuator_biasprm.copy()

        ratio = kick_config.control_dt / self.model.opt.timestep
        n_substeps = round(ratio)
        if n_substeps < 1 or abs(ratio - n_substeps) > 1e-3:
            raise ValueError(
                f"control_dt ({kick_config.control_dt}) must be an integer multiple of "
                f"MuJoCo timestep ({self.model.opt.timestep})."
            )
        self.n_substeps = n_substeps

        # Resolve prefixed MuJoCo IDs in kid_field.xml (robot_<name>_0).
        self._ground_geom_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "pitch"))
        self._ball_geom_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ball"))
        self._ball_qpos_adr = int(self.model.joint("ball-root").qposadr[0])
        self._ball_qvel_adr = int(self.model.joint("ball-root").dofadr[0])
        self._base_qpos_adr = int(self.model.joint("robot_floating_base_joint_0").qposadr[0])
        self._base_qvel_adr = int(self.model.joint("robot_floating_base_joint_0").dofadr[0])
        self._camera_name = "robot_head_camera_0"
        self._camera_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, self._camera_name))
        if self._camera_id < 0:
            raise ValueError(f"MuJoCo camera '{self._camera_name}' not found in {self.world_xml_path}.")

        self._allowed_contact_body_ids = {
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"robot_{name}_0")
            for name in ALLOWED_GROUND_CONTACT_BODIES
            if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"robot_{name}_0") >= 0
        }

        anchor_name = (
            kick_config.amp_kick_params.anchor_frame if kick_config.amp_kick_params is not None else "torso_link"
        )
        self._anchor_frame = anchor_name
        self._distance_frame = (
            kick_config.amp_kick_params.distance_frame if kick_config.amp_kick_params is not None else "base_footprint"
        )
        anchor_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"robot_{anchor_name}_0"))
        if anchor_id < 0:
            raise ValueError(f"Kick anchor body 'robot_{anchor_name}_0' not found in {self.world_xml_path}.")
        self._anchor_body_id = anchor_id
        self._torso_body_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "robot_torso_link_0"))

        self._obs_qpos_adrs = [int(self.model.joint(f"robot_{n}_0").qposadr[0]) for n in kick_config.joint_names]
        self._obs_qvel_adrs = [int(self.model.joint(f"robot_{n}_0").dofadr[0]) for n in kick_config.joint_names]
        self._pub_actuator_ids = [
            int(self.model.actuator(f"robot_{n.removesuffix('_joint')}_0").id)
            for n in kick_config.published_joint_names
        ]

        # All 22 robot joints for publishing /joint_states to robot_state_publisher & base_footprint.
        self._all_joint_names: list[str] = []
        self._all_joint_qpos_adrs: list[int] = []
        self._all_joint_qvel_adrs: list[int] = []
        for jname in ALL_ROBOT_JOINT_NAMES:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"robot_{jname}_0")
            if jid >= 0:
                self._all_joint_names.append(jname)
                self._all_joint_qpos_adrs.append(int(self.model.jnt_qposadr[jid]))
                self._all_joint_qvel_adrs.append(int(self.model.jnt_dofadr[jid]))

        self._head_yaw_qpos_adr = int(self.model.joint("robot_head_yaw_joint_0").qposadr[0])
        self._head_pitch_qpos_adr = int(self.model.joint("robot_head_pitch_joint_0").qposadr[0])
        self._head_yaw_act_id = int(self.model.actuator("robot_head_yaw_0").id)
        self._head_pitch_act_id = int(self.model.actuator("robot_head_pitch_0").id)

        self._gyro_adr = int(self.model.sensor("robot_gyro_0").adr[0])
        self._acc_adr = int(self.model.sensor("robot_accelerometer_0").adr[0])
        self._ori_adr = int(self.model.sensor("robot_orientation_0").adr[0])
        self._l_foot_adr = int(self.model.sensor("robot_l_foot_pos_0").adr[0])
        self._r_foot_adr = int(self.model.sensor("robot_r_foot_pos_0").adr[0])

        self._apply_actuator_gains(
            self._pub_actuator_ids,
            [float(kick_config.kp[i]) for i in kick_config.publish_indices],
            [float(kick_config.kd[i]) for i in kick_config.publish_indices],
        )

        # ROS 2 stack handles (initialized lazily on start() / context entry).
        self._processes: list[_ManagedProcess] = []
        self._ros_context: Any = None
        self._executor: Any = None
        self._node: Any = None
        self._static_tf_broadcaster: Any = None
        self._tf_buffer: Any = None
        self._tf_listener: Any = None
        self._clock_pub: Any = None
        self._joint_pub: Any = None
        self._imu_pub: Any = None
        self._img_pub: Any = None
        self._cam_info_pub: Any = None
        self._reset_ball_filter_client: Any = None
        self._started = False
        self._sim_time_ns: int = 1_000_000_000  # Start at t=1.0s so TF lookbacks never underflow 0.

        # Latest ROS perception callbacks keyed by timestamp.
        self._balls_2d_by_ns: dict[int, Any] = {}
        self._balls_3d_by_ns: dict[int, Any] = {}
        self._latest_filtered_ball: Any = None
        self._latest_filtered_stamp_ns: int = -1
        self._vision_history_order: deque[int] = deque(maxlen=64)

    def __enter__(self) -> VisionKickSim:
        self.start()
        return self

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        self.close()

    def _ros_env(self) -> dict[str, str]:
        env = os.environ.copy()
        domain_id = (
            self.vision_config.ros_domain_id
            if self.vision_config.ros_domain_id is not None
            else (100 + (os.getpid() % 130))
        )
        env["ROS_DOMAIN_ID"] = str(domain_id)
        env["RMW_IMPLEMENTATION"] = self.vision_config.rmw_implementation
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        return env

    def _check_subprocesses_alive(self) -> None:
        for mp in self._processes:
            rc = mp.poll()
            if rc is not None:
                log_tail = mp.tail_log()
                raise RuntimeError(
                    f"Perception node '{mp.name}' exited unexpectedly with code {rc}.\n"
                    f"Command: {' '.join(mp.cmd)}\nLast log lines:\n{log_tail}"
                )

    def start(self) -> None:
        """Start the isolated ROS 2 perception stack (vision, IPM, ball filter, TF/odometry) and wait until ready."""
        if self._started:
            return

        env = self._ros_env()
        # Apply the same RMW / domain env in-process before initializing the isolated rclpy Context.
        os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
        os.environ["RMW_IMPLEMENTATION"] = env["RMW_IMPLEMENTATION"]
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = env["ROS_AUTOMATIC_DISCOVERY_RANGE"]

        import rclpy
        import tf2_geometry_msgs  # noqa: F401
        import tf2_ros
        from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
        from rclpy.context import Context
        from rclpy.duration import Duration
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
        from soccer_vision_2d_msgs.msg import BallArray as BallArray2D
        from soccer_vision_3d_msgs.msg import BallArray as BallArray3D
        from std_srvs.srv import Trigger

        active_rmw = rclpy.utilities.get_rmw_implementation_identifier()
        if active_rmw and active_rmw != env["RMW_IMPLEMENTATION"]:
            raise RuntimeError(
                f"rclpy was already loaded in this process with RMW '{active_rmw}', which conflicts with "
                f"requested RMW '{env['RMW_IMPLEMENTATION']}'. Set RMW_IMPLEMENTATION={env['RMW_IMPLEMENTATION']} "
                "before importing rclpy, or run measure_kick_system in a fresh process."
            )

        urdf_xacro = resolve_urdf_xacro_path()
        urdf_xml = subprocess.check_output(["xacro", str(urdf_xacro)], env=env, text=True)

        vision_yaml = (self.vision_config.vision_config_path or resolve_default_vision_config_path()).resolve()
        ipm_yaml = (self.vision_config.ipm_config_path or resolve_default_ipm_config_path()).resolve()
        extrinsic_yaml = (self.vision_config.extrinsic_config_path or resolve_default_extrinsic_config_path()).resolve()
        odom_yaml = (self.vision_config.odometry_config_path or resolve_default_odometry_config_path()).resolve()

        # Write URDF param file for robot_state_publisher so command-line args stay clean.
        rsp_param_file = tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", prefix="kick_vis_rsp_", delete=False)
        import yaml  # type: ignore[import-untyped]

        yaml.safe_dump(
            {
                "robot_state_publisher": {
                    "ros__parameters": {
                        "robot_description": urdf_xml,
                        "publish_frequency": 200.0,
                        "use_sim_time": True,
                    }
                }
            },
            rsp_param_file,
        )
        rsp_param_file.close()
        self._rsp_param_path = Path(rsp_param_file.name)

        vision_cmd = [
            "ros2",
            "run",
            "bitbots_vision",
            "vision",
            "--ros-args",
            "-r",
            "__node:=bitbots_vision",
            "--params-file",
            str(vision_yaml),
            "-p",
            "use_sim_time:=true",
            "-p",
            "components.ball_active:=true",
            "-p",
            "components.robot_active:=false",
            "-p",
            "components.goalpost_active:=false",
            "-p",
            "components.line_active:=false",
            "-p",
            "components.debug_active:=false",
        ]
        if self.vision_config.ball_conf_threshold is not None:
            vision_cmd.extend(["-p", f"rfdetr.ball_conf_threshold:={self.vision_config.ball_conf_threshold}"])

        ipm_cmd = [
            "ros2",
            "run",
            "soccer_ipm",
            "ipm",
            "--ros-args",
            "-r",
            "__node:=soccer_ipm",
            "-r",
            "camera_info:=/zed/zed_node/rgb/camera_info",
            "--params-file",
            str(ipm_yaml),
            "-p",
            "use_sim_time:=true",
        ]
        if self.vision_config.ball_diameter is not None:
            ipm_cmd.extend(["-p", f"balls.ball_diameter:={self.vision_config.ball_diameter}"])

        specs: list[tuple[str, list[str]]] = [
            (
                "robot_state_publisher",
                [
                    "ros2",
                    "run",
                    "robot_state_publisher",
                    "robot_state_publisher",
                    "--ros-args",
                    "--params-file",
                    str(self._rsp_param_path),
                ],
            ),
            (
                "base_footprint",
                [
                    "ros2",
                    "run",
                    "humanoid_base_footprint",
                    "base_footprint",
                    "--ros-args",
                    "-p",
                    "support_state_topics:=[walk_support_state]",
                    "-p",
                    "publish_frequency:=100.0",
                    "-p",
                    "use_sim_time:=true",
                ],
            ),
            (
                "motion_odometry",
                [
                    "ros2",
                    "run",
                    "bitbots_odometry",
                    "motion_odometry",
                    "--ros-args",
                    "-r",
                    "__node:=motion_odometry",
                    "--params-file",
                    str(odom_yaml),
                    "-p",
                    "base_link_frame:=base_link",
                    "-p",
                    "r_sole_frame:=r_sole",
                    "-p",
                    "l_sole_frame:=l_sole",
                    "-p",
                    "odom_frame:=odom",
                    "-p",
                    "use_sim_time:=true",
                ],
            ),
            ("bitbots_vision", vision_cmd),
            ("soccer_ipm", ipm_cmd),
            (
                "bitbots_ball_filter",
                [
                    "ros2",
                    "run",
                    "bitbots_ball_filter",
                    "ball_filter",
                    "--ros-args",
                    "-r",
                    "__node:=bitbots_ball_filter",
                    "-p",
                    "use_sim_time:=true",
                ],
            ),
        ]

        try:
            for name, cmd in specs:
                self._processes.append(_ManagedProcess(name, cmd, env))

            self._ros_context = Context()
            rclpy.init(context=self._ros_context)
            self._node = Node(
                "kick_vision_eval_bridge",
                context=self._ros_context,
                parameter_overrides=[Parameter("use_sim_time", value=True)],
            )
            self._executor = SingleThreadedExecutor(context=self._ros_context)
            self._executor.add_node(self._node)
            self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self._node, spin_thread=False)

            # Publish extrinsic camera and IMU calibration static transforms matching bitbots_extrinsic_calibration.
            extrinsic_data = yaml.safe_load(extrinsic_yaml.read_text(encoding="utf-8")) or {}

            def _make_static_tf(section: str, parent: str, child: str) -> TransformStamped:
                params = extrinsic_data.get(section, {}).get("ros__parameters", {})
                ox = float(params.get("offset_x", 0.0))
                oy = float(params.get("offset_y", 0.0))
                oz = float(params.get("offset_z", 0.0))
                qw, qx, qy, qz = euler2quat(ox, oy, oz, axes="sxyz")
                t = TransformStamped()
                t.header.stamp = _ns_to_time_msg(0)
                t.header.frame_id = parent
                t.child_frame_id = child
                t.transform.rotation.w = float(qw)
                t.transform.rotation.x = float(qx)
                t.transform.rotation.y = float(qy)
                t.transform.rotation.z = float(qz)
                return t

            self._static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self._node)
            self._static_tf_broadcaster.sendTransform(
                [
                    _make_static_tf(
                        "/bitbots_extrinsic_camera_calibration",
                        "camera_optical_frame_left_uncalibrated",
                        "zed_left_camera_optical_frame",
                    ),
                    _make_static_tf(
                        "/bitbots_extrinsic_imu_calibration",
                        "imu_frame_uncalibrated",
                        "imu_frame",
                    ),
                ]
            )

            self._clock_pub = self._node.create_publisher(Clock, "/clock", 10)
            self._joint_pub = self._node.create_publisher(JointState, "/joint_states", 10)
            self._imu_pub = self._node.create_publisher(Imu, "/imu/data", 10)
            self._img_pub = self._node.create_publisher(Image, "/zed/zed_node/rgb/image_rect_color", 5)
            self._cam_info_pub = self._node.create_publisher(CameraInfo, "/zed/zed_node/rgb/camera_info", 5)
            self._reset_ball_filter_client = self._node.create_client(Trigger, "/ball_filter_reset")

            def _on_balls_2d(msg: BallArray2D) -> None:
                ns = _stamp_to_ns(msg.header.stamp)
                self._balls_2d_by_ns[ns] = msg
                self._vision_history_order.append(ns)
                while len(self._balls_2d_by_ns) > 64:
                    oldest = min(self._balls_2d_by_ns)
                    self._balls_2d_by_ns.pop(oldest, None)

            def _on_balls_3d(msg: BallArray3D) -> None:
                ns = _stamp_to_ns(msg.header.stamp)
                self._balls_3d_by_ns[ns] = msg
                while len(self._balls_3d_by_ns) > 64:
                    oldest = min(self._balls_3d_by_ns)
                    self._balls_3d_by_ns.pop(oldest, None)

            def _on_filtered_ball(msg: PoseWithCovarianceStamped) -> None:
                self._latest_filtered_ball = msg
                self._latest_filtered_stamp_ns = _stamp_to_ns(msg.header.stamp)

            self._node.create_subscription(BallArray2D, "/balls_in_image", _on_balls_2d, 10)
            self._node.create_subscription(BallArray3D, "/balls_relative", _on_balls_3d, 10)
            self._node.create_subscription(
                PoseWithCovarianceStamped, "/ball_position_relative_filtered", _on_filtered_ball, 10
            )

            self._wait_for_stack_ready(timeout_sec=30.0)
            self._started = True
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        """Shut down the ROS bridge node and all spawned perception subprocesses cleanly."""
        self._started = False
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
            self._executor = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
        if self._ros_context is not None:
            try:
                import rclpy

                rclpy.shutdown(context=self._ros_context)
            except Exception:
                pass
            self._ros_context = None
        for mp in reversed(self._processes):
            mp.stop()
        self._processes.clear()
        if hasattr(self, "_rsp_param_path"):
            self._rsp_param_path.unlink(missing_ok=True)

    def _spin_once(self, timeout_sec: float = 0.005) -> None:
        self._executor.spin_once(timeout_sec=timeout_sec)

    def _wait_for_stack_ready(self, timeout_sec: float) -> None:
        """Wait until vision, IPM, ball_filter, and the full TF chain (odom -> camera optical frame) are live."""
        from rclpy.time import Time as RclTime

        # Reset robot to a clean standing pose so joint_states & imu are valid during startup.
        self._reset_to_pose(load_animation_joint_positions_rad(resolve_walkready_animation_path()))
        rng = np.random.default_rng(self.noise_config.seed)

        deadline = time.perf_counter() + timeout_sec
        tf_ready = False
        last_tf_err = "not checked"
        while time.perf_counter() < deadline:
            self._check_subprocesses_alive()
            self._sim_time_ns += 40_000_000  # +40 ms (> 33 ms base_footprint timer)
            self._publish_clock_and_sensors(rng)
            self._publish_camera_info_only()
            for _ in range(8):
                self._spin_once(0.01)

            subs_ok = (
                self._img_pub.get_subscription_count() >= 1
                and self._cam_info_pub.get_subscription_count() >= 2  # soccer_ipm + ball_filter
                and self._joint_pub.get_subscription_count() >= 1  # robot_state_publisher
                and self._reset_ball_filter_client.service_is_ready()
            )
            if subs_ok:
                try:
                    self._tf_buffer.lookup_transform("odom", "zed_left_camera_optical_frame", RclTime())
                    self._tf_buffer.lookup_transform("odom", self._anchor_frame, RclTime())
                    self._tf_buffer.lookup_transform("base_footprint", "zed_left_camera_optical_frame", RclTime())
                    tf_ready = True
                    break
                except Exception as exc:
                    last_tf_err = f"{type(exc).__name__}: {exc}"

        if not tf_ready:
            details = "\n".join(f"--- {mp.name} ---\n{mp.tail_log(12)}" for mp in self._processes)
            raise RuntimeError(
                f"Timed out after {timeout_sec:.1f}s waiting for ROS 2 vision/IPM/TF stack to become ready "
                f"(img_subs={self._img_pub.get_subscription_count()}, "
                f"cam_info_subs={self._cam_info_pub.get_subscription_count()}, "
                f"joint_subs={self._joint_pub.get_subscription_count()}, "
                f"reset_ready={self._reset_ball_filter_client.service_is_ready()}, "
                f"last_tf_err={last_tf_err}).\n{details}"
            )

        # Warm up 1 vision+IPM frame so GPU WebGPU pipelines compile before timing any scenario.
        self._process_camera_frame(rng)

    def _apply_actuator_gains(self, actuator_ids: list[int], kps: list[float], kds: list[float]) -> None:
        self.model.actuator_gainprm[:] = self._default_gainprm
        self.model.actuator_biasprm[:] = self._default_biasprm
        for aid, kp, kd in zip(actuator_ids, kps, kds):
            if kp > 0.0:
                self.model.actuator_gainprm[aid, 0] = kp
                self.model.actuator_biasprm[aid, 1] = -kp
            if kd > 0.0:
                self.model.actuator_biasprm[aid, 2] = -kd

    def _resolve_stance_joint_positions(self, stance: StanceSpec) -> dict[str, float]:
        if stance.name == "walkready":
            positions = load_animation_joint_positions_rad(resolve_walkready_animation_path())
        elif stance.name == "policy_walkready":
            positions = load_animation_joint_positions_rad(resolve_walkready_animation_path())
            cfg = self.kick_config
            robot_pose = cfg.walkready_state * cfg.joint_signs
            for name, angle in zip(cfg.joint_names, robot_pose):
                positions[name] = float(angle)
        else:
            anim_path = Path(stance.name)
            if anim_path.is_file():
                positions = load_animation_joint_positions_rad(anim_path)
            elif stance.joint_positions_rad is not None:
                positions = {}
            else:
                raise ValueError(
                    f"Unknown stance '{stance.name}'. Expected 'walkready', 'policy_walkready', "
                    f"a path to an animation JSON file, or explicit joint_positions_rad."
                )

        if stance.joint_positions_rad is not None:
            positions.update(stance.joint_positions_rad)
        return positions

    def _reset_to_pose(self, joint_positions_rad: dict[str, float]) -> None:
        mujoco.mj_resetData(self.model, self.data)
        sx, sy, syaw = self.vision_config.robot_spawn_pose
        qw, qx, qy, qz = euler2quat(0.0, 0.0, syaw, axes="sxyz")
        self.data.qpos[self._base_qpos_adr : self._base_qpos_adr + 3] = [sx, sy, 0.4]
        self.data.qpos[self._base_qpos_adr + 3 : self._base_qpos_adr + 7] = [qw, qx, qy, qz]
        self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 7] = [
            BALL_PARK_XY[0],
            BALL_PARK_XY[1],
            BALL_RADIUS,
            1.0,
            0.0,
            0.0,
            0.0,
        ]
        self.data.qvel[:] = 0.0

        for joint_name, angle in joint_positions_rad.items():
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"robot_{joint_name}_0")
            if jid < 0:
                continue
            self.data.qpos[int(self.model.jnt_qposadr[jid])] = angle
            aid = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"robot_{joint_name.removesuffix('_joint')}_0"
            )
            if aid >= 0:
                self.data.ctrl[aid] = angle

        # Initialize head pitch downward so the ball area is visible right away.
        self.data.qpos[self._head_yaw_qpos_adr] = self.vision_config.head_yaw_rad
        self.data.qpos[self._head_pitch_qpos_adr] = self.vision_config.head_pitch_rad
        self.data.ctrl[self._head_yaw_act_id] = self.vision_config.head_yaw_rad
        self.data.ctrl[self._head_pitch_act_id] = self.vision_config.head_pitch_rad

        mujoco.mj_forward(self.model, self.data)
        l_foot_z = float(self.data.sensordata[self._l_foot_adr + 2])
        r_foot_z = float(self.data.sensordata[self._r_foot_adr + 2])
        self.data.qpos[self._base_qpos_adr + 2] -= min(l_foot_z, r_foot_z)
        mujoco.mj_forward(self.model, self.data)

    def _read_imu(self, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
        raw_gyro = self.data.sensordata[self._gyro_adr : self._gyro_adr + 3].copy()
        raw_acc = self.data.sensordata[self._acc_adr : self._acc_adr + 3].copy()
        true_quat = self.data.sensordata[self._ori_adr : self._ori_adr + 4].copy()

        true_rot = quat2mat(true_quat)
        true_grav = (true_rot.T @ np.array([0.0, 0.0, -1.0], dtype=np.float64)).astype(np.float32)
        true_tilt_deg = math.degrees(math.acos(float(np.clip(-true_grav[2], -1.0, 1.0))))

        if self.noise_config.gyro_gaussian_stddev > 0.0:
            gyro = (raw_gyro + rng.normal(scale=self.noise_config.gyro_gaussian_stddev, size=3)).astype(np.float32)
        else:
            gyro = raw_gyro.astype(np.float32)

        if self.noise_config.orientation_gaussian_stddev > 0.0:
            noisy_q = true_quat + rng.normal(scale=self.noise_config.orientation_gaussian_stddev, size=4)
            norm = float(np.linalg.norm(noisy_q))
            if norm > 0.0:
                noisy_q = noisy_q / norm
                gravity = (quat2mat(noisy_q).T @ np.array([0.0, 0.0, -1.0], dtype=np.float64)).astype(np.float32)
                pub_quat = noisy_q
            else:
                gravity = true_grav
                pub_quat = true_quat
        else:
            gravity = true_grav
            pub_quat = true_quat

        return gyro, gravity, pub_quat, raw_acc, true_tilt_deg

    def _has_non_foot_ground_contact(self) -> bool:
        for idx in range(int(self.data.ncon)):
            contact = self.data.contact[idx]
            g1, g2 = int(contact.geom1), int(contact.geom2)
            if g1 == self._ground_geom_id:
                other_geom = g2
            elif g2 == self._ground_geom_id:
                other_geom = g1
            else:
                continue
            if other_geom == self._ball_geom_id:
                continue
            body_id = int(self.model.geom_bodyid[other_geom])
            if body_id not in self._allowed_contact_body_ids:
                return True
        return False

    def _has_robot_ball_contact(self) -> bool:
        for idx in range(int(self.data.ncon)):
            contact = self.data.contact[idx]
            g1, g2 = int(contact.geom1), int(contact.geom2)
            if (g1 == self._ball_geom_id and g2 != self._ground_geom_id) or (
                g2 == self._ball_geom_id and g1 != self._ground_geom_id
            ):
                return True
        return False

    def _check_fall(self, tilt_deg: float) -> str | None:
        if not (np.all(np.isfinite(self.data.qpos)) and np.all(np.isfinite(self.data.qvel))):
            return "non_finite"
        if tilt_deg > self.fall_criteria.max_tilt_deg:
            return "tilt"
        if float(self.data.qpos[self._base_qpos_adr + 2]) < self.fall_criteria.min_base_height:
            return "height"
        if self.fall_criteria.detect_non_foot_contact and self._has_non_foot_ground_contact():
            return "body_contact"
        return None

    def _publish_clock_and_sensors(
        self,
        rng: np.random.Generator,
        imu_sample: tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float] | None = None,
    ) -> None:
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu, JointState

        stamp = _ns_to_time_msg(self._sim_time_ns)

        clk = Clock()
        clk.clock = stamp
        self._clock_pub.publish(clk)

        js = JointState()
        js.header.stamp = stamp
        js.name = list(self._all_joint_names)
        js.position = [float(self.data.qpos[a]) for a in self._all_joint_qpos_adrs]
        js.velocity = [float(self.data.qvel[a]) for a in self._all_joint_qvel_adrs]
        js.effort = [0.0] * len(self._all_joint_names)
        self._joint_pub.publish(js)

        gyro, _, pub_quat, raw_acc, _ = imu_sample if imu_sample is not None else self._read_imu(rng)
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "imu_frame"
        ax, ay, az = float(raw_acc[0]), float(raw_acc[1]), float(raw_acc[2])
        if ax == 0.0 and ay == 0.0 and az == 0.0:
            az = 0.001
        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az
        imu.angular_velocity.x = float(gyro[0])
        imu.angular_velocity.y = float(gyro[1])
        imu.angular_velocity.z = float(gyro[2])
        imu.orientation.w = float(pub_quat[0])
        imu.orientation.x = float(pub_quat[1])
        imu.orientation.y = float(pub_quat[2])
        imu.orientation.z = float(pub_quat[3])
        self._imu_pub.publish(imu)

    def _make_camera_info_msg(self, stamp: Any) -> Any:
        from sensor_msgs.msg import CameraInfo

        cam_info = CameraInfo()
        cam_info.header.stamp = stamp
        cam_info.header.frame_id = "zed_left_camera_optical_frame"
        cam_info.height = CAMERA_HEIGHT
        cam_info.width = CAMERA_WIDTH
        cam_info.distortion_model = "plumb_bob"
        cam_info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        cam_info.k = [CAMERA_FX, 0.0, CAMERA_CX, 0.0, CAMERA_FY, CAMERA_CY, 0.0, 0.0, 1.0]
        cam_info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        cam_info.p = [CAMERA_FX, 0.0, CAMERA_CX, 0.0, 0.0, CAMERA_FY, CAMERA_CY, 0.0, 0.0, 0.0, 1.0, 0.0]
        return cam_info

    def _publish_camera_info_only(self) -> None:
        self._cam_info_pub.publish(self._make_camera_info_msg(_ns_to_time_msg(self._sim_time_ns)))

    def _wait_for_tf_at(
        self,
        target_ns: int,
        rng: np.random.Generator,
        imu_sample: tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float] | None = None,
        timeout_sec: float = 2.0,
    ) -> bool:
        """Advance sim clock in small ticks until both TF chains cover `target_ns`."""
        from rclpy.time import Time as RclTime

        target_time = RclTime(nanoseconds=target_ns)
        deadline = time.perf_counter() + timeout_sec
        last_bump = time.perf_counter()
        # Tick +12 ms once immediately so 100 Hz base_footprint (10 ms) and 200 Hz motion_odometry (5 ms) fire
        # right away with the current pose and bracket `target_ns` for TF interpolation.
        self._spin_once(0.004)
        self._sim_time_ns += 12_000_000
        self._publish_clock_and_sensors(rng, imu_sample=imu_sample)
        while time.perf_counter() < deadline:
            self._check_subprocesses_alive()
            self._spin_once(0.003)
            try:
                self._tf_buffer.lookup_transform("base_footprint", "zed_left_camera_optical_frame", target_time)
                self._tf_buffer.lookup_transform("odom", "base_footprint", target_time)
                return True
            except Exception:
                now = time.perf_counter()
                if now - last_bump >= 0.015:
                    self._sim_time_ns += 12_000_000
                    self._publish_clock_and_sensors(rng, imu_sample=imu_sample)
                    last_bump = now
        return False

    def _reset_ball_filter(self, rng: np.random.Generator) -> None:
        from std_srvs.srv import Trigger

        self._latest_filtered_ball = None
        self._latest_filtered_stamp_ns = -1
        future = self._reset_ball_filter_client.call_async(Trigger.Request())
        deadline = time.perf_counter() + 5.0
        while not future.done() and time.perf_counter() < deadline:
            self._check_subprocesses_alive()
            self._spin_once(0.005)
        if not future.done():
            raise RuntimeError("Timed out calling /ball_filter_reset service.")
        # Flush TF/odometry with the restored robot pose so the full TF chain reflects the reset before imaging.
        self._sim_time_ns += 20_000_000
        reset_ns = self._sim_time_ns
        self._publish_clock_and_sensors(rng)
        self._wait_for_tf_at(reset_ns, rng, timeout_sec=2.0)

    def _process_camera_frame(
        self,
        rng: np.random.Generator,
        imu_sample: tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float] | None = None,
    ) -> tuple[Any, Any]:
        """Render camera image, publish at current sim time, and wait for vision + IPM + ball_filter to process it."""
        from sensor_msgs.msg import Image

        # Publish pose at `frame_ns`, then tick sim clock past `frame_ns` so sim-time timers publish TF covering it.
        frame_ns = self._sim_time_ns
        frame_stamp = _ns_to_time_msg(frame_ns)
        self._publish_clock_and_sensors(rng, imu_sample=imu_sample)
        tf_ready = self._wait_for_tf_at(frame_ns, rng, imu_sample=imu_sample, timeout_sec=2.0)

        # Render BGRA8 image matching bitbots_mujoco_sim/camera.py.
        self.renderer.update_scene(self.data, camera=self._camera_name)
        rgb = self.renderer.render()
        bgra = np.empty((CAMERA_HEIGHT, CAMERA_WIDTH, 4), dtype=np.uint8)
        bgra[:, :, 0] = rgb[:, :, 2]
        bgra[:, :, 1] = rgb[:, :, 1]
        bgra[:, :, 2] = rgb[:, :, 0]
        bgra[:, :, 3] = 255

        img = Image()
        img.header.stamp = frame_stamp
        img.header.frame_id = "zed_left_camera_optical_frame"
        img.encoding = "bgra8"
        img.height = CAMERA_HEIGHT
        img.width = CAMERA_WIDTH
        img.step = 4 * CAMERA_WIDTH
        img.data = bgra.tobytes()

        self._balls_2d_by_ns.pop(frame_ns, None)
        self._balls_3d_by_ns.pop(frame_ns, None)
        self._cam_info_pub.publish(self._make_camera_info_msg(frame_stamp))
        self._img_pub.publish(img)

        # Wait synchronously for BOTH bitbots_vision (/balls_in_image) and soccer_ipm (/balls_relative) on this frame.
        deadline = time.perf_counter() + self.vision_config.frame_timeout_sec
        while time.perf_counter() < deadline:
            self._check_subprocesses_alive()
            self._spin_once(0.004)
            if frame_ns in self._balls_2d_by_ns and frame_ns in self._balls_3d_by_ns:
                break
        else:
            logs = "\n".join(
                f"--- {mp.name} ---\n{mp.tail_log(10)}"
                for mp in self._processes
                if mp.name in ("soccer_ipm", "base_footprint", "motion_odometry", "bitbots_vision")
            )
            raise TimeoutError(
                f"Timed out after {self.vision_config.frame_timeout_sec:.1f}s waiting for vision/IPM output "
                f"(got_2d={frame_ns in self._balls_2d_by_ns}, got_3d={frame_ns in self._balls_3d_by_ns}, "
                f"tf_ready={tf_ready}).\n{logs}"
            )

        # Tick the clock (+20 ms > 1/62 Hz ball_filter timer) so ball_filter processes /balls_relative and publishes.
        prev_filt_ns = self._latest_filtered_stamp_ns
        self._sim_time_ns += 20_000_000
        self._publish_clock_and_sensors(rng, imu_sample=imu_sample)
        filt_deadline = time.perf_counter() + 1.0
        last_filt_bump = time.perf_counter()
        while time.perf_counter() < filt_deadline:
            self._spin_once(0.002)
            if self._latest_filtered_stamp_ns > prev_filt_ns and self._latest_filtered_stamp_ns >= frame_ns:
                break
            now = time.perf_counter()
            if now - last_filt_bump >= 0.020:
                self._sim_time_ns += 20_000_000
                self._publish_clock_and_sensors(rng, imu_sample=imu_sample)
                last_filt_bump = now

        return self._balls_2d_by_ns[frame_ns], self._balls_3d_by_ns[frame_ns]

    def _query_filtered_ball(self) -> tuple[bool, np.ndarray | None, tuple[float, float] | None]:
        """Mirror `BallHandler`: return `(is_available, pos_in_anchor_frame, xy_in_distance_frame)`."""
        from rclpy.time import Time as RclTime
        from tf2_geometry_msgs import PointStamped

        msg = self._latest_filtered_ball
        if msg is None:
            return False, None, None

        amp = self.kick_config.amp_kick_params
        timeout_s = amp.ball_timeout if amp is not None else 0.5
        max_cov = amp.ball_max_covariance if amp is not None else 2.0

        age_s = (self._sim_time_ns - _stamp_to_ns(msg.header.stamp)) / 1e9
        cov = msg.pose.covariance
        available = (0.0 <= age_s <= timeout_s) and bool(cov[0] < max_cov and cov[7] < max_cov)
        if not available:
            return False, None, None

        pt = PointStamped()
        pt.header.frame_id = msg.header.frame_id
        pt.header.stamp = RclTime().to_msg()
        pt.point = msg.pose.pose.position
        try:
            pt_anchor = self._tf_buffer.transform(pt, self._anchor_frame)
            pt_dist = self._tf_buffer.transform(pt, self._distance_frame)
        except Exception:
            return False, None, None

        pos_anchor = np.array([pt_anchor.point.x, pt_anchor.point.y, pt_anchor.point.z], dtype=np.float32)
        xy_dist = (float(pt_dist.point.x), float(pt_dist.point.y))
        return True, pos_anchor, xy_dist

    def _update_head_target(
        self,
        dt: float,
        ball_world: np.ndarray,
        filtered_ball_anchor: np.ndarray | None,
    ) -> None:
        if self.vision_config.head_mode == "fixed":
            target_yaw = self.vision_config.head_yaw_rad
            target_pitch = self.vision_config.head_pitch_rad
        elif self.vision_config.head_mode == "gt_track":
            cam_pos = self.data.cam_xpos[self._camera_id]
            torso_pos = self.data.xpos[self._torso_body_id]
            torso_rot = self.data.xmat[self._torso_body_id].reshape(3, 3)
            target_yaw, target_pitch = _compute_head_angles_for_target(cam_pos, torso_pos, torso_rot, ball_world)
        else:
            # track_ball: track perceived ball once available; otherwise hold current gaze.
            if filtered_ball_anchor is not None:
                anchor_pos = self.data.xpos[self._anchor_body_id]
                anchor_rot = self.data.xmat[self._anchor_body_id].reshape(3, 3)
                perceived_world = anchor_pos + anchor_rot @ filtered_ball_anchor.astype(np.float64)
                cam_pos = self.data.cam_xpos[self._camera_id]
                torso_pos = self.data.xpos[self._torso_body_id]
                torso_rot = self.data.xmat[self._torso_body_id].reshape(3, 3)
                target_yaw, target_pitch = _compute_head_angles_for_target(
                    cam_pos, torso_pos, torso_rot, perceived_world
                )
            else:
                target_yaw = float(self.data.ctrl[self._head_yaw_act_id])
                target_pitch = float(self.data.ctrl[self._head_pitch_act_id])

        max_step = self.vision_config.head_max_speed_rad_s * dt
        cur_yaw = float(self.data.ctrl[self._head_yaw_act_id])
        cur_pitch = float(self.data.ctrl[self._head_pitch_act_id])
        self.data.ctrl[self._head_yaw_act_id] = _slew_toward(cur_yaw, target_yaw, max_step)
        self.data.ctrl[self._head_pitch_act_id] = _slew_toward(cur_pitch, target_pitch, max_step)

    def prepare_stance(
        self,
        stance: StanceSpec,
        settle_walk_config: WalkPolicyConfig | None = None,
        seed: int | None = None,
    ) -> KickStanceSnapshot:
        """Prepare the starting robot stance on `kid_field.xml` (optionally settling with a walk policy)."""
        joint_positions = self._resolve_stance_joint_positions(stance)
        self._reset_to_pose(joint_positions)

        rng = np.random.default_rng(self.noise_config.seed if seed is None else seed)
        dt = self.kick_config.control_dt

        if stance.hold_duration > 0.0:
            self.model.actuator_gainprm[:] = self._default_gainprm
            self.model.actuator_biasprm[:] = self._default_biasprm
            hold_steps = round(stance.hold_duration / dt)
            for step_idx in range(hold_steps):
                _, _, _, _, tilt_deg = self._read_imu(rng)
                fall_reason = self._check_fall(tilt_deg)
                if fall_reason is not None:
                    raise StanceSettlingError(
                        f"Robot fell during static hold of stance '{stance.name}' at t={step_idx * dt:.2f}s "
                        f"(reason={fall_reason}, tilt={tilt_deg:.1f} deg)."
                    )
                for _ in range(self.n_substeps):
                    mujoco.mj_step(self.model, self.data)

        settle_walk_model_name: str | None = None
        if stance.settle_duration > 0.0 and settle_walk_config is not None:
            walk_runner = WalkPolicyRunner(settle_walk_config, intra_op_threads=self._intra_op_threads)
            walk_qpos_adrs = [int(self.model.joint(f"robot_{n}_0").qposadr[0]) for n in settle_walk_config.joint_names]
            walk_qvel_adrs = [int(self.model.joint(f"robot_{n}_0").dofadr[0]) for n in settle_walk_config.joint_names]
            walk_act_ids = [
                int(self.model.actuator(f"robot_{n.removesuffix('_joint')}_0").id)
                for n in settle_walk_config.published_joint_names
            ]
            self._apply_actuator_gains(
                walk_act_ids,
                [float(settle_walk_config.kp[i]) for i in settle_walk_config.publish_indices],
                [float(settle_walk_config.kd[i]) for i in settle_walk_config.publish_indices],
            )
            walk_dt = settle_walk_config.control_dt
            walk_substeps = max(1, round(walk_dt / self.model.opt.timestep))
            settle_steps = round(stance.settle_duration / walk_dt)
            settle_walk_model_name = settle_walk_config.model_path.name

            for step_idx in range(settle_steps):
                gyro, gravity, _, _, tilt_deg = self._read_imu(rng)
                fall_reason = self._check_fall(tilt_deg)
                if fall_reason is not None:
                    raise StanceSettlingError(
                        f"Robot fell while settling stance '{stance.name}' with '{settle_walk_model_name}' "
                        f"at t={step_idx * walk_dt:.2f}s (reason={fall_reason}, tilt={tilt_deg:.1f} deg)."
                    )
                qpos = np.array([self.data.qpos[a] for a in walk_qpos_adrs], dtype=np.float32)
                qvel = np.array([self.data.qvel[a] for a in walk_qvel_adrs], dtype=np.float32)
                try:
                    targets = walk_runner.step(
                        gyro=gyro,
                        gravity=gravity,
                        joint_pos=qpos,
                        joint_vel=qvel,
                        cmd_vel=stance.settle_cmd_vel,
                        stop_signal=stance.settle_stop_signal,
                    )
                except NonFinitePolicyError as exc:
                    raise StanceSettlingError(
                        f"Walk policy diverged while settling stance '{stance.name}' at t={step_idx * walk_dt:.2f}s: {exc}"
                    ) from exc
                for aid, target in zip(walk_act_ids, targets):
                    self.data.ctrl[aid] = float(target)
                for _ in range(walk_substeps):
                    mujoco.mj_step(self.model, self.data)

        self._apply_actuator_gains(
            self._pub_actuator_ids,
            [float(self.kick_config.kp[i]) for i in self.kick_config.publish_indices],
            [float(self.kick_config.kd[i]) for i in self.kick_config.publish_indices],
        )

        _, _, true_quat, _, end_tilt_deg = self._read_imu(rng)
        fall_reason = self._check_fall(end_tilt_deg)
        if fall_reason is not None:
            raise StanceSettlingError(
                f"Robot ended stance preparation '{stance.name}' in a fallen state "
                f"(reason={fall_reason}, tilt={end_tilt_deg:.1f} deg)."
            )

        _, _, settled_yaw = quat2euler(true_quat, axes="sxyz")
        return KickStanceSnapshot(
            qpos=self.data.qpos.copy(),
            qvel=self.data.qvel.copy(),
            ctrl=self.data.ctrl.copy(),
            stance_name=stance.name,
            settle_duration=stance.settle_duration if settle_walk_config is not None else 0.0,
            settle_walk_model=settle_walk_model_name,
            settled_robot_xy=(
                float(self.data.qpos[self._base_qpos_adr]),
                float(self.data.qpos[self._base_qpos_adr + 1]),
            ),
            settled_robot_yaw=float(settled_yaw),
            settled_base_z=float(self.data.qpos[self._base_qpos_adr + 2]),
            settled_tilt_deg=end_tilt_deg,
        )

    def _true_ball_frames(self) -> tuple[np.ndarray, tuple[float, float]]:
        ball_w = self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 3]
        a_pos = self.data.xpos[self._anchor_body_id]
        a_mat = self.data.xmat[self._anchor_body_id].reshape(3, 3)
        true_anchor = (a_mat.T @ (ball_w - a_pos)).astype(np.float32)

        true_q = self.data.sensordata[self._ori_adr : self._ori_adr + 4]
        _, _, cur_yaw = quat2euler(true_q, axes="sxyz")
        dx_w = float(ball_w[0] - self.data.qpos[self._base_qpos_adr])
        dy_w = float(ball_w[1] - self.data.qpos[self._base_qpos_adr + 1])
        cy, sy = math.cos(cur_yaw), math.sin(cur_yaw)
        true_fp = (cy * dx_w + sy * dy_w, -sy * dx_w + cy * dy_w)
        return true_anchor, true_fp

    def _record_perception_frame(
        self,
        rng: np.random.Generator,
        counters: list[int],
        ipm_errors: list[float],
        ipm_bias_x: list[float],
        ipm_bias_y: list[float],
        filter_errors: list[float],
        imu_sample: tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float] | None = None,
    ) -> tuple[bool, np.ndarray | None, tuple[float, float] | None]:
        balls_2d, balls_3d = self._process_camera_frame(rng, imu_sample=imu_sample)
        counters[0] += 1  # vision_frames
        if balls_2d.balls:
            counters[1] += 1  # vision_detections
        true_anchor, true_fp = self._true_ball_frames()
        if balls_3d.balls:
            counters[2] += 1  # ipm_projections
            best_b = min(
                balls_3d.balls,
                key=lambda b: math.hypot(float(b.center.x) - true_fp[0], float(b.center.y) - true_fp[1]),
            )
            ex = float(best_b.center.x) - true_fp[0]
            ey = float(best_b.center.y) - true_fp[1]
            ipm_errors.append(math.hypot(ex, ey))
            ipm_bias_x.append(ex)
            ipm_bias_y.append(ey)

        avail, filt_anchor, filt_fp = self._query_filtered_ball()
        if avail and filt_anchor is not None:
            filter_errors.append(float(np.linalg.norm(filt_anchor - true_anchor)))
        return avail, filt_anchor, filt_fp

    def evaluate(
        self,
        snapshot: KickStanceSnapshot,
        ball_pos_rel: tuple[float, float],
        kick_angle_deg: float,
        kick_strength: float,
        *,
        max_duration: float = 4.0,
        post_kick_duration: float = 1.0,
        kick_speed_threshold: float = 0.5,
        seed: int | None = None,
        command_resolver: Callable[[tuple[float, float]], tuple[float, float] | None] | None = None,
    ) -> VisionKickRolloutResult:
        """Restore `snapshot`, place ball at `ball_pos_rel`, run full vision+IPM+ball_filter+kick rollout."""
        if not self._started:
            self.start()
        if max_duration <= 0.0:
            raise ValueError(f"max_duration must be > 0, got {max_duration}.")
        if post_kick_duration < 0.0:
            raise ValueError(f"post_kick_duration must be >= 0, got {post_kick_duration}.")

        self.data.qpos[:] = snapshot.qpos
        self.data.qvel[:] = snapshot.qvel
        self.data.ctrl[:] = snapshot.ctrl
        self.data.xfrc_applied[:] = 0.0
        self.data.qacc_warmstart[:] = 0.0

        # Place ball in world frame from relative (x, y) in robot's settled heading frame.
        yaw0 = snapshot.settled_robot_yaw
        rx0, ry0 = snapshot.settled_robot_xy
        cos0, sin0 = math.cos(yaw0), math.sin(yaw0)
        ball_wx0 = rx0 + cos0 * ball_pos_rel[0] - sin0 * ball_pos_rel[1]
        ball_wy0 = ry0 + sin0 * ball_pos_rel[0] + cos0 * ball_pos_rel[1]
        self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 7] = [
            ball_wx0,
            ball_wy0,
            BALL_RADIUS,
            1.0,
            0.0,
            0.0,
            0.0,
        ]
        self.data.qvel[self._ball_qvel_adr : self._ball_qvel_adr + 6] = 0.0

        # Aim initial head gaze cleanly before pre-kick acquisition.
        mujoco.mj_forward(self.model, self.data)
        if self.vision_config.head_mode in ("track_ball", "gt_track"):
            cam_pos = self.data.cam_xpos[self._camera_id]
            torso_pos = self.data.xpos[self._torso_body_id]
            torso_rot = self.data.xmat[self._torso_body_id].reshape(3, 3)
            init_yaw, init_pitch = _compute_head_angles_for_target(
                cam_pos, torso_pos, torso_rot, np.array([ball_wx0, ball_wy0, BALL_RADIUS], dtype=np.float64)
            )
        else:
            init_yaw = self.vision_config.head_yaw_rad
            init_pitch = self.vision_config.head_pitch_rad
        self.data.qpos[self._head_yaw_qpos_adr] = init_yaw
        self.data.qpos[self._head_pitch_qpos_adr] = init_pitch
        self.data.ctrl[self._head_yaw_act_id] = init_yaw
        self.data.ctrl[self._head_pitch_act_id] = init_pitch
        mujoco.mj_forward(self.model, self.data)

        rng = np.random.default_rng(self.noise_config.seed if seed is None else seed)
        self._reset_ball_filter(rng)

        counters = [0, 0, 0]  # [vision_frames, vision_detections, ipm_projections]
        ipm_errors: list[float] = []
        ipm_bias_x: list[float] = []
        ipm_bias_y: list[float] = []
        filter_errors: list[float] = []

        # --- Phase 1: Pre-kick ball acquisition via real vision -> IPM -> ball_filter ---
        ball_acquired = False
        last_filt_anchor: np.ndarray | None = None
        last_filt_fp: tuple[float, float] | None = None
        pre_kick_error_m: float | None = None

        cam_dt_ns = int(round(self.kick_config.control_dt * self.vision_config.camera_period_steps * 1e9))
        for _ in range(self.vision_config.pre_kick_frames):
            self._sim_time_ns += cam_dt_ns
            avail, fa, ffp = self._record_perception_frame(
                rng, counters, ipm_errors, ipm_bias_x, ipm_bias_y, filter_errors
            )
            if avail and fa is not None and ffp is not None:
                ball_acquired = True
                last_filt_anchor = fa
                last_filt_fp = ffp

        initial_perceived_ball_xy: tuple[float, float] | None = None
        if ball_acquired and last_filt_fp is not None:
            initial_perceived_ball_xy = last_filt_fp
            _, true_fp0 = self._true_ball_frames()
            pre_kick_error_m = math.hypot(last_filt_fp[0] - true_fp0[0], last_filt_fp[1] - true_fp0[1])

        _, _, _, _, init_tilt_deg = self._read_imu(rng)
        init_base_z = float(self.data.qpos[self._base_qpos_adr + 2])

        if not ball_acquired:
            vision_frames, vision_detections, ipm_projections = counters
            return VisionKickRolloutResult(
                ball_pos_rel=(float(ball_pos_rel[0]), float(ball_pos_rel[1])),
                kick_angle_deg=float(kick_angle_deg),
                kick_strength=float(kick_strength),
                survived=True,
                fall_reason=None,
                time_to_fall=None,
                ball_contacted=False,
                kick_succeeded=False,
                time_to_contact=None,
                peak_ball_speed=0.0,
                peak_ball_speed_3d=0.0,
                speed_error=None,
                launch_angle_deg=None,
                angle_error_deg=None,
                ball_displacement=0.0,
                ball_end_pos_rel=(float(ball_pos_rel[0]), float(ball_pos_rel[1])),
                max_ball_height=BALL_RADIUS,
                max_tilt_deg=init_tilt_deg,
                min_base_z=init_base_z,
                duration_sec=0.0,
                ball_acquired=False,
                kick_abort_reason="ball_not_acquired",
                ball_lost_during_kick=False,
                vision_frames=vision_frames,
                vision_detections=vision_detections,
                ipm_projections=ipm_projections,
                vision_detection_rate=vision_detections / vision_frames if vision_frames else 0.0,
                ipm_projection_rate=ipm_projections / vision_frames if vision_frames else 0.0,
                pre_kick_error_m=None,
                mean_ipm_error_m=float(np.mean(ipm_errors)) if ipm_errors else None,
                max_ipm_error_m=float(np.max(ipm_errors)) if ipm_errors else None,
                mean_ipm_bias_x_m=float(np.mean(ipm_bias_x)) if ipm_bias_x else None,
                mean_ipm_bias_y_m=float(np.mean(ipm_bias_y)) if ipm_bias_y else None,
                mean_filter_error_m=float(np.mean(filter_errors)) if filter_errors else None,
                max_filter_error_m=float(np.max(filter_errors)) if filter_errors else None,
                ball_rest_pos_rel=(float(ball_pos_rel[0]), float(ball_pos_rel[1])),
                ball_rest_displacement=0.0,
                perceived_ball_xy=None,
            )

        if command_resolver is not None and initial_perceived_ball_xy is not None:
            resolved_cmd = command_resolver(initial_perceived_ball_xy)
            if resolved_cmd is None:
                vision_frames, vision_detections, ipm_projections = counters
                return VisionKickRolloutResult(
                    ball_pos_rel=(float(ball_pos_rel[0]), float(ball_pos_rel[1])),
                    kick_angle_deg=float(kick_angle_deg),
                    kick_strength=float(kick_strength),
                    survived=True,
                    fall_reason=None,
                    time_to_fall=None,
                    ball_contacted=False,
                    kick_succeeded=False,
                    time_to_contact=None,
                    peak_ball_speed=0.0,
                    peak_ball_speed_3d=0.0,
                    speed_error=None,
                    launch_angle_deg=None,
                    angle_error_deg=None,
                    ball_displacement=0.0,
                    ball_end_pos_rel=(float(ball_pos_rel[0]), float(ball_pos_rel[1])),
                    max_ball_height=BALL_RADIUS,
                    max_tilt_deg=init_tilt_deg,
                    min_base_z=init_base_z,
                    duration_sec=0.0,
                    ball_acquired=True,
                    kick_abort_reason="command_out_of_envelope",
                    ball_lost_during_kick=False,
                    vision_frames=vision_frames,
                    vision_detections=vision_detections,
                    ipm_projections=ipm_projections,
                    vision_detection_rate=vision_detections / vision_frames if vision_frames else 0.0,
                    ipm_projection_rate=ipm_projections / vision_frames if vision_frames else 0.0,
                    pre_kick_error_m=pre_kick_error_m,
                    mean_ipm_error_m=float(np.mean(ipm_errors)) if ipm_errors else None,
                    max_ipm_error_m=float(np.max(ipm_errors)) if ipm_errors else None,
                    mean_ipm_bias_x_m=float(np.mean(ipm_bias_x)) if ipm_bias_x else None,
                    mean_ipm_bias_y_m=float(np.mean(ipm_bias_y)) if ipm_bias_y else None,
                    mean_filter_error_m=float(np.mean(filter_errors)) if filter_errors else None,
                    max_filter_error_m=float(np.max(filter_errors)) if filter_errors else None,
                    ball_rest_pos_rel=(float(ball_pos_rel[0]), float(ball_pos_rel[1])),
                    ball_rest_displacement=0.0,
                    perceived_ball_xy=initial_perceived_ball_xy,
                )
            kick_strength, kick_angle_deg = float(resolved_cmd[0]), float(resolved_cmd[1])

        # --- Phase 2: Closed-loop kick rollout driven by perceived ball ---
        self.policy.reset()
        dt = self.kick_config.control_dt
        dt_ns = int(round(dt * 1e9))
        total_steps = max(1, round(max_duration / dt))
        kick_dir_odom = _wrap_rad(yaw0 + math.radians(kick_angle_deg))
        max_kick_dist = (
            self.kick_config.amp_kick_params.max_kick_distance if self.kick_config.amp_kick_params is not None else None
        )

        max_tilt_deg = init_tilt_deg
        min_base_z = init_base_z
        fall_reason: str | None = None
        time_to_fall: float | None = None
        kick_abort_reason: str | None = None
        ball_lost_during_kick = False

        ball_contacted = False
        time_to_contact: float | None = None
        peak_ball_speed = 0.0
        peak_ball_speed_3d = 0.0
        peak_speed_time: float | None = None
        launch_angle_deg: float | None = None
        max_ball_height = BALL_RADIUS

        elapsed = 0.0
        for step_idx in range(total_steps):
            elapsed = step_idx * dt
            imu_sample = self._read_imu(rng)
            gyro, gravity, pub_quat, _, tilt_deg = imu_sample
            base_z = float(self.data.qpos[self._base_qpos_adr + 2])
            max_tilt_deg = max(max_tilt_deg, tilt_deg)
            min_base_z = min(min_base_z, base_z)

            fall_reason = self._check_fall(tilt_deg)
            if fall_reason is not None:
                time_to_fall = elapsed
                break

            # Advance sim clock & run vision/IPM/filter on camera cadence (only while kick hasn't finished contact+launch).
            self._sim_time_ns += dt_ns
            if step_idx > 0 and (step_idx % self.vision_config.camera_period_steps == 0):
                avail, fa, ffp = self._record_perception_frame(
                    rng, counters, ipm_errors, ipm_bias_x, ipm_bias_y, filter_errors, imu_sample=imu_sample
                )
            else:
                self._publish_clock_and_sensors(rng, imu_sample=imu_sample)
                self._spin_once(0.0)
                avail, fa, ffp = self._query_filtered_ball()

            if avail and fa is not None and ffp is not None:
                last_filt_anchor = fa
                last_filt_fp = ffp
            else:
                ball_lost_during_kick = True
                if self.vision_config.abort_on_ball_loss and not ball_contacted:
                    kick_abort_reason = "ball_lost"
                    break

            assert last_filt_anchor is not None and last_filt_fp is not None
            if (
                max_kick_dist is not None
                and not ball_contacted
                and math.hypot(last_filt_fp[0], last_filt_fp[1]) > max_kick_dist
            ):
                kick_abort_reason = "ball_too_far"
                break

            ball_world = self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 3]
            self._update_head_target(dt, ball_world, last_filt_anchor if avail else None)

            qpos = np.array([self.data.qpos[a] for a in self._obs_qpos_adrs], dtype=np.float32)
            qvel = np.array([self.data.qvel[a] for a in self._obs_qvel_adrs], dtype=np.float32)

            true_quat = self.data.sensordata[self._ori_adr : self._ori_adr + 4]
            _, _, yaw = quat2euler(true_quat, axes="sxyz")
            kick_dir_body = _wrap_rad(kick_dir_odom - float(yaw))

            try:
                targets = self.policy.step(
                    gyro=gyro,
                    gravity=gravity,
                    joint_pos=qpos,
                    joint_vel=qvel,
                    ball_pos_anchor=last_filt_anchor,
                    ball_xy_footprint=last_filt_fp,
                    kick_dir_body_rad=kick_dir_body,
                    kick_strength=kick_strength,
                    elapsed_time=elapsed,
                )
            except NonFinitePolicyError:
                fall_reason = "non_finite"
                time_to_fall = elapsed
                break

            for aid, target in zip(self._pub_actuator_ids, targets):
                self.data.ctrl[aid] = float(target)

            for sub_idx in range(self.n_substeps):
                mujoco.mj_step(self.model, self.data)
                sub_time = elapsed + (sub_idx + 1) * self.model.opt.timestep
                if not ball_contacted and self._has_robot_ball_contact():
                    ball_contacted = True
                    time_to_contact = sub_time

                ball_z = float(self.data.qpos[self._ball_qpos_adr + 2])
                if ball_z > max_ball_height:
                    max_ball_height = ball_z

                bv = self.data.qvel[self._ball_qvel_adr : self._ball_qvel_adr + 3]
                spd_2d = float(math.hypot(float(bv[0]), float(bv[1])))
                spd_3d = float(np.linalg.norm(bv))
                if spd_3d > peak_ball_speed_3d:
                    peak_ball_speed_3d = spd_3d
                if spd_2d > peak_ball_speed:
                    peak_ball_speed = spd_2d
                    if ball_contacted and spd_2d >= MIN_LAUNCH_SPEED_FOR_ANGLE:
                        peak_speed_time = sub_time
                        world_launch_rad = math.atan2(float(bv[1]), float(bv[0]))
                        launch_angle_deg = _wrap_deg(math.degrees(world_launch_rad - yaw0))

            elapsed = (step_idx + 1) * dt
            if (
                ball_contacted
                and peak_ball_speed >= kick_speed_threshold
                and peak_speed_time is not None
                and (elapsed - peak_speed_time) >= post_kick_duration
            ):
                break

        if fall_reason is None:
            _, _, _, _, end_tilt_deg = self._read_imu(rng)
            end_z = float(self.data.qpos[self._base_qpos_adr + 2])
            max_tilt_deg = max(max_tilt_deg, end_tilt_deg)
            min_base_z = min(min_base_z, end_z)
            fall_reason = self._check_fall(end_tilt_deg)
            if fall_reason is not None:
                time_to_fall = elapsed

        survived = fall_reason is None
        kick_succeeded = survived and ball_contacted and peak_ball_speed >= kick_speed_threshold

        ball_end_wx = float(self.data.qpos[self._ball_qpos_adr])
        ball_end_wy = float(self.data.qpos[self._ball_qpos_adr + 1])
        ball_displacement = float(math.hypot(ball_end_wx - ball_wx0, ball_end_wy - ball_wy0))
        rel_end_dx = ball_end_wx - rx0
        rel_end_dy = ball_end_wy - ry0
        ball_end_pos_rel = (cos0 * rel_end_dx + sin0 * rel_end_dy, -sin0 * rel_end_dx + cos0 * rel_end_dy)

        if ball_contacted:
            rest_wx, rest_wy, _ = self._ball_rollout.roll_to_rest(
                self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 7],
                self.data.qvel[self._ball_qvel_adr : self._ball_qvel_adr + 6],
            )
            ball_rest_displacement = float(math.hypot(rest_wx - ball_wx0, rest_wy - ball_wy0))
            rel_rest_dx = rest_wx - rx0
            rel_rest_dy = rest_wy - ry0
            ball_rest_pos_rel = (cos0 * rel_rest_dx + sin0 * rel_rest_dy, -sin0 * rel_rest_dx + cos0 * rel_rest_dy)
        else:
            ball_rest_pos_rel = ball_end_pos_rel
            ball_rest_displacement = ball_displacement

        speed_error = (peak_ball_speed - kick_strength) if ball_contacted else None
        angle_error_deg = _wrap_deg(launch_angle_deg - kick_angle_deg) if launch_angle_deg is not None else None
        vision_frames, vision_detections, ipm_projections = counters

        return VisionKickRolloutResult(
            ball_pos_rel=(float(ball_pos_rel[0]), float(ball_pos_rel[1])),
            kick_angle_deg=float(kick_angle_deg),
            kick_strength=float(kick_strength),
            survived=survived,
            fall_reason=fall_reason,
            time_to_fall=time_to_fall,
            ball_contacted=ball_contacted,
            kick_succeeded=kick_succeeded,
            time_to_contact=time_to_contact,
            peak_ball_speed=peak_ball_speed,
            peak_ball_speed_3d=peak_ball_speed_3d,
            speed_error=speed_error,
            launch_angle_deg=launch_angle_deg,
            angle_error_deg=angle_error_deg,
            ball_displacement=ball_displacement,
            ball_end_pos_rel=ball_end_pos_rel,
            max_ball_height=max_ball_height,
            max_tilt_deg=max_tilt_deg,
            min_base_z=min_base_z,
            duration_sec=elapsed,
            ball_acquired=ball_acquired,
            kick_abort_reason=kick_abort_reason,
            ball_lost_during_kick=ball_lost_during_kick,
            vision_frames=vision_frames,
            vision_detections=vision_detections,
            ipm_projections=ipm_projections,
            vision_detection_rate=vision_detections / vision_frames if vision_frames else 0.0,
            ipm_projection_rate=ipm_projections / vision_frames if vision_frames else 0.0,
            pre_kick_error_m=pre_kick_error_m,
            mean_ipm_error_m=float(np.mean(ipm_errors)) if ipm_errors else None,
            max_ipm_error_m=float(np.max(ipm_errors)) if ipm_errors else None,
            mean_ipm_bias_x_m=float(np.mean(ipm_bias_x)) if ipm_bias_x else None,
            mean_ipm_bias_y_m=float(np.mean(ipm_bias_y)) if ipm_bias_y else None,
            mean_filter_error_m=float(np.mean(filter_errors)) if filter_errors else None,
            max_filter_error_m=float(np.max(filter_errors)) if filter_errors else None,
            ball_rest_pos_rel=ball_rest_pos_rel,
            ball_rest_displacement=ball_rest_displacement,
            perceived_ball_xy=initial_perceived_ball_xy,
        )
