"""Headless MuJoCo simulation harness, stance preparation, and rollout evaluation."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from transforms3d.euler import quat2euler
from transforms3d.quaternions import quat2mat

from bitbots_rl_motion.evaluation.policy import (
    NonFinitePolicyError,
    WalkPolicyConfig,
    WalkPolicyRunner,
    WalkPolicyState,
)

# Solver parameters mirrored from bitbots_mujoco_sim/xml/kid_field.xml so physics matches simulator.launch.
SIM_TIMESTEP = 0.002
SIM_ITERATIONS = 3
SIM_LS_ITERATIONS = 5
SIM_DENSITY = 1.2
SIM_VISCOSITY = 0.00002

# Only the foot/ankle links may contact the ground plane during normal walking.
ALLOWED_GROUND_CONTACT_BODIES = frozenset(
    {
        "l_ankle_roll_link",
        "r_ankle_roll_link",
        "l_ankle_pitch_link",
        "r_ankle_pitch_link",
    }
)


class StanceSettlingError(RuntimeError):
    """Raised when the robot fails to remain upright while settling into the initial stance."""


def _resolve_share_or_workspace(package_name: str, workspace_rel: str) -> Path:
    try:
        return Path(get_package_share_directory(package_name))
    except PackageNotFoundError as exc:
        # Walk upwards from this file to locate a source checkout if running before colcon install.
        for parent in Path(__file__).resolve().parents:
            candidate = parent / workspace_rel
            if candidate.is_dir():
                return candidate
        raise FileNotFoundError(
            f"ROS package '{package_name}' not found via ament_index and '{workspace_rel}' not found in parent dirs."
        ) from exc


def resolve_robot_xml_path() -> Path:
    """Resolve pi_plus.xml from bitbots_mujoco_sim."""
    share = _resolve_share_or_workspace("bitbots_mujoco_sim", "src/bitbots_simulation/bitbots_mujoco_sim")
    xml_path = share / "xml" / "pi_plus.xml"
    if not xml_path.is_file():
        raise FileNotFoundError(f"Robot MuJoCo XML not found at {xml_path}")
    return xml_path


def resolve_walkready_animation_path() -> Path:
    """Resolve walkready.json from piplus_animations."""
    share = _resolve_share_or_workspace("piplus_animations", "src/bitbots_robot/piplus_animations")
    anim_path = share / "animations" / "misc" / "walkready.json"
    if not anim_path.is_file():
        raise FileNotFoundError(f"Walkready animation not found at {anim_path}")
    return anim_path


def load_animation_joint_positions_rad(animation_path: Path) -> dict[str, float]:
    """Load the final keyframe joint goals (converted from degrees to radians) from a Bit-Bots animation JSON."""
    resolved = animation_path.expanduser().resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"Animation file not found: {resolved}")

    with open(resolved, encoding="utf-8") as f:
        data = json.load(f)

    keyframes = data.get("keyframes")
    if not isinstance(keyframes, list) or not keyframes:
        raise ValueError(f"Animation {resolved} has no keyframes.")

    goals = keyframes[-1].get("goals")
    if not isinstance(goals, dict) or not goals:
        raise ValueError(f"Last keyframe of animation {resolved} has no joint goals.")

    return {str(joint_name): math.radians(float(angle_deg)) for joint_name, angle_deg in goals.items()}


@dataclass(frozen=True)
class FallCriteria:
    """Thresholds defining when the robot is considered fallen."""

    max_tilt_deg: float = 55.0
    min_base_height: float = 0.20
    detect_non_foot_contact: bool = True

    def __post_init__(self) -> None:
        if not (0.0 < self.max_tilt_deg <= 180.0):
            raise ValueError(f"max_tilt_deg must be in (0, 180], got {self.max_tilt_deg}")
        if self.min_base_height < 0.0:
            raise ValueError(f"min_base_height must be >= 0, got {self.min_base_height}")


@dataclass(frozen=True)
class NoiseConfig:
    """Optional additive IMU sensor noise matching bitbots_mujoco_sim Sensor parameters."""

    gyro_gaussian_stddev: float = 0.0
    orientation_gaussian_stddev: float = 0.0
    seed: int = 0

    def __post_init__(self) -> None:
        if self.gyro_gaussian_stddev < 0.0 or self.orientation_gaussian_stddev < 0.0:
            raise ValueError("Noise standard deviations must be >= 0.")


@dataclass(frozen=True)
class StanceSpec:
    """Specification of the starting stance and settling phase before cmd_vel sweeps.

    Built-in `name` values:
    - "walkready": pose from piplus_animations/animations/misc/walkready.json, then settle with walk policy.
    - "policy_walkready": arms/head from walkready.json and policy joints from the policy's walkready_state.
    - Any path to a Bit-Bots animation JSON file.
    """

    name: str = "walkready"
    settle_duration: float = 2.0
    settle_cmd_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
    settle_stop_signal: bool = False
    hold_duration: float = 0.0
    joint_positions_rad: dict[str, float] | None = None

    def __post_init__(self) -> None:
        if self.settle_duration < 0.0:
            raise ValueError(f"settle_duration must be >= 0, got {self.settle_duration}")
        if self.hold_duration < 0.0:
            raise ValueError(f"hold_duration must be >= 0, got {self.hold_duration}")


@dataclass
class SimulationSnapshot:
    """Full MuJoCo + policy state captured right after stance settling."""

    qpos: np.ndarray
    qvel: np.ndarray
    ctrl: np.ndarray
    policy_state: WalkPolicyState
    stance_name: str
    settle_duration: float
    settled_base_z: float
    settled_tilt_deg: float

    def copy(self) -> SimulationSnapshot:
        return SimulationSnapshot(
            qpos=self.qpos.copy(),
            qvel=self.qvel.copy(),
            ctrl=self.ctrl.copy(),
            policy_state=self.policy_state.copy(),
            stance_name=self.stance_name,
            settle_duration=self.settle_duration,
            settled_base_z=self.settled_base_z,
            settled_tilt_deg=self.settled_tilt_deg,
        )


@dataclass(frozen=True)
class RolloutResult:
    """Outcome of a single cmd_vel rollout from a settled stance."""

    cmd_vel: tuple[float, float, float]
    survived: bool
    fall_reason: str | None
    time_to_fall: float | None
    eval_duration: float
    warmup_duration: float
    actual_vel: tuple[float, float, float] | None
    actual_vel_std: tuple[float, float, float] | None
    tracking_error: tuple[float, float, float] | None
    max_tilt_deg: float
    min_base_z: float
    mean_base_z: float
    final_position_xy: tuple[float, float]


def strip_visual_only_meshes(spec: mujoco.MjSpec) -> None:
    """Remove purely visual geoms and unreferenced meshes from a headless physics-only MuJoCo spec.

    Only strips non-colliding geoms (`contype == 0 and conaffinity == 0`) whose parent body already
    defines explicit inertial properties (`mass > 0`), preserving exact rigid-body dynamics while
    avoiding gigabytes of unused high-poly STL mesh memory per worker process.
    """
    for geom in list(spec.geoms):
        if geom.contype == 0 and geom.conaffinity == 0:
            parent = geom.parent
            if parent is None or parent.mass > 0.0 or parent == spec.worldbody:
                spec.delete(geom)
    used_meshes = {geom.meshname for geom in spec.geoms if geom.meshname}
    for mesh in list(spec.meshes):
        if mesh.name not in used_meshes:
            spec.delete(mesh)


def _build_headless_model(robot_xml_path: Path) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(robot_xml_path))
    strip_visual_only_meshes(spec)
    spec.option.iterations = SIM_ITERATIONS
    spec.option.ls_iterations = SIM_LS_ITERATIONS
    spec.option.timestep = SIM_TIMESTEP
    spec.option.density = SIM_DENSITY
    spec.option.viscosity = SIM_VISCOSITY
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_EULERDAMP

    ground = spec.worldbody.add_geom()
    ground.name = "eval_ground"
    ground.type = mujoco.mjtGeom.mjGEOM_PLANE
    ground.size = [0.0, 0.0, 1.0]

    return spec.compile()


class HeadlessWalkSim:
    """Fast headless MuJoCo simulator coupled to a WalkPolicyRunner."""

    def __init__(
        self,
        policy_config: WalkPolicyConfig,
        robot_xml_path: Path | None = None,
        fall_criteria: FallCriteria | None = None,
        noise_config: NoiseConfig | None = None,
        intra_op_threads: int = 1,
        clip_command: bool = False,
    ):
        self.policy_config = policy_config
        self.clip_command = clip_command
        self.robot_xml_path = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()
        if not self.robot_xml_path.is_file():
            raise FileNotFoundError(f"Robot XML file not found: {self.robot_xml_path}")

        self.fall_criteria = fall_criteria or FallCriteria()
        self.noise_config = noise_config or NoiseConfig()

        self.model = _build_headless_model(self.robot_xml_path)
        self.data = mujoco.MjData(self.model)
        self.policy = WalkPolicyRunner(
            policy_config,
            intra_op_threads=intra_op_threads,
            clip_command=clip_command,
        )

        ratio = policy_config.control_dt / self.model.opt.timestep
        n_substeps = round(ratio)
        if n_substeps < 1 or abs(ratio - n_substeps) > 1e-3:
            raise ValueError(
                f"control_dt ({policy_config.control_dt}) must be an integer multiple of "
                f"MuJoCo timestep ({self.model.opt.timestep})."
            )
        self.n_substeps = n_substeps

        self._ground_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "eval_ground")
        self._allowed_contact_body_ids = {
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
            for name in ALLOWED_GROUND_CONTACT_BODIES
            if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name) >= 0
        }

        self._obs_qpos_adrs = [int(self.model.joint(n).qposadr[0]) for n in policy_config.joint_names]
        self._obs_qvel_adrs = [int(self.model.joint(n).dofadr[0]) for n in policy_config.joint_names]
        self._pub_actuator_ids = [
            int(self.model.actuator(n.removesuffix("_joint")).id) for n in policy_config.published_joint_names
        ]

        # Apply policy PD gains to controlled actuators, matching bitbots_mujoco_sim/joint.py.
        pub_indices = policy_config.publish_indices
        for aid, idx in zip(self._pub_actuator_ids, pub_indices):
            kp = float(policy_config.kp[idx])
            kd = float(policy_config.kd[idx])
            if kp > 0.0:
                self.model.actuator_gainprm[aid, 0] = kp
                self.model.actuator_biasprm[aid, 1] = -kp
            if kd > 0.0:
                self.model.actuator_biasprm[aid, 2] = -kd

        self._gyro_adr = int(self.model.sensor("gyro").adr[0])
        self._ori_adr = int(self.model.sensor("orientation").adr[0])
        self._global_angvel_adr = int(self.model.sensor("global_angvel").adr[0])
        self._l_foot_adr = int(self.model.sensor("l_foot_pos").adr[0])
        self._r_foot_adr = int(self.model.sensor("r_foot_pos").adr[0])

    def _resolve_stance_joint_positions(self, stance: StanceSpec) -> dict[str, float]:
        if stance.name == "walkready":
            positions = load_animation_joint_positions_rad(resolve_walkready_animation_path())
        elif stance.name == "policy_walkready":
            positions = load_animation_joint_positions_rad(resolve_walkready_animation_path())
            cfg = self.policy_config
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
        self.data.qpos[0:3] = [0.0, 0.0, 0.4]
        self.data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[:] = 0.0

        for joint_name, angle in joint_positions_rad.items():
            jnt_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            if jnt_id < 0:
                continue
            self.data.qpos[int(self.model.jnt_qposadr[jnt_id])] = angle

            act_name = joint_name.removesuffix("_joint")
            act_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
            if act_id >= 0:
                self.data.ctrl[act_id] = angle

        # Place base height so the lower foot site rests cleanly on the z=0 ground plane.
        mujoco.mj_forward(self.model, self.data)
        l_foot_z = float(self.data.sensordata[self._l_foot_adr + 2])
        r_foot_z = float(self.data.sensordata[self._r_foot_adr + 2])
        self.data.qpos[2] -= min(l_foot_z, r_foot_z)
        mujoco.mj_forward(self.model, self.data)

    def _read_imu(self, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        """Return (noisy_gyro, noisy_gravity, true_orientation_wxyz, true_tilt_deg)."""
        raw_gyro = self.data.sensordata[self._gyro_adr : self._gyro_adr + 3].copy()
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
            else:
                gravity = true_grav
        else:
            gravity = true_grav

        return gyro, gravity, true_quat, true_tilt_deg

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
            body_id = int(self.model.geom_bodyid[other_geom])
            if body_id not in self._allowed_contact_body_ids:
                return True
        return False

    def _check_fall(self, tilt_deg: float) -> str | None:
        if not (np.all(np.isfinite(self.data.qpos)) and np.all(np.isfinite(self.data.qvel))):
            return "non_finite"
        if tilt_deg > self.fall_criteria.max_tilt_deg:
            return "tilt"
        if float(self.data.qpos[2]) < self.fall_criteria.min_base_height:
            return "height"
        if self.fall_criteria.detect_non_foot_contact and self._has_non_foot_ground_contact():
            return "body_contact"
        return None

    def _read_policy_joints(self) -> tuple[np.ndarray, np.ndarray]:
        qpos = np.array([self.data.qpos[a] for a in self._obs_qpos_adrs], dtype=np.float32)
        qvel = np.array([self.data.qvel[a] for a in self._obs_qvel_adrs], dtype=np.float32)
        return qpos, qvel

    def _step_physics(self) -> None:
        for _ in range(self.n_substeps):
            mujoco.mj_step(self.model, self.data)

    def prepare_stance(self, stance: StanceSpec, seed: int | None = None) -> SimulationSnapshot:
        """Reset robot to the requested stance, let the walk settle, and capture a reusable snapshot."""
        joint_positions = self._resolve_stance_joint_positions(stance)
        self._reset_to_pose(joint_positions)
        self.policy.reset()

        rng = np.random.default_rng(self.noise_config.seed if seed is None else seed)
        dt = self.policy_config.control_dt

        hold_steps = round(stance.hold_duration / dt)
        for step_idx in range(hold_steps):
            _, _, _, tilt_deg = self._read_imu(rng)
            fall_reason = self._check_fall(tilt_deg)
            if fall_reason is not None:
                raise StanceSettlingError(
                    f"Robot fell during static hold of stance '{stance.name}' at t={step_idx * dt:.2f}s "
                    f"(reason={fall_reason}, tilt={tilt_deg:.1f} deg, z={self.data.qpos[2]:.3f} m)."
                )
            self._step_physics()

        settle_steps = round(stance.settle_duration / dt)
        last_tilt_deg = 0.0
        for step_idx in range(settle_steps):
            gyro, gravity, _, tilt_deg = self._read_imu(rng)
            last_tilt_deg = tilt_deg
            fall_reason = self._check_fall(tilt_deg)
            if fall_reason is not None:
                raise StanceSettlingError(
                    f"Robot fell while settling stance '{stance.name}' at t={step_idx * dt:.2f}s "
                    f"(reason={fall_reason}, tilt={tilt_deg:.1f} deg, z={self.data.qpos[2]:.3f} m)."
                )
            qpos, qvel = self._read_policy_joints()
            try:
                targets = self.policy.step(
                    gyro=gyro,
                    gravity=gravity,
                    joint_pos=qpos,
                    joint_vel=qvel,
                    cmd_vel=stance.settle_cmd_vel,
                    stop_signal=stance.settle_stop_signal,
                )
            except NonFinitePolicyError as exc:
                raise StanceSettlingError(
                    f"Policy diverged while settling stance '{stance.name}' at t={step_idx * dt:.2f}s: {exc}"
                ) from exc
            for aid, target in zip(self._pub_actuator_ids, targets):
                self.data.ctrl[aid] = float(target)
            self._step_physics()

        _, _, _, last_tilt_deg = self._read_imu(rng)
        fall_reason = self._check_fall(last_tilt_deg)
        if fall_reason is not None:
            raise StanceSettlingError(
                f"Robot ended settling stance '{stance.name}' in a fallen state "
                f"(reason={fall_reason}, tilt={last_tilt_deg:.1f} deg, z={self.data.qpos[2]:.3f} m)."
            )

        return SimulationSnapshot(
            qpos=self.data.qpos.copy(),
            qvel=self.data.qvel.copy(),
            ctrl=self.data.ctrl.copy(),
            policy_state=self.policy.get_state(),
            stance_name=stance.name,
            settle_duration=stance.settle_duration,
            settled_base_z=float(self.data.qpos[2]),
            settled_tilt_deg=last_tilt_deg,
        )

    def evaluate(
        self,
        snapshot: SimulationSnapshot,
        cmd_vel: tuple[float, float, float],
        eval_duration: float = 4.0,
        warmup_duration: float = 1.5,
        stop_signal: bool = False,
        seed: int | None = None,
    ) -> RolloutResult:
        """Restore `snapshot`, apply constant `cmd_vel`, and measure stability + achieved velocity."""
        if eval_duration <= 0.0:
            raise ValueError(f"eval_duration must be > 0, got {eval_duration}")
        if not (0.0 <= warmup_duration < eval_duration):
            raise ValueError(f"warmup_duration ({warmup_duration}) must satisfy 0 <= warmup < eval ({eval_duration}).")

        self.data.qpos[:] = snapshot.qpos
        self.data.qvel[:] = snapshot.qvel
        self.data.ctrl[:] = snapshot.ctrl
        self.data.xfrc_applied[:] = 0.0
        self.data.qacc_warmstart[:] = 0.0
        self.policy.set_state(snapshot.policy_state)
        mujoco.mj_forward(self.model, self.data)

        rng = np.random.default_rng(self.noise_config.seed if seed is None else seed)
        dt = self.policy_config.control_dt
        total_steps = max(1, round(eval_duration / dt))
        warmup_steps = round(warmup_duration / dt)

        max_tilt_deg = 0.0
        min_base_z = float("inf")
        base_z_samples: list[float] = []
        heading_vx_samples: list[float] = []
        heading_vy_samples: list[float] = []
        yaw_rate_samples: list[float] = []
        yaw_samples: list[float] = []

        fall_reason: str | None = None
        time_to_fall: float | None = None

        for step_idx in range(total_steps):
            gyro, gravity, true_quat, tilt_deg = self._read_imu(rng)
            base_z = float(self.data.qpos[2])
            max_tilt_deg = max(max_tilt_deg, tilt_deg)
            min_base_z = min(min_base_z, base_z)
            base_z_samples.append(base_z)

            fall_reason = self._check_fall(tilt_deg)
            if fall_reason is not None:
                time_to_fall = step_idx * dt
                break

            qpos, qvel = self._read_policy_joints()
            try:
                targets = self.policy.step(
                    gyro=gyro,
                    gravity=gravity,
                    joint_pos=qpos,
                    joint_vel=qvel,
                    cmd_vel=cmd_vel,
                    stop_signal=stop_signal,
                )
            except NonFinitePolicyError:
                fall_reason = "non_finite"
                time_to_fall = step_idx * dt
                break

            for aid, target in zip(self._pub_actuator_ids, targets):
                self.data.ctrl[aid] = float(target)

            self._step_physics()

            if step_idx >= warmup_steps:
                # Measure post-step horizontal velocity projected into the robot's heading frame (yaw-only).
                post_quat = self.data.sensordata[self._ori_adr : self._ori_adr + 4]
                _, _, yaw = quat2euler(post_quat, axes="sxyz")
                cos_y = math.cos(yaw)
                sin_y = math.sin(yaw)
                v_world_x = float(self.data.qvel[0])
                v_world_y = float(self.data.qvel[1])
                vx_heading = cos_y * v_world_x + sin_y * v_world_y
                vy_heading = -sin_y * v_world_x + cos_y * v_world_y

                heading_vx_samples.append(vx_heading)
                heading_vy_samples.append(vy_heading)
                yaw_samples.append(float(yaw))
                yaw_rate_samples.append(float(self.data.sensordata[self._global_angvel_adr + 2]))

        # Final post-step check so a fall on the last control step is not missed.
        if fall_reason is None:
            _, _, _, end_tilt_deg = self._read_imu(rng)
            end_z = float(self.data.qpos[2])
            max_tilt_deg = max(max_tilt_deg, end_tilt_deg)
            min_base_z = min(min_base_z, end_z)
            base_z_samples.append(end_z)
            fall_reason = self._check_fall(end_tilt_deg)
            if fall_reason is not None:
                time_to_fall = total_steps * dt

        survived = fall_reason is None
        actual_vel: tuple[float, float, float] | None = None
        actual_vel_std: tuple[float, float, float] | None = None
        tracking_error: tuple[float, float, float] | None = None

        if survived and len(heading_vx_samples) >= 2:
            mean_vx = float(np.mean(heading_vx_samples))
            mean_vy = float(np.mean(heading_vy_samples))
            unwrapped_yaws = np.unwrap(np.asarray(yaw_samples, dtype=np.float64))
            window_dt = (len(yaw_samples) - 1) * dt
            mean_vtheta = float((unwrapped_yaws[-1] - unwrapped_yaws[0]) / window_dt)

            std_vx = float(np.std(heading_vx_samples))
            std_vy = float(np.std(heading_vy_samples))
            std_vtheta = float(np.std(yaw_rate_samples))

            actual_vel = (mean_vx, mean_vy, mean_vtheta)
            actual_vel_std = (std_vx, std_vy, std_vtheta)
            tracking_error = (
                mean_vx - cmd_vel[0],
                mean_vy - cmd_vel[1],
                mean_vtheta - cmd_vel[2],
            )

        mean_base_z = float(np.mean(base_z_samples)) if base_z_samples else float(snapshot.settled_base_z)
        final_xy = (float(self.data.qpos[0]), float(self.data.qpos[1]))

        return RolloutResult(
            cmd_vel=cmd_vel,
            survived=survived,
            fall_reason=fall_reason,
            time_to_fall=time_to_fall,
            eval_duration=eval_duration,
            warmup_duration=warmup_duration,
            actual_vel=actual_vel,
            actual_vel_std=actual_vel_std,
            tracking_error=tracking_error,
            max_tilt_deg=max_tilt_deg,
            min_base_z=min_base_z,
            mean_base_z=mean_base_z,
            final_position_xy=final_xy,
        )
