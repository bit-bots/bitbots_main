"""Headless MuJoCo simulation harness for evaluating RL kick policies with a simulated soccer ball."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from transforms3d.euler import quat2euler
from transforms3d.quaternions import quat2mat

from bitbots_rl_motion.evaluation.kick_policy import KickPolicyConfig, KickPolicyRunner
from bitbots_rl_motion.evaluation.policy import NonFinitePolicyError, WalkPolicyConfig, WalkPolicyRunner
from bitbots_rl_motion.evaluation.simulator import (
    ALLOWED_GROUND_CONTACT_BODIES,
    SIM_DENSITY,
    SIM_ITERATIONS,
    SIM_LS_ITERATIONS,
    SIM_TIMESTEP,
    SIM_VISCOSITY,
    FallCriteria,
    NoiseConfig,
    StanceSettlingError,
    StanceSpec,
    load_animation_joint_positions_rad,
    resolve_robot_xml_path,
    resolve_walkready_animation_path,
    strip_visual_only_meshes,
)

# Ball physical parameters mirrored from bitbots_mujoco_sim/xml/kid_field.xml.
BALL_RADIUS = 0.07
BALL_MASS = 0.205
BALL_FRICTION = (0.4, 0.01, 0.01)
BALL_CONDIM = 6
BALL_PRIORITY = 1
BALL_SOLREF = (-5000.0, -20.0)
BALL_PARK_XY = (100.0, 100.0)

# Minimum horizontal ball speed (m/s) to record a meaningful launch direction.
MIN_LAUNCH_SPEED_FOR_ANGLE = 0.2

# Default stopping criteria for rolling the ball out to its resting location after kick follow-through.
BALL_STOP_SPEED = 0.05
MAX_BALL_ROLLOUT_SEC = 15.0


class BallRolloutSim:
    """Lightweight ball-only MuJoCo simulator used to roll a kicked ball out to rest after follow-through."""

    def __init__(self) -> None:
        spec = mujoco.MjSpec()
        spec.option.iterations = SIM_ITERATIONS
        spec.option.ls_iterations = SIM_LS_ITERATIONS
        spec.option.timestep = SIM_TIMESTEP
        spec.option.density = SIM_DENSITY
        spec.option.viscosity = SIM_VISCOSITY
        # Use an elliptic friction cone so free rolling deceleration is isotropic rather than curving toward world +/-45 deg.
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_EULERDAMP

        ground = spec.worldbody.add_geom()
        ground.name = "rollout_ground"
        ground.type = mujoco.mjtGeom.mjGEOM_PLANE
        ground.size = [0.0, 0.0, 1.0]

        ball_body = spec.worldbody.add_body(name="ball", pos=[0.0, 0.0, BALL_RADIUS])
        ball_body.add_freejoint(name="ball-root")
        ball_geom = ball_body.add_geom()
        ball_geom.name = "ball"
        ball_geom.type = mujoco.mjtGeom.mjGEOM_SPHERE
        ball_geom.size = [BALL_RADIUS, 0.0, 0.0]
        ball_geom.mass = BALL_MASS
        ball_geom.friction = list(BALL_FRICTION)
        ball_geom.condim = BALL_CONDIM
        ball_geom.priority = BALL_PRIORITY
        ball_geom.solref = list(BALL_SOLREF)

        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)

    def roll_to_rest(
        self,
        ball_qpos: np.ndarray,
        ball_qvel: np.ndarray,
        *,
        stop_speed: float = BALL_STOP_SPEED,
        max_rollout_sec: float = MAX_BALL_ROLLOUT_SEC,
    ) -> tuple[float, float, float]:
        """Simulate free ball rolling/bouncing from `(ball_qpos, ball_qvel)` until rest.

        Returns `(rest_world_x, rest_world_y, rollout_duration_sec)`.
        """
        if not (np.all(np.isfinite(ball_qpos)) and np.all(np.isfinite(ball_qvel))):
            return float(ball_qpos[0]), float(ball_qpos[1]), 0.0

        speed = float(np.linalg.norm(ball_qvel[:3]))
        if speed < stop_speed and float(ball_qpos[2]) <= BALL_RADIUS + 0.01:
            return float(ball_qpos[0]), float(ball_qpos[1]), 0.0

        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:7] = ball_qpos[:7]
        self.data.qvel[:6] = ball_qvel[:6]
        mujoco.mj_forward(self.model, self.data)

        dt = float(self.model.opt.timestep)
        max_steps = max(1, round(max_rollout_sec / dt))
        steps = 0
        while steps < max_steps:
            mujoco.mj_step(self.model, self.data)
            steps += 1
            if not (np.all(np.isfinite(self.data.qpos[:3])) and np.all(np.isfinite(self.data.qvel[:3]))):
                break
            cur_speed = float(np.linalg.norm(self.data.qvel[:3]))
            if cur_speed < stop_speed and float(self.data.qpos[2]) <= BALL_RADIUS + 0.01:
                break

        return float(self.data.qpos[0]), float(self.data.qpos[1]), steps * dt


def _wrap_rad(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _wrap_deg(angle_deg: float) -> float:
    return math.degrees(_wrap_rad(math.radians(angle_deg)))


@dataclass
class KickStanceSnapshot:
    """Reusable robot state captured right after stance preparation, before placing the ball and kicking."""

    qpos: np.ndarray
    qvel: np.ndarray
    ctrl: np.ndarray
    stance_name: str
    settle_duration: float
    settle_walk_model: str | None
    settled_robot_xy: tuple[float, float]
    settled_robot_yaw: float
    settled_base_z: float
    settled_tilt_deg: float

    def copy(self) -> KickStanceSnapshot:
        return KickStanceSnapshot(
            qpos=self.qpos.copy(),
            qvel=self.qvel.copy(),
            ctrl=self.ctrl.copy(),
            stance_name=self.stance_name,
            settle_duration=self.settle_duration,
            settle_walk_model=self.settle_walk_model,
            settled_robot_xy=self.settled_robot_xy,
            settled_robot_yaw=self.settled_robot_yaw,
            settled_base_z=self.settled_base_z,
            settled_tilt_deg=self.settled_tilt_deg,
        )


@dataclass(frozen=True)
class KickRolloutResult:
    """Outcome of a single kick trial for a given relative ball position, kick angle, and strength."""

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
    ball_rest_pos_rel: tuple[float, float] | None = None
    ball_rest_displacement: float | None = None


def _build_headless_kick_model(robot_xml_path: Path) -> mujoco.MjModel:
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

    ball_body = spec.worldbody.add_body(name="ball", pos=[BALL_PARK_XY[0], BALL_PARK_XY[1], BALL_RADIUS])
    ball_body.add_freejoint(name="ball-root")
    ball_geom = ball_body.add_geom()
    ball_geom.name = "ball"
    ball_geom.type = mujoco.mjtGeom.mjGEOM_SPHERE
    ball_geom.size = [BALL_RADIUS, 0.0, 0.0]
    ball_geom.mass = BALL_MASS
    ball_geom.friction = list(BALL_FRICTION)
    ball_geom.condim = BALL_CONDIM
    ball_geom.priority = BALL_PRIORITY
    ball_geom.solref = list(BALL_SOLREF)

    return spec.compile()


class HeadlessKickSim:
    """Fast headless MuJoCo simulator with a soccer ball coupled to a KickPolicyRunner."""

    def __init__(
        self,
        kick_config: KickPolicyConfig,
        robot_xml_path: Path | None = None,
        fall_criteria: FallCriteria | None = None,
        noise_config: NoiseConfig | None = None,
        intra_op_threads: int = 1,
    ):
        self.kick_config = kick_config
        self.robot_xml_path = (robot_xml_path or resolve_robot_xml_path()).expanduser().resolve()
        if not self.robot_xml_path.is_file():
            raise FileNotFoundError(f"Robot XML file not found: {self.robot_xml_path}")

        self.fall_criteria = fall_criteria or FallCriteria()
        self.noise_config = noise_config or NoiseConfig()
        self._intra_op_threads = intra_op_threads

        self.model = _build_headless_kick_model(self.robot_xml_path)
        self.data = mujoco.MjData(self.model)
        self._ball_rollout = BallRolloutSim()
        self.policy = KickPolicyRunner(kick_config, intra_op_threads=intra_op_threads)

        # Save default XML actuator gains so switching between walk-settle and kick gains is exact.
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

        self._ground_geom_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "eval_ground"))
        self._ball_geom_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ball"))
        self._ball_qpos_adr = int(self.model.joint("ball-root").qposadr[0])
        self._ball_qvel_adr = int(self.model.joint("ball-root").dofadr[0])

        self._allowed_contact_body_ids = {
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
            for name in ALLOWED_GROUND_CONTACT_BODIES
            if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name) >= 0
        }

        anchor_name = (
            kick_config.amp_kick_params.anchor_frame if kick_config.amp_kick_params is not None else "torso_link"
        )
        anchor_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, anchor_name))
        if anchor_id < 0:
            raise ValueError(f"Kick anchor body '{anchor_name}' not found in MuJoCo model {self.robot_xml_path}.")
        self._anchor_body_id = anchor_id

        self._obs_qpos_adrs = [int(self.model.joint(n).qposadr[0]) for n in kick_config.joint_names]
        self._obs_qvel_adrs = [int(self.model.joint(n).dofadr[0]) for n in kick_config.joint_names]
        self._pub_actuator_ids = [
            int(self.model.actuator(n.removesuffix("_joint")).id) for n in kick_config.published_joint_names
        ]

        self._gyro_adr = int(self.model.sensor("gyro").adr[0])
        self._ori_adr = int(self.model.sensor("orientation").adr[0])
        self._l_foot_adr = int(self.model.sensor("l_foot_pos").adr[0])
        self._r_foot_adr = int(self.model.sensor("r_foot_pos").adr[0])

        self._apply_actuator_gains(
            self._pub_actuator_ids,
            [float(kick_config.kp[i]) for i in kick_config.publish_indices],
            [float(kick_config.kd[i]) for i in kick_config.publish_indices],
        )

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
        self.data.qpos[0:3] = [0.0, 0.0, 0.4]
        self.data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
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
            jnt_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            if jnt_id < 0:
                continue
            self.data.qpos[int(self.model.jnt_qposadr[jnt_id])] = angle

            act_name = joint_name.removesuffix("_joint")
            act_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
            if act_id >= 0:
                self.data.ctrl[act_id] = angle

        mujoco.mj_forward(self.model, self.data)
        l_foot_z = float(self.data.sensordata[self._l_foot_adr + 2])
        r_foot_z = float(self.data.sensordata[self._r_foot_adr + 2])
        self.data.qpos[2] -= min(l_foot_z, r_foot_z)
        mujoco.mj_forward(self.model, self.data)

    def _read_imu(self, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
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
        if float(self.data.qpos[2]) < self.fall_criteria.min_base_height:
            return "height"
        if self.fall_criteria.detect_non_foot_contact and self._has_non_foot_ground_contact():
            return "body_contact"
        return None

    def prepare_stance(
        self,
        stance: StanceSpec,
        settle_walk_config: WalkPolicyConfig | None = None,
        seed: int | None = None,
    ) -> KickStanceSnapshot:
        """Prepare the initial robot stance (optionally settling with a walk policy) and capture a snapshot."""
        joint_positions = self._resolve_stance_joint_positions(stance)
        self._reset_to_pose(joint_positions)

        rng = np.random.default_rng(self.noise_config.seed if seed is None else seed)
        dt = self.kick_config.control_dt

        # Static hold with default XML actuator gains.
        if stance.hold_duration > 0.0:
            self.model.actuator_gainprm[:] = self._default_gainprm
            self.model.actuator_biasprm[:] = self._default_biasprm
            hold_steps = round(stance.hold_duration / dt)
            for step_idx in range(hold_steps):
                _, _, _, tilt_deg = self._read_imu(rng)
                fall_reason = self._check_fall(tilt_deg)
                if fall_reason is not None:
                    raise StanceSettlingError(
                        f"Robot fell during static hold of stance '{stance.name}' at t={step_idx * dt:.2f}s "
                        f"(reason={fall_reason}, tilt={tilt_deg:.1f} deg, z={self.data.qpos[2]:.3f} m)."
                    )
                for _ in range(self.n_substeps):
                    mujoco.mj_step(self.model, self.data)

        settle_walk_model_name: str | None = None
        if stance.settle_duration > 0.0 and settle_walk_config is not None:
            walk_runner = WalkPolicyRunner(settle_walk_config, intra_op_threads=self._intra_op_threads)
            walk_qpos_adrs = [int(self.model.joint(n).qposadr[0]) for n in settle_walk_config.joint_names]
            walk_qvel_adrs = [int(self.model.joint(n).dofadr[0]) for n in settle_walk_config.joint_names]
            walk_act_ids = [
                int(self.model.actuator(n.removesuffix("_joint")).id) for n in settle_walk_config.published_joint_names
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
                gyro, gravity, _, tilt_deg = self._read_imu(rng)
                fall_reason = self._check_fall(tilt_deg)
                if fall_reason is not None:
                    raise StanceSettlingError(
                        f"Robot fell while settling stance '{stance.name}' with '{settle_walk_model_name}' "
                        f"at t={step_idx * walk_dt:.2f}s (reason={fall_reason}, tilt={tilt_deg:.1f} deg, "
                        f"z={self.data.qpos[2]:.3f} m)."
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

        # Restore kick policy actuator gains after settling.
        self._apply_actuator_gains(
            self._pub_actuator_ids,
            [float(self.kick_config.kp[i]) for i in self.kick_config.publish_indices],
            [float(self.kick_config.kd[i]) for i in self.kick_config.publish_indices],
        )

        _, _, true_quat, end_tilt_deg = self._read_imu(rng)
        fall_reason = self._check_fall(end_tilt_deg)
        if fall_reason is not None:
            raise StanceSettlingError(
                f"Robot ended stance preparation '{stance.name}' in a fallen state "
                f"(reason={fall_reason}, tilt={end_tilt_deg:.1f} deg, z={self.data.qpos[2]:.3f} m)."
            )

        _, _, settled_yaw = quat2euler(true_quat, axes="sxyz")
        return KickStanceSnapshot(
            qpos=self.data.qpos.copy(),
            qvel=self.data.qvel.copy(),
            ctrl=self.data.ctrl.copy(),
            stance_name=stance.name,
            settle_duration=stance.settle_duration if settle_walk_config is not None else 0.0,
            settle_walk_model=settle_walk_model_name,
            settled_robot_xy=(float(self.data.qpos[0]), float(self.data.qpos[1])),
            settled_robot_yaw=float(settled_yaw),
            settled_base_z=float(self.data.qpos[2]),
            settled_tilt_deg=end_tilt_deg,
        )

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
    ) -> KickRolloutResult:
        """Restore `snapshot`, place ball at `ball_pos_rel`, run kick policy, and measure kick outcome."""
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
        mujoco.mj_forward(self.model, self.data)

        self.policy.reset()
        rng = np.random.default_rng(self.noise_config.seed if seed is None else seed)
        dt = self.kick_config.control_dt
        total_steps = max(1, round(max_duration / dt))
        kick_dir_odom = _wrap_rad(yaw0 + math.radians(kick_angle_deg))

        max_tilt_deg = 0.0
        min_base_z = float("inf")
        fall_reason: str | None = None
        time_to_fall: float | None = None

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
            gyro, gravity, true_quat, tilt_deg = self._read_imu(rng)
            base_z = float(self.data.qpos[2])
            max_tilt_deg = max(max_tilt_deg, tilt_deg)
            min_base_z = min(min_base_z, base_z)

            fall_reason = self._check_fall(tilt_deg)
            if fall_reason is not None:
                time_to_fall = elapsed
                break

            qpos = np.array([self.data.qpos[a] for a in self._obs_qpos_adrs], dtype=np.float32)
            qvel = np.array([self.data.qvel[a] for a in self._obs_qvel_adrs], dtype=np.float32)

            ball_world = self.data.qpos[self._ball_qpos_adr : self._ball_qpos_adr + 3]
            anchor_pos = self.data.xpos[self._anchor_body_id]
            anchor_mat = self.data.xmat[self._anchor_body_id].reshape(3, 3)
            ball_pos_anchor = (anchor_mat.T @ (ball_world - anchor_pos)).astype(np.float32)

            _, _, yaw = quat2euler(true_quat, axes="sxyz")
            dx_w = float(ball_world[0] - self.data.qpos[0])
            dy_w = float(ball_world[1] - self.data.qpos[1])
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            ball_xy_footprint = (cos_y * dx_w + sin_y * dy_w, -sin_y * dx_w + cos_y * dy_w)
            kick_dir_body = _wrap_rad(kick_dir_odom - float(yaw))

            try:
                targets = self.policy.step(
                    gyro=gyro,
                    gravity=gravity,
                    joint_pos=qpos,
                    joint_vel=qvel,
                    ball_pos_anchor=ball_pos_anchor,
                    ball_xy_footprint=ball_xy_footprint,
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
            _, _, _, end_tilt_deg = self._read_imu(rng)
            end_z = float(self.data.qpos[2])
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

        # Express final ball position in the robot's initial heading frame.
        rel_end_dx = ball_end_wx - rx0
        rel_end_dy = ball_end_wy - ry0
        ball_end_pos_rel = (cos0 * rel_end_dx + sin0 * rel_end_dy, -sin0 * rel_end_dx + cos0 * rel_end_dy)

        # Roll the ball out to its resting location on the pitch after follow-through.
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

        return KickRolloutResult(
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
            ball_rest_pos_rel=ball_rest_pos_rel,
            ball_rest_displacement=ball_rest_displacement,
        )
