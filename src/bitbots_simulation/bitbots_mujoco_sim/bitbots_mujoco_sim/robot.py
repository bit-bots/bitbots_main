import math

import mujoco
import numpy as np
from game_controller import Side
from transforms3d.euler import euler2quat, quat2euler

from bitbots_mujoco_sim.autoref_penalties import BodyPart, RobotPhysicalState, classify_body_part
from bitbots_mujoco_sim.camera import Camera
from bitbots_mujoco_sim.game_setup import RobotMetadata
from bitbots_mujoco_sim.joint import Joint
from bitbots_mujoco_sim.sensor import NoisySensor, QuaternionNoisySensor, Sensor


class Robot:
    """Represents a simulated robot, holding its camera, joints, sensors, and optional kinematic handles."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        index: int = 0,
        noise_config: dict[str, float] | None = None,
        rng: np.random.Generator | None = None,
        metadata: RobotMetadata | None = None,
        camera_renderer: mujoco.Renderer | None = None,
        create_camera_renderer: bool = True,
        kinematic: bool = False,
    ):
        self.index: int = index
        self.kinematic: bool = kinematic
        self.metadata: RobotMetadata | None = metadata
        self._model = model
        self._data = data
        self._rng = rng or np.random.default_rng()
        self.noise_config = noise_config or {}
        self.camera = Camera(
            model,
            data,
            name=self._get_name("head_camera"),
            renderer=camera_renderer,
            create_renderer=create_camera_renderer,
        )
        self.base_body_id = model.body(self._get_name("base_link")).id

        freejoint_name = self._get_name("floating_base_joint")
        free_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, freejoint_name)
        if free_jnt_id < 0 or model.jnt_type[free_jnt_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError(f"MuJoCo model has no free joint named '{freejoint_name}'")
        self.freejoint_qpos_adr: int = int(model.jnt_qposadr[free_jnt_id])
        self.freejoint_qvel_adr: int = int(model.jnt_dofadr[free_jnt_id])
        self.freejoint_dof_adr: int = self.freejoint_qvel_adr
        self.standing_z: float = float(model.qpos0[self.freejoint_qpos_adr + 2])

        yaw_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, self._get_name("head_yaw_joint"))
        pitch_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, self._get_name("head_pitch_joint"))
        self.head_yaw_qpos_adr: int = int(model.jnt_qposadr[yaw_jnt_id]) if yaw_jnt_id >= 0 else -1
        self.head_yaw_dof_adr: int = int(model.jnt_dofadr[yaw_jnt_id]) if yaw_jnt_id >= 0 else -1
        self.head_pitch_qpos_adr: int = int(model.jnt_qposadr[pitch_jnt_id]) if pitch_jnt_id >= 0 else -1
        self.head_pitch_dof_adr: int = int(model.jnt_dofadr[pitch_jnt_id]) if pitch_jnt_id >= 0 else -1

        # Collect kinematic foot/leg joints (actively driven during walking) and pin any
        # remaining non-head, non-free joints in neutral pose during kinematic motion.
        prefix = f"robot_{self.index}_"
        driven_ids = {yaw_jnt_id, pitch_jnt_id, free_jnt_id}
        kin_foot_slide_qpos: list[int] = []
        kin_foot_slide_dof: list[int] = []
        kin_leg_qpos: list[int] = []
        kin_leg_dof: list[int] = []
        pinned_qpos: list[int] = []
        pinned_dof: list[int] = []
        if kinematic:
            slide_names = ("l_foot_x_joint", "l_foot_y_joint", "r_foot_x_joint", "r_foot_y_joint")
            slide_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, self._get_name(n)) for n in slide_names]
            if all(jid >= 0 for jid in slide_ids):
                kin_foot_slide_qpos = [int(model.jnt_qposadr[jid]) for jid in slide_ids]
                kin_foot_slide_dof = [int(model.jnt_dofadr[jid]) for jid in slide_ids]
                driven_ids.update(slide_ids)

            leg_names = (
                "l_hip_pitch_joint",
                "l_calf_joint",
                "l_ankle_pitch_joint",
                "l_hip_roll_joint",
                "l_ankle_roll_joint",
                "r_hip_pitch_joint",
                "r_calf_joint",
                "r_ankle_pitch_joint",
                "r_hip_roll_joint",
                "r_ankle_roll_joint",
            )
            leg_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, self._get_name(n)) for n in leg_names]
            if all(jid >= 0 for jid in leg_ids):
                kin_leg_qpos = [int(model.jnt_qposadr[jid]) for jid in leg_ids]
                kin_leg_dof = [int(model.jnt_dofadr[jid]) for jid in leg_ids]
                driven_ids.update(leg_ids)

            for jid in range(model.njnt):
                if jid in driven_ids:
                    continue
                jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid) or ""
                if jname.startswith(prefix):
                    pinned_qpos.append(int(model.jnt_qposadr[jid]))
                    pinned_dof.append(int(model.jnt_dofadr[jid]))

            # Keep only foot colliders active in kinematic mode, masked (contype=0, conaffinity=2)
            # to collide exclusively with the ball (contype=3) and never with the floor or other
            # robots. Set slightly elastic solref + higher priority than ball so swinging foot taps
            # transfer realistic impulse while ball-floor contact remains critically damped.
            foot_collider_names = {
                self._get_name("l_foot_collider"),
                self._get_name("r_foot_collider"),
                self._get_name("l_ankle_roll_link_collision0"),
                self._get_name("r_ankle_roll_link_collision0"),
            }
            for gid in range(model.ngeom):
                gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
                body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[gid])) or ""
                if not body_name.startswith(prefix):
                    continue
                if gname in foot_collider_names:
                    model.geom_contype[gid] = 0
                    model.geom_conaffinity[gid] = 2
                    model.geom_priority[gid] = 2
                    model.geom_solref[gid] = [0.025, 0.45]
                else:
                    model.geom_contype[gid] = 0
                    model.geom_conaffinity[gid] = 0

        self.kin_foot_slide_qpos = np.array(kin_foot_slide_qpos, dtype=np.intp)
        self.kin_foot_slide_dof = np.array(kin_foot_slide_dof, dtype=np.intp)
        self.kin_leg_qpos = np.array(kin_leg_qpos, dtype=np.intp)
        self.kin_leg_dof = np.array(kin_leg_dof, dtype=np.intp)
        self.pinned_qpos_indices = np.array(pinned_qpos, dtype=np.intp)
        self.pinned_dof_indices = np.array(pinned_dof, dtype=np.intp)
        self.collision_geom_ids: tuple[int, ...] = self._collect_collision_geom_ids(model)

        if kinematic:
            self.shoulder_width = 0.36
            self.joints = RobotJoints([])
            self._head_joints: tuple[Joint, ...] = ()
            self._arm_joints: tuple[Joint, ...] = ()
            self._leg_joints: tuple[Joint, ...] = ()
            self.sensors = RobotSensors([])
            return

        self.shoulder_width: float = self._compute_shoulder_width(model)

        def joint(ros_name: str) -> Joint:
            return Joint(model, data, ros_name=ros_name, name=self._get_name(ros_name))

        def sensor(base_name: str, ros_name: str) -> Sensor:
            return Sensor(model, data, ros_name=ros_name, name=self._get_name(base_name))

        def noisy_sensor(base_name: str, ros_name: str) -> NoisySensor:
            return NoisySensor(
                model,
                data,
                name=self._get_name(base_name),
                ros_name=ros_name,
                gaussian_stddev=float(self.noise_config.get(f"{base_name}_gaussian_stddev", 0.0)),
                bias_stddev=float(self.noise_config.get(f"{base_name}_bias_stddev", 0.0)),
                rng=self._rng,
            )

        def quaternion_noisy_sensor(base_name: str, ros_name: str) -> QuaternionNoisySensor:
            return QuaternionNoisySensor(
                model,
                data,
                name=self._get_name(base_name),
                ros_name=ros_name,
                gaussian_stddev=float(self.noise_config.get(f"{base_name}_gaussian_stddev", 0.0)),
                bias_stddev=float(self.noise_config.get(f"{base_name}_bias_stddev", 0.0)),
                rng=self._rng,
            )

        self.joints = RobotJoints(
            [
                # --- Head ---
                joint("head_yaw_joint"),
                joint("head_pitch_joint"),
                # --- Right Arm ---
                joint("r_shoulder_pitch_joint"),
                joint("r_shoulder_roll_joint"),
                joint("r_upper_arm_joint"),
                joint("r_elbow_joint"),
                # --- Left Arm ---
                joint("l_shoulder_pitch_joint"),
                joint("l_shoulder_roll_joint"),
                joint("l_upper_arm_joint"),
                joint("l_elbow_joint"),
                # --- Right Leg ---
                joint("r_hip_pitch_joint"),
                joint("r_hip_roll_joint"),
                joint("r_thigh_joint"),
                joint("r_calf_joint"),
                joint("r_ankle_pitch_joint"),
                joint("r_ankle_roll_joint"),
                # --- Left Leg ---
                joint("l_hip_pitch_joint"),
                joint("l_hip_roll_joint"),
                joint("l_thigh_joint"),
                joint("l_calf_joint"),
                joint("l_ankle_pitch_joint"),
                joint("l_ankle_roll_joint"),
            ]
        )
        self._head_joints: tuple[Joint, ...] = tuple(j for j in self.joints if "head" in j.ros_name)
        self._arm_joints: tuple[Joint, ...] = tuple(
            j for j in self.joints if classify_body_part(j.ros_name) == BodyPart.ARM_HAND
        )
        self._leg_joints: tuple[Joint, ...] = tuple(
            j for j in self.joints if classify_body_part(j.ros_name) == BodyPart.LEG_FOOT
        )
        self.sensors = RobotSensors(
            [
                noisy_sensor("gyro", "IMU_gyro"),
                noisy_sensor("accelerometer", "IMU_accelerometer"),
                quaternion_noisy_sensor("orientation", "IMU_orientation"),
                sensor("position", "IMU_position"),
                sensor("l_foot_pos", "left_foot_position"),
                sensor("r_foot_pos", "right_foot_position"),
                sensor("l_foot_global_linvel", "left_foot_velocity"),
                sensor("r_foot_global_linvel", "right_foot_velocity"),
            ]
        )

    def _get_name(self, base_name: str) -> str:
        # Each robot is attached with a unique "robot_<index>_" prefix in the world XML,
        # so its element names are the prefix followed by the bare model element name.
        return f"robot_{self.index}_{base_name}"

    def _compute_shoulder_width(self, model: mujoco.MjModel) -> float:
        l_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, self._get_name("l_shoulder_pitch_link"))
        r_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, self._get_name("r_shoulder_pitch_link"))
        if l_id < 0 or r_id < 0:
            raise ValueError(
                f"Robot {self.index} is missing shoulder bodies ('l_shoulder_pitch_link'/'r_shoulder_pitch_link')"
            )
        width = float(np.linalg.norm(model.body_pos[l_id] - model.body_pos[r_id]))
        if width <= 0.0:
            raise ValueError(f"Invalid shoulder width {width} computed for robot {self.index}")
        return width

    def _collect_collision_geom_ids(self, model: mujoco.MjModel) -> tuple[int, ...]:
        geom_ids: list[int] = []
        for geom_id in range(model.ngeom):
            if model.geom_contype[geom_id] == 0 and model.geom_conaffinity[geom_id] == 0:
                continue
            body_id = int(model.geom_bodyid[geom_id])
            while body_id > 0:
                if body_id == self.base_body_id:
                    geom_ids.append(geom_id)
                    break
                body_id = int(model.body_parentid[body_id])
        return tuple(geom_ids)

    @property
    def domain(self) -> int:
        return 11 + self.index

    @property
    def namespace(self) -> str:
        return f"robot{self.domain}"

    def get_pose_2d(self) -> tuple[float, float, float]:
        """Return the robot's world-frame (x, y, yaw) pose."""
        qpos = self._data.qpos[self.freejoint_qpos_adr : self.freejoint_qpos_adr + 7]
        _, _, yaw = quat2euler(qpos[3:7])
        return float(qpos[0]), float(qpos[1]), float(yaw)

    def get_physical_state(self, side: Side, player: int) -> RobotPhysicalState:
        """Capture kinematic and contact-footprint state for simulator-side penalty detectors."""
        qpos = self._data.qpos[self.freejoint_qpos_adr : self.freejoint_qpos_adr + 7]
        qvel = self._data.qvel[self.freejoint_qvel_adr : self.freejoint_qvel_adr + 6]
        _, _, yaw = quat2euler(qpos[3:7])
        # Base-link local z-axis projected onto world z gives cos(tilt_angle).
        r22 = float(self._data.xmat[self.base_body_id, 8])
        tilt_angle = math.acos(max(-1.0, min(1.0, r22)))

        l_foot = self.sensors.get("left_foot_position").data
        r_foot = self.sensors.get("right_foot_position").data
        footprint = tuple(
            (float(self._data.geom_xpos[g, 0]), float(self._data.geom_xpos[g, 1])) for g in self.collision_geom_ids
        )
        return RobotPhysicalState(
            side=side,
            player=player,
            x=float(qpos[0]),
            y=float(qpos[1]),
            z=float(qpos[2]),
            yaw=float(yaw),
            vx=float(qvel[0]),
            vy=float(qvel[1]),
            yaw_rate=float(qvel[5]),
            tilt_angle=tilt_angle,
            standing_z=self.standing_z,
            head_joint_speed=max((abs(float(j.velocity)) for j in self._head_joints), default=0.0),
            arm_joint_speed=max((abs(float(j.velocity)) for j in self._arm_joints), default=0.0),
            leg_joint_speed=max((abs(float(j.velocity)) for j in self._leg_joints), default=0.0),
            l_foot_xy=(float(l_foot[0]), float(l_foot[1])),
            r_foot_xy=(float(r_foot[0]), float(r_foot[1])),
            shoulder_width=self.shoulder_width,
            footprint_xy=footprint,
        )

    def place_upright(self, x: float, y: float, theta: float) -> None:
        """Teleport the robot upright to (x, y, theta) in its standing pose with zero velocity."""
        standing_z = float(self._model.qpos0[self.freejoint_qpos_adr + 2])
        self._data.qpos[self.freejoint_qpos_adr : self.freejoint_qpos_adr + 3] = (x, y, standing_z)
        self._data.qpos[self.freejoint_qpos_adr + 3 : self.freejoint_qpos_adr + 7] = euler2quat(0.0, 0.0, theta)
        self._data.qvel[self.freejoint_qvel_adr : self.freejoint_qvel_adr + 6] = 0.0
        self._data.xfrc_applied[self.base_body_id] = 0.0

        for joint in self.joints:
            qpos_adr = int(joint.joint_instance.qposadr[0])
            dof_adr = int(joint.joint_instance.dofadr[0])
            upright_q = float(self._model.qpos0[qpos_adr])
            self._data.qpos[qpos_adr] = upright_q
            self._data.qvel[dof_adr] = 0.0
            self._data.ctrl[joint.actuator_instance.id] = upright_q

        mujoco.mj_forward(self._model, self._data)


class RobotSensors(list[Sensor]):
    """A list of Robot Sensors with additional helper methods."""

    def __init__(self, sensors: list[Sensor]):
        super().__init__(sensors)
        self._by_ros_name: dict[str, Sensor] = {sensor.ros_name: sensor for sensor in sensors}

    def get(self, name: str) -> Sensor:
        return self._by_ros_name[name]

    @property
    def gyro(self) -> Sensor:
        return self._by_ros_name["IMU_gyro"]

    @property
    def accelerometer(self) -> Sensor:
        return self._by_ros_name["IMU_accelerometer"]

    @property
    def orientation(self) -> Sensor:
        return self._by_ros_name["IMU_orientation"]


class RobotJoints(list[Joint]):
    """A list of Robot Joints with additional helper methods."""

    def __init__(self, joints: list[Joint]):
        super().__init__(joints)
        self._by_ros_name: dict[str, Joint] = {joint.ros_name: joint for joint in joints}

    def get(self, name: str) -> Joint | None:
        return self._by_ros_name.get(name)
