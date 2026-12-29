import mujoco
import numpy as np

from bitbots_mujoco_sim.camera import Camera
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
        camera_renderer: mujoco.Renderer | None = None,
        create_camera_renderer: bool = True,
        kinematic: bool = False,
    ):
        self.index: int = index
        self.kinematic: bool = kinematic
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

        free_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, self._get_name("floating_base_joint"))
        self.freejoint_qpos_adr: int = int(model.jnt_qposadr[free_jnt_id]) if free_jnt_id >= 0 else -1
        self.freejoint_dof_adr: int = int(model.jnt_dofadr[free_jnt_id]) if free_jnt_id >= 0 else -1

        yaw_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, self._get_name("head_yaw_joint"))
        pitch_jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, self._get_name("head_pitch_joint"))
        self.head_yaw_qpos_adr: int = int(model.jnt_qposadr[yaw_jnt_id]) if yaw_jnt_id >= 0 else -1
        self.head_yaw_dof_adr: int = int(model.jnt_dofadr[yaw_jnt_id]) if yaw_jnt_id >= 0 else -1
        self.head_pitch_qpos_adr: int = int(model.jnt_qposadr[pitch_jnt_id]) if pitch_jnt_id >= 0 else -1
        self.head_pitch_dof_adr: int = int(model.jnt_dofadr[pitch_jnt_id]) if pitch_jnt_id >= 0 else -1

        # Collect any non-head, non-free joints belonging to this robot so pi_plus stays
        # pinned in its upright neutral pose during kinematic motion.
        prefix = f"robot_{self.index}_"
        head_ids = {yaw_jnt_id, pitch_jnt_id, free_jnt_id}
        pinned_qpos: list[int] = []
        pinned_dof: list[int] = []
        if kinematic:
            for jid in range(model.njnt):
                if jid in head_ids:
                    continue
                jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid) or ""
                if jname.startswith(prefix):
                    pinned_qpos.append(int(model.jnt_qposadr[jid]))
                    pinned_dof.append(int(model.jnt_dofadr[jid]))
            # Disable leg/arm collision geoms in kinematic mode (keeping torso/body collider)
            # so MuJoCo does not spend solver iterations on pinned foot-ground contacts.
            keep_colliders = {self._get_name("body_collider"), self._get_name("torso_link_collision0")}
            for gid in range(model.ngeom):
                gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
                body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[gid])) or ""
                if body_name.startswith(prefix) and gname not in keep_colliders:
                    model.geom_contype[gid] = 0
                    model.geom_conaffinity[gid] = 0

        self.pinned_qpos_indices = np.array(pinned_qpos, dtype=np.intp)
        self.pinned_dof_indices = np.array(pinned_dof, dtype=np.intp)

        if kinematic:
            self.joints = RobotJoints([])
            self.sensors = RobotSensors([])
            return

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

    @property
    def domain(self) -> int:
        return 11 + self.index

    @property
    def namespace(self) -> str:
        return f"robot{self.domain}"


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
