import mujoco
import numpy as np
from transforms3d.euler import euler2quat, quat2euler

from bitbots_mujoco_sim.camera import Camera
from bitbots_mujoco_sim.game_setup import RobotMetadata
from bitbots_mujoco_sim.joint import Joint
from bitbots_mujoco_sim.sensor import NoisySensor, QuaternionNoisySensor, Sensor


class Robot:
    """Represents the Pi Plus robot, holding all its components like the camera, joints, and sensors."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        index: int = 0,
        noise_config: dict[str, float] | None = None,
        rng: np.random.Generator | None = None,
        metadata: RobotMetadata | None = None,
    ):
        self.index: int = index
        self.metadata: RobotMetadata | None = metadata
        self._model = model
        self._data = data
        self._rng = rng or np.random.default_rng()
        self.noise_config = noise_config or {}
        self.camera = Camera(model, data, name=self._get_name("head_camera"))
        self.base_body_id = model.body(self._get_name("base_link")).id

        freejoint_name = self._get_name("floating_base_joint")
        freejoint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, freejoint_name)
        if freejoint_id < 0 or model.jnt_type[freejoint_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError(f"MuJoCo model has no free joint named '{freejoint_name}'")
        self.freejoint_qpos_adr: int = int(model.jnt_qposadr[freejoint_id])
        self.freejoint_qvel_adr: int = int(model.jnt_dofadr[freejoint_id])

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

    def get_pose_2d(self) -> tuple[float, float, float]:
        """Return the robot's world-frame (x, y, yaw) pose."""
        qpos = self._data.qpos[self.freejoint_qpos_adr : self.freejoint_qpos_adr + 7]
        _, _, yaw = quat2euler(qpos[3:7])
        return float(qpos[0]), float(qpos[1]), float(yaw)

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

    def get(self, name: str) -> Sensor:
        return next(filter(lambda sensor: sensor.ros_name == name, self))

    @property
    def gyro(self) -> Sensor:
        return self.get("IMU_gyro")

    @property
    def accelerometer(self) -> Sensor:
        return self.get("IMU_accelerometer")

    @property
    def orientation(self) -> Sensor:
        return self.get("IMU_orientation")


class RobotJoints(list[Joint]):
    """A list of Robot Joints with additional helper methods."""

    def get(self, name: str) -> Joint | None:
        return next((j for j in self if j.ros_name == name), None)
