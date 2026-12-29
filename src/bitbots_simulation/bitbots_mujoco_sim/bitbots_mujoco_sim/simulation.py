import math
import re
import time
from collections.abc import Callable
from pathlib import Path

import mujoco
import numpy as np
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist, Vector3
from mujoco import viewer
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import Float32
from std_srvs.srv import Empty
from transforms3d.euler import euler2quat, quat2euler
from transforms3d.quaternions import qmult

from bitbots_msgs.msg import JointCommand
from bitbots_msgs.srv import MoveBall, SimulatorPush
from bitbots_mujoco_sim.camera import CAMERA_HEIGHT, CAMERA_WIDTH
from bitbots_mujoco_sim.motion_faker import DEFAULT_BASE_HEIGHT, HEAD_PITCH_LIMITS, HEAD_YAW_LIMITS
from bitbots_mujoco_sim.robot import Robot
from bitbots_mujoco_sim.segmentation_vision import SegmentationVision
from bitbots_mujoco_sim.world import KINEMATIC_CAPSULE_MODEL, generate_world_xml

BALL_BODY_NAME = "ball"
BALL_JOINT_NAME = "ball-root"
BALL_GEOM_NAME = "ball"

# Kinematic simulation defaults (50 Hz physics step aligned with 16.67 Hz camera / ground truth).
KINEMATIC_TIMESTEP = 0.02
KINEMATIC_BALL_SOLREF = (0.04, 1.0)
KINEMATIC_ROBOT_RADIUS = 0.18
KINEMATIC_KICK_REACH = 0.55

# Vertical distance (meters) of web viewer plane images from their plane, to avoid z-fighting
# with the geometry that mjviser draws at the plane's height.
PLANE_OVERLAY_Z_OFFSET = 0.01


class Simulation(Node):
    """Manages the MuJoCo simulation state and its components."""

    def __init__(self):
        super().__init__("sim_interface")
        self.declare_parameter("world_file", "")
        self.declare_parameter("use_namespace", True)
        self.declare_parameter("web", False)
        self.declare_parameter("fieldname", "hsl_kid")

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

        self.package_path = get_package_share_directory("bitbots_mujoco_sim")
        self.kinematic_motion: bool = self.get_parameter("kinematic_motion").get_parameter_value().bool_value
        self.kinematic_robot_model: str = self.get_parameter("kinematic_robot_model").get_parameter_value().string_value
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
        self._apply_jersey_overrides()
        self.data: mujoco.MjData = mujoco.MjData(self.model)
        robot_indices = self._find_robot_indices()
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
                    camera_renderer=self.camera_renderer,
                    create_camera_renderer=self.camera_active,
                    kinematic=self.kinematic_motion,
                ),
            )
            for idx in robot_indices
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

        self.time = 0.0
        self.time_message = Time(seconds=0, nanoseconds=0).to_msg()
        self._clock_msg = Clock()
        self._clock_msg.clock = self.time_message
        self.timestep = self.model.opt.timestep
        self._timestep_ns = round(self.timestep * 1e9)
        self.step_number = 0
        self.paused = False
        self.real_time_factor = 1.0 / 0.94  # add a small buffer to try to achieve the requested RTF
        self.measured_rtf = 1.0
        self.clock_publisher = self.create_publisher(Clock, "clock", 1)
        self.ground_truth_ball_publisher = self.create_publisher(PoseStamped, "ground_truth/ball", 1)
        self.ground_truth_robots_publisher = self.create_publisher(PoseArray, "ground_truth/robots", 1)
        self.create_subscription(Float32, "real_time_factor", self.real_time_factor_callback, 1)

        # The ball is a free-floating body shared by all robots, so its reset lives on the
        # simulation node rather than per-robot. Use a global topic so the teleop keyboard
        # script reaches it regardless of any node namespace.
        self.ball_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, BALL_BODY_NAME)
        self.ball_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, BALL_JOINT_NAME)
        self.create_service(Empty, "/reset_ball", self.reset_ball_callback)
        self.create_service(MoveBall, "/move_ball", self.move_ball_callback)

        self.early_events = []
        if self.kinematic_motion:
            self.early_events.append({"frequency": 1, "handler": self._step_kinematic_motion})
            self.events = [
                # At 50 Hz kinematic timestep: /clock at 50 Hz, cameras & ground truth at 16.67 Hz.
                {"frequency": 1, "handler": self.publish_clock_event},
                {"frequency": 3, "handler": self._publish_cameras},
                {"frequency": 3, "handler": self._publish_ground_truth},
            ]
        else:
            self.events = [
                # Publish /clock, sensors, cameras, and ground truth on aligned step multiples so
                # every message stamp matches a /clock tick and periodic/sleep-based control loops
                # divide cleanly without aliasing.
                {"frequency": 5, "handler": self.publish_clock_event},
                {"frequency": 5, "handler": self._publish_robot_states},
                {"frequency": 30, "handler": self._publish_cameras},
                {"frequency": 30, "handler": self._publish_ground_truth},
            ]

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

        The keyframe is defined in pi_plus.xml. Since attached sub-model keyframes are not
        merged into the compiled world model, we load the robot model separately to read them.
        """
        robot_model_path = str(Path(self.package_path) / "xml" / "pi_plus.xml")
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
        field_name = self.get_parameter("fieldname").get_parameter_value().string_value
        robot_type = (
            KINEMATIC_CAPSULE_MODEL if (self.kinematic_motion and self.kinematic_robot_model == "capsule") else "piplus"
        )
        return str(generate_world_xml((1, 0), self.package_path, robot_type, field_name=field_name))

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
        self, robot_sim: "RobotSimulation", *, vx_world: float, vy_world: float, wz: float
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
        if len(rob.pinned_qpos_indices) > 0:
            self.data.qpos[rob.pinned_qpos_indices] = 0.0
            self.data.qvel[rob.pinned_dof_indices] = 0.0

    def _step_kinematic_motion(self) -> None:
        """Integrate planar robot poses, resolve overlaps, and apply pending ball kicks."""
        dt = self.timestep
        world_vels: list[tuple[float, float, float]] = []

        for robot_sim in self.robots:
            # Respect interactive web-viewer drag targets if active
            adr = robot_sim.robot.freejoint_qpos_adr
            if hasattr(self, "_drag_targets") and adr in self._drag_targets:
                robot_sim.kin_x = float(self._drag_targets[adr][0])
                robot_sim.kin_y = float(self._drag_targets[adr][1])
                world_vels.append((0.0, 0.0, 0.0))
                continue

            vx, vy, wz = robot_sim.kin_cmd_vel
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

    def _repin_kinematic_robots(self) -> None:
        """Re-pin kinematic robot poses after mj_step so ball contacts never tip robots over."""
        for robot_sim in self.robots:
            self._write_kinematic_robot_state(robot_sim, vx_world=0.0, vy_world=0.0, wz=0.0)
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
        if self.get_parameter("web").get_parameter_value().bool_value:
            self._run_web_viewer()
        else:
            self._run_native_viewer()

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
            while view.is_running():
                if not self.paused:
                    start_time = time.perf_counter()
                    self.step()
                    if self.step_number % 16 == 0:  # approx 30 fps
                        view.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, f"RTF: {self.measured_rtf:.2f}x", ""))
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

        def render(scene) -> None:
            # Skip viser scene graph updates while no browser client is connected.
            if not scene.server.get_clients():
                return
            # Default mjviser rendering: push the latest MuJoCo state to the scene.
            scene.update_from_mjdata(self.data)
            # Then keep our textured ball overlays in sync with the simulated balls.
            self._update_ball_overlays(scene)

        viewer = Viewer(
            self.model,
            self.data,
            step_fn=lambda model, data: self.step(),
            render_fn=render,
        )
        viewer.scene.server.on_client_connect(lambda _client: setattr(viewer, "_dirty", True))
        self._add_field_textures(viewer.scene.server)
        self._add_ball_textures(viewer.scene.server)
        self._add_body_drag(viewer.scene)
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

    def destroy_node(self) -> bool:
        if self.camera_renderer is not None:
            self.camera_renderer.close()
            self.camera_renderer = None
        if self.segmentation_vision is not None:
            self.segmentation_vision.close()
            self.segmentation_vision = None
        return super().destroy_node()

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

    def _publish_cameras(self) -> None:
        for robot in self.robots:
            robot.publish_camera_event()
            if self.segmentation_vision is not None:
                self.segmentation_vision.publish_for_robot(
                    robot.robot.index, robot.robot.camera.name, self.time_message
                )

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
        self.kin_head_yaw = 0.0
        self.kin_head_pitch = 0.25
        self._pending_kick: tuple[float, float, float] | None = None

        if simulation.kinematic_motion:
            self.simulation.create_subscription(
                Twist, _topic("fake_motion/cmd_vel"), self._kinematic_cmd_vel_callback, 1
            )
            self.simulation.create_subscription(
                Vector3, _topic("fake_motion/head_angles"), self._kinematic_head_callback, 1
            )
            self.simulation.create_subscription(
                Vector3, _topic("fake_motion/kick_impulse"), self._kinematic_kick_callback, 1
            )
        else:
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

    def _kinematic_cmd_vel_callback(self, msg: Twist) -> None:
        self.kin_cmd_vel = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

    def _kinematic_head_callback(self, msg: Vector3) -> None:
        self.kin_head_yaw = float(np.clip(msg.x, HEAD_YAW_LIMITS[0], HEAD_YAW_LIMITS[1]))
        self.kin_head_pitch = float(np.clip(msg.y, HEAD_PITCH_LIMITS[0], HEAD_PITCH_LIMITS[1]))

    def _kinematic_kick_callback(self, msg: Vector3) -> None:
        self._pending_kick = (float(msg.x), float(msg.y), float(msg.z))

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
