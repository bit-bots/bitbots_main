import math
import time
from collections.abc import Callable
from pathlib import Path

import mujoco
import numpy as np
from ament_index_python.packages import get_package_share_directory
from mujoco import viewer
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import Float32
from std_srvs.srv import Empty

from bitbots_msgs.msg import JointCommand
from bitbots_msgs.srv import MoveBall, SimulatorPush
from bitbots_mujoco_sim.robot import Robot

BALL_JOINT_NAME = "ball-root"


class Simulation(Node):
    """Manages the MuJoCo simulation state and its components."""

    def __init__(self):
        super().__init__("sim_interface")
        self.declare_parameter("world_file", "")
        self.declare_parameter("use_namespace", True)
        self.declare_parameter("web", False)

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

        self.package_path = get_package_share_directory("bitbots_mujoco_sim")
        world_file = self.get_parameter("world_file").get_parameter_value().string_value
        if not world_file:
            world_file = self._generate_default_world()

        self.use_namespace: bool = self.get_parameter("use_namespace").get_parameter_value().bool_value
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

        self.model: mujoco.MjModel = mujoco.MjModel.from_xml_path(world_file)
        self.data: mujoco.MjData = mujoco.MjData(self.model)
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
                ),
            )
            for idx in self._find_robot_indices()
        ]

        self._home_qpos, self._home_z = self._read_keyframe("home")
        # The pose /reset_robot places the robot in: the multi-command policy's
        # default (walkready) standing pose, not the sit pose the sim boots in.
        self._reset_qpos, self._reset_z = self._read_keyframe("walkready")
        self._apply_home_keyframe()

        self.time = 0.0
        self.time_message = Time(seconds=0, nanoseconds=0).to_msg()
        self.timestep = self.model.opt.timestep
        self.step_number = 0
        self.paused = False
        self.real_time_factor = 1.0 / 0.94  # add a small buffer to try to achieve the requested RTF
        self.measured_rtf = 1.0
        self.clock_publisher = self.create_publisher(Clock, "clock", 1)
        self.create_subscription(Float32, "real_time_factor", self.real_time_factor_callback, 1)

        # The ball is a free-floating body shared by all robots, so its reset lives on the
        # simulation node rather than per-robot. Use a global topic so the teleop keyboard
        # script reaches it regardless of any node namespace.
        self.ball_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, BALL_JOINT_NAME)
        self.create_service(Empty, "/reset_ball", self.reset_ball_callback)
        self.create_service(MoveBall, "/move_ball", self.move_ball_callback)
        # Single global push service (the teleop keyboard's 'p' command). The
        # target robot is chosen by the request's `robot` field; see
        # simulator_push_callback. Global topic so it is reachable regardless of
        # any node namespace.
        self.create_service(SimulatorPush, "/simulator_push", self.simulator_push_callback)
        # Reset all robots to the home keyframe at the origin (x=0, y=0, yaw=0,
        # zero velocity). Global topic so experiment/tooling scripts can reach it.
        self.create_service(Empty, "/reset_robot", self.reset_robot_callback)

        self.imu_frame_id = self.get_parameter("imu_frame").get_parameter_value().string_value
        self.camera_optical_frame_id = self.get_parameter("camera_optical_frame").get_parameter_value().string_value
        self.camera_active = True
        self.early_events = []
        self.events = [
            {"frequency": 1, "handler": self.publish_clock_event},
            {"frequency": 4, "handler": lambda: self.publish(lambda robot: robot.publish_ros_joint_states_event())},
            {"frequency": 4, "handler": lambda: self.publish(lambda robot: robot.publish_imu_event())},
            {"frequency": 32, "handler": lambda: self.publish(lambda robot: robot.publish_camera_event())},
        ]

    def _read_keyframe(self, name: str) -> tuple[dict[str, float], float | None]:
        """Read a named keyframe's joint values (and base height) from pi_plus.xml.

        Attached sub-model keyframes are not merged into the compiled world model,
        so the robot model is loaded separately to read them. Returns a map from
        bare joint name to keyframe qpos plus the base z.
        """
        joint_pos: dict[str, float] = {}
        base_z: float | None = None
        robot_model_path = str(Path(self.package_path) / "xml" / "pi_plus.xml")
        robot_model = mujoco.MjModel.from_xml_path(robot_model_path)
        key_id = mujoco.mj_name2id(robot_model, mujoco.mjtObj.mjOBJ_KEY, name)
        if key_id < 0:
            self.get_logger().warn(f"No '{name}' keyframe in the robot model.")
            return joint_pos, base_z
        for i in range(robot_model.njnt):
            jnt = robot_model.joint(i)
            if jnt.type == mujoco.mjtJoint.mjJNT_FREE:
                # qpos layout for freejoint: [x, y, z, qw, qx, qy, qz] — grab z (offset 2)
                base_z = float(robot_model.key_qpos[key_id, jnt.qposadr[0] + 2])
                continue
            joint_pos[jnt.name] = robot_model.key_qpos[key_id, jnt.qposadr[0]]
        return joint_pos, base_z

    def _apply_home_keyframe(self) -> None:
        """Apply the 'home' keyframe joint values to all robots, leaving freejoints untouched."""
        for robot_sim in self.robots:
            # Set z spawn height from keyframe while preserving x/y placement and orientation
            if self._home_z is not None:
                freejoint_name = f"robot_floating_base_joint_{robot_sim.robot.index}"
                freejoint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, freejoint_name)
                if freejoint_id >= 0:
                    self.data.qpos[self.model.joint(freejoint_id).qposadr[0] + 2] = self._home_z

            for joint in robot_sim.robot.joints:
                # joint.ros_name is the bare name (e.g. "r_hip_pitch_joint") matching the robot model
                value = self._home_qpos.get(joint.ros_name)
                if value is None:
                    continue
                self.data.qpos[joint.joint_instance.qposadr[0]] = value
                # For position actuators ctrl is the target position — same as the initial qpos
                self.data.ctrl[joint.actuator_instance.id] = value
        mujoco.mj_forward(self.model, self.data)

    def _reset_robots(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        """Reset every robot to the walkready pose at ``(x, y)`` with heading ``yaw``.

        The full base pose is set (position, orientation, zeroed velocity) along
        with the multi-command policy's default (walkready) joint positions and
        their actuator targets, so the robot starts each experiment standing in an
        identical, at-rest state rather than in the sit pose.
        """
        half_yaw = 0.5 * yaw
        base_quat = [math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)]  # wxyz, yaw about z
        for robot_sim in self.robots:
            freejoint_name = f"robot_floating_base_joint_{robot_sim.robot.index}"
            freejoint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, freejoint_name)
            if freejoint_id >= 0:
                qadr = int(self.model.jnt_qposadr[freejoint_id])
                dadr = int(self.model.jnt_dofadr[freejoint_id])
                self.data.qpos[qadr : qadr + 3] = [x, y, self._reset_z if self._reset_z is not None else 0.0]
                self.data.qpos[qadr + 3 : qadr + 7] = base_quat
                self.data.qvel[dadr : dadr + 6] = 0.0

            for joint in robot_sim.robot.joints:
                value = self._reset_qpos.get(joint.ros_name)
                if value is None:
                    continue
                self.data.qpos[joint.joint_instance.qposadr[0]] = value
                self.data.qvel[int(self.model.jnt_dofadr[joint.joint_instance.id])] = 0.0
                self.data.ctrl[joint.actuator_instance.id] = value

    def _generate_default_world(self) -> str:
        template_path = Path(self.package_path) / "xml" / "kid_field.xml"
        output_path = Path(self.package_path) / "xml" / "generated_world.xml"
        with open(template_path) as f:
            template = f.read()
        world_xml = (
            template.replace("{{NUM_ROBOTS}}", "1").replace("{{OFFSET}}", "6.0").replace("{{ROBOT_TYPE}}", "piplus")
        )
        with open(output_path, "w") as f:
            f.write(world_xml)
        return str(output_path)

    def _find_robot_indices(self) -> list[int]:
        """Find all robot instances by looking for bodies named 'robot_base_link_X'."""
        body_names = [self.model.body(i).name for i in range(self.model.nbody)]
        return sorted(
            int(name.split("_")[-1])
            for name in body_names
            if name.startswith("robot_base_link_") and name.split("_")[-1].isdigit()
        )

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
        # Pin dragged bodies to their target every step so they follow the cursor
        # instead of racing with mj_step (mirrors the reset/move_ball early events).
        self.early_events.append({"frequency": 1, "handler": self._apply_drag_targets})

        def render(scene) -> None:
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
        self._add_field_textures(viewer.scene.server)
        self._add_ball_textures(viewer.scene.server)
        self._add_body_drag(viewer.scene)
        viewer.run()

    def _add_field_textures(self, server) -> None:
        """Render textured plane geoms (e.g. the soccer field) as flat images in viser.

        mjviser draws plane geoms as a plain grid, which discards the field texture
        defined in the world XML. We re-add each textured plane as a viser image lying
        flat on the ground so the soccer field markings are visible in the web viewer.
        """
        for geom_id in range(self.model.ngeom):
            if self.model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_PLANE:
                continue
            matid = int(self.model.geom_matid[geom_id])
            if matid < 0:
                continue
            texid = int(self.model.mat_texid[matid, int(mujoco.mjtTextureRole.mjTEXROLE_RGB)])
            if texid < 0 or self.model.tex_type[texid] != mujoco.mjtTexture.mjTEXTURE_2D:
                continue

            image = self._extract_texture_rgb(texid)
            if image is None:
                continue

            # Plane geom size is (x half-extent, y half-extent, grid spacing).
            half_x = float(self.model.geom_size[geom_id, 0])
            half_y = float(self.model.geom_size[geom_id, 1])
            pos = self.model.geom_pos[geom_id]
            geom_name = self.model.geom(geom_id).name or f"plane_{geom_id}"
            # Parent under mjviser's "/fixed_bodies" frame so the image inherits the
            # camera-tracking offset that frame carries; otherwise the texture stays at
            # the world origin and appears glued to the tracked robot's base link.
            server.scene.add_image(
                f"/fixed_bodies/field_textures/{geom_name}",
                image,
                2 * half_x,
                2 * half_y,
                # Lift above the plane to avoid z-fighting/aliasing flicker with the grid.
                position=(float(pos[0]), float(pos[1]), float(pos[2]) + 0.0075),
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
        """Let the user drag any dynamic body (robots, ball) in the world x-y plane.

        mjviser renders each moving body as a batched mesh handle grouped by shared
        geometry (``scene._mesh_groups``); dragging one instance reports which body
        was grabbed via ``event.instance_index``. We resolve that body up to the
        free joint of its kinematic root (a robot's floating base, or the ball
        itself) and drag that whole articulated system as a rigid unit.
        """
        for mesh_group in scene._mesh_groups:
            body_ids = mesh_group.body_ids

            def resolve(event, _body_ids=body_ids) -> tuple[int, int] | None:
                idx = event.instance_index or 0
                # Instances are laid out env-major; a single-env sim keeps idx in range,
                # but modulo keeps us safe if the batched layout ever spans envs.
                body_id = int(_body_ids[idx % len(_body_ids)])
                return self._free_joint_key_for_body(body_id)

            self._register_free_joint_drag(mesh_group.handle, resolve)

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

    def _register_free_joint_drag(self, handle, resolve_key: Callable[[object], tuple[int, int] | None]) -> None:
        """Wire a scene node's left-drag to x-y repositioning of a free joint.

        Follows viser's scene_node_drag example: a left-drag fires start/update/end
        events, and we map the cursor motion onto the ground plane by taking only its
        x-y component. ``resolve_key`` maps a drag-start event to the target free
        joint's (qpos_adr, qvel_adr). The joint is pinned to the cursor inside the sim
        loop (see _apply_drag_targets) so it tracks without racing with mj_step;
        vertical cursor motion is ignored, keeping the object on the ground.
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

    def _apply_drag_targets(self) -> None:
        """Pin each actively dragged free joint to its x-y target, on the ground."""
        # Snapshot: drag callbacks run on viser's thread and may add/remove keys.
        for (qpos_adr, qvel_adr), xy in list(self._drag_targets.items()):
            self.data.qpos[qpos_adr : qpos_adr + 2] = xy
            # Zero the joint's velocity so the dragged body does not drift or topple.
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
        self.time += self.timestep
        self.time_message = Time(seconds=int(self.time), nanoseconds=int(self.time % 1 * 1e9)).to_msg()
        for event_config in self.early_events:
            if self.step_number % event_config["frequency"] == 0:
                event_config["handler"]()
        mujoco.mj_step(self.model, self.data)
        for event_config in self.events:
            if self.step_number % event_config["frequency"] == 0:
                event_config["handler"]()

    def real_time_factor_callback(self, msg: Float32) -> None:
        self.real_time_factor = msg.data / 0.94  # add a small buffer to try to achieve the requested RTF

    def reset_robot_callback(self, request: Empty.Request, response: Empty.Response) -> Empty.Response:
        """Reset every robot to the home keyframe at the origin (x=0, y=0, yaw=0)."""

        def reset() -> None:
            self._reset_robots(0.0, 0.0, 0.0)
            self.early_events.remove(reset_event)

        # Run the state write inside the simulation loop so it does not race with mj_step.
        reset_event = {"frequency": 1, "handler": reset}
        self.early_events.append(reset_event)
        return response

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

    def _select_robot(self, name: str) -> "RobotSimulation | None":
        """Pick the robot a push targets. Matches ``name`` against each robot's
        namespace; falls back to the first robot when nothing matches (e.g. the
        teleop's default ``robot`` value, which is not a sim namespace)."""
        if not self.robots:
            return None
        for robot_sim in self.robots:
            if robot_sim.namespace == name:
                return robot_sim
        return self.robots[0]

    def simulator_push_callback(
        self, request: SimulatorPush.Request, response: SimulatorPush.Response
    ) -> SimulatorPush.Response:
        """Apply an external push to the requested robot's base body."""
        robot_sim = self._select_robot(request.robot)
        if robot_sim is None:
            self.get_logger().warn("Received a push but there is no robot to push.")
            return response
        force = np.array([request.force.x, request.force.y, request.force.z], dtype=float)
        robot_sim.apply_push(force, request.relative)
        return response

    def publish_clock_event(self) -> None:
        clock_msg = Clock()
        clock_msg.clock = self.time_message
        self.clock_publisher.publish(clock_msg)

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
            "joint_states": self.simulation.create_publisher(JointState, _topic("joint_states"), 1),
            "imu": self.simulation.create_publisher(Imu, _topic("imu/data"), 1),
            "camera_proc": self.simulation.create_publisher(Image, _topic("zed/zed_node/rgb/image_rect_color"), 1),
            "camera_info": self.simulation.create_publisher(CameraInfo, _topic("zed/zed_node/rgb/camera_info"), 1),
        }

        self.simulation.create_subscription(JointCommand, _topic("joint_command"), self.joint_command_callback, 1)

    @property
    def domain(self) -> int:
        return self.robot.domain

    @property
    def namespace(self) -> str:
        return self.robot.namespace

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
        js = JointState()
        js.header.stamp = self.simulation.time_message
        js.name = []
        js.position = []
        js.velocity = []
        js.effort = []
        for joint in self.robot.joints:
            js.name.append(joint.ros_name)
            js.position.append(joint.position)
            js.velocity.append(joint.velocity)
            js.effort.append(joint.effort)
        self.node_publishers["joint_states"].publish(js)

    def publish_imu_event(self) -> None:
        imu = Imu()
        imu.header.stamp = self.simulation.time_message
        imu.header.frame_id = self.simulation.imu_frame_id
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = (
            self.robot.sensors.accelerometer.noisy_data
        )

        if imu.linear_acceleration.x == 0 and imu.linear_acceleration.y == 0 and imu.linear_acceleration.z == 0:
            imu.linear_acceleration.z = 0.001

        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = self.robot.sensors.gyro.noisy_data
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = (
            self.robot.sensors.orientation.noisy_data
        )
        self.node_publishers["imu"].publish(imu)

    def publish_camera_event(self) -> None:
        if not self.simulation.camera_active:
            return

        img = Image()
        img.header.stamp = self.simulation.time_message
        img.header.frame_id = self.simulation.camera_optical_frame_id
        img.encoding = "bgra8"
        img.height = self.robot.camera.height
        img.width = self.robot.camera.width
        img.step = 4 * self.robot.camera.width
        img.data = self.robot.camera.render()
        self.node_publishers["camera_proc"].publish(img)

        cam_info = CameraInfo()
        cam_info.header = img.header
        cam_info.height = self.robot.camera.height
        cam_info.width = self.robot.camera.width

        camera = self.robot.camera
        cam_info.distortion_model = "plumb_bob"
        cam_info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        cam_info.k = [camera.fx, 0.0, camera.cx, 0.0, camera.fy, camera.cy, 0.0, 0.0, 1.0]
        cam_info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        cam_info.p = [camera.fx, 0.0, camera.cx, 0.0, 0.0, camera.fy, camera.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.node_publishers["camera_info"].publish(cam_info)

    def apply_push(self, force_vector: np.ndarray, relative: bool, duration: float = 0.5) -> None:
        """Apply an external force to this robot's base body for ``duration`` seconds.

        ``relative=True`` interprets the force in the robot's base frame (as the
        teleop sends it: +x forward, +y left), otherwise in the world frame. The
        force is (re)applied and finally cleared inside the simulation loop so it
        does not race with ``mj_step``.
        """
        force_vector = np.asarray(force_vector, dtype=float)
        if relative:
            rotation_matrix = np.zeros((3, 3), dtype=float)
            mujoco.mju_quat2Mat(rotation_matrix.reshape(9), self.data.xquat[self.robot.base_body_id])
            force_vector = rotation_matrix @ force_vector

        force = np.concatenate([force_vector, np.zeros(3, dtype=float)])
        end_time = self.simulation.time + duration

        def apply_force() -> None:
            if self.simulation.time < end_time:
                self.data.xfrc_applied[self.robot.base_body_id] = force
                return
            # Window over: clear only the force we applied, then unschedule.
            if np.all(self.data.xfrc_applied[self.robot.base_body_id] == force):
                self.data.xfrc_applied[self.robot.base_body_id] = np.zeros(6)
            self.simulation.early_events.remove(push_event)

        push_event = {"frequency": 1, "handler": apply_force}
        self.simulation.early_events.append(push_event)
