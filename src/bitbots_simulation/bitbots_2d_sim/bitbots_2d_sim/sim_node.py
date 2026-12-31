import math
import queue
import threading
import time
from collections import deque
from collections.abc import Callable

import rclpy
from bitbots_mujoco_sim.autoref import Autoref, AutorefConfig, GameStateSnapshot, PlayerPenaltyStatus
from bitbots_mujoco_sim.autoref_broadcaster import (
    DEFAULT_BROADCAST_HOST,
    DEFAULT_BROADCAST_PORT,
    DEFAULT_RETURN_PORT,
    GameControllerBroadcaster,
    GameControllerReturnReceiver,
)
from bitbots_mujoco_sim.game_setup import (
    RobotMetadata,
    build_field_dimensions,
    compute_robot_metadata,
)
from bitbots_mujoco_sim.sim_fakers import (
    RobotFakerAdapter,
    SimFakerManager,
    build_fakers_config_from_node,
    declare_faker_parameters,
)
from bitbots_mujoco_sim.world import load_field_config
from builtin_interfaces.msg import Time as TimeMsg
from game_controller import Command, PlayerPose, Side
from geometry_msgs.msg import PointStamped, Pose, PoseArray, PoseStamped, Twist, Vector3
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float32
from std_srvs.srv import Empty, Trigger
from transforms3d.euler import euler2quat
from visualization_msgs.msg import MarkerArray

from bitbots_2d_sim.markers import build_dynamic_markers, build_field_markers
from bitbots_2d_sim.physics_2d import (
    DEFAULT_CONTACT_MODEL,
    DEFAULT_ROBOT_RADIUS,
    DEFAULT_TIMESTEP,
    Robot2D,
    World2D,
)
from bitbots_msgs.srv import MoveBall

# ZED Mini camera intrinsics matching bitbots_mujoco_sim.camera (without importing mujoco).
CAMERA_WIDTH = 672
CAMERA_HEIGHT = 376
CAMERA_FX = 362.6533508300781
CAMERA_FY = 362.6533508300781

# Publish ground truth & camera_info every 3 steps at 50 Hz -> 16.67 Hz (aligned with MuJoCo).
GROUND_TRUTH_DIVIDER = 3


def _build_camera_info_template(frame_id: str) -> CameraInfo:
    cx = (CAMERA_WIDTH - 1) / 2.0
    cy = (CAMERA_HEIGHT - 1) / 2.0
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.width = CAMERA_WIDTH
    msg.height = CAMERA_HEIGHT
    msg.distortion_model = "plumb_bob"
    msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    msg.k = [CAMERA_FX, 0.0, cx, 0.0, CAMERA_FY, cy, 0.0, 0.0, 1.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [CAMERA_FX, 0.0, cx, 0.0, 0.0, CAMERA_FY, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


def _robot_to_pose(robot: Robot2D) -> Pose:
    pose = Pose()
    pose.position.x = robot.x
    pose.position.y = robot.y
    pose.position.z = robot.z
    q = euler2quat(0.0, 0.0, robot.yaw, axes="sxyz")
    pose.orientation.w = float(q[0])
    pose.orientation.x = float(q[1])
    pose.orientation.y = float(q[2])
    pose.orientation.z = float(q[3])
    return pose


class Sim2DNode(Node):
    """Lightweight pure-Python 2D kinematic simulator ROS 2 node.

    Exposes the same /clock, ground_truth/*, camera_info, fake_motion/*, /reset_ball,
    /move_ball, /whistle_detected, /autoref/* services, and GameController UDP broadcast
    interfaces as bitbots_mujoco_sim in kinematic mode, without MuJoCo or OpenGL.
    """

    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__("sim_2d", enable_logger_service=True, parameter_overrides=parameter_overrides)
        num_robots_spec = str(
            self.declare_parameter(
                "num_robots",
                "1",
                ParameterDescriptor(dynamic_typing=True),
            ).value
        )
        field_name = str(self.declare_parameter("fieldname", "hsl_kid").value)
        self.use_namespace = bool(self.declare_parameter("use_namespace", True).value)
        timestep = float(self.declare_parameter("timestep", DEFAULT_TIMESTEP).value)
        self.real_time_factor = float(self.declare_parameter("real_time_factor", 1.0).value)
        self.camera_optical_frame = str(
            self.declare_parameter("camera_optical_frame", "zed_left_camera_optical_frame").value
        )
        self.publish_markers = bool(self.declare_parameter("publish_markers", False).value)
        self.robot_radius = float(self.declare_parameter("robot_radius", DEFAULT_ROBOT_RADIUS).value)
        self.contact_model = str(self.declare_parameter("contact_model", DEFAULT_CONTACT_MODEL).value)
        declare_faker_parameters(self)

        # Autoref parameters matching bitbots_mujoco_sim.simulation.Simulation
        use_autoref = bool(self.declare_parameter("autoref", True).value)
        autoref_competition = str(self.declare_parameter("autoref_competition", "small_advanced").value)
        self._autoref_auto_start = bool(self.declare_parameter("autoref_auto_start", True).value)
        self._autoref_auto_start_delay = float(self.declare_parameter("autoref_auto_start_delay", 0.0).value)
        if self._autoref_auto_start_delay < 0.0:
            raise ValueError(f"autoref_auto_start_delay must be non-negative, got {self._autoref_auto_start_delay}")
        self._autoref_auto_switch_half = bool(self.declare_parameter("autoref_auto_switch_half", False).value)
        self._autoref_wait_for_robots = bool(self.declare_parameter("autoref_wait_for_robots", True).value)
        broadcast_host = str(self.declare_parameter("autoref_broadcast_host", DEFAULT_BROADCAST_HOST).value)
        broadcast_port = int(self.declare_parameter("autoref_broadcast_port", DEFAULT_BROADCAST_PORT).value)
        return_port = int(self.declare_parameter("autoref_return_port", DEFAULT_RETURN_PORT).value)

        field_cfg = load_field_config(field_name)
        self.world = World2D(
            field_cfg,
            num_robots_spec,
            timestep=timestep,
            robot_radius=self.robot_radius,
            contact_model=self.contact_model,
        )
        self._timestep_ns = round(self.world.timestep * 1e9)
        self._lock = threading.Lock()
        self._running = True

        self._time_msg = TimeMsg()
        self._clock_msg = Clock()

        # Global publishers
        self._clock_pub = self.create_publisher(Clock, "clock", 1)
        self._gt_ball_pub = self.create_publisher(PoseStamped, "ground_truth/ball", 1)
        self._gt_robots_pub = self.create_publisher(PoseArray, "ground_truth/robots", 1)
        self.whistle_publisher = self.create_publisher(TimeMsg, "whistle_detected", 1)
        self._markers_pub = None
        self._field_markers_pub = None
        self._ball_trail: deque[tuple[float, float]] = deque(maxlen=40)
        if self.publish_markers:
            field_qos = QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
            )
            self._field_markers_pub = self.create_publisher(MarkerArray, "sim_2d/field_markers", field_qos)
            self._markers_pub = self.create_publisher(MarkerArray, "sim_2d/markers", 1)
            self._field_markers_pub.publish(build_field_markers(field_cfg, self._time_msg))
            self.create_subscription(PointStamped, "/clicked_point", self._on_clicked_point, 1)

        fakers_config = build_fakers_config_from_node(
            self,
            field_name=field_name,
            use_namespace=self.use_namespace,
            camera_optical_frame=self.camera_optical_frame,
        )

        # Per-robot publishers & subscriptions
        self._robot_gt_pubs = []
        self._robot_cam_info_pubs = []
        self._cam_info_template = _build_camera_info_template(self.camera_optical_frame)
        self._pending_kicks: list[tuple[float, float] | None] = [None] * len(self.world.robots)

        for robot in self.world.robots:
            prefix = f"{robot.namespace}/" if self.use_namespace else ""
            self._robot_gt_pubs.append(self.create_publisher(PoseStamped, f"{prefix}ground_truth/pose", 1))
            self._robot_cam_info_pubs.append(
                self.create_publisher(CameraInfo, f"{prefix}zed/zed_node/rgb/camera_info", 1)
            )
            if not fakers_config.enable_motion:
                idx = robot.index
                self.create_subscription(
                    Twist,
                    f"{prefix}fake_motion/cmd_vel",
                    lambda msg, i=idx: self._on_cmd_vel(i, msg),
                    1,
                )
                self.create_subscription(
                    Vector3,
                    f"{prefix}fake_motion/head_angles",
                    lambda msg, i=idx: self._on_head_angles(i, msg),
                    1,
                )
                self.create_subscription(
                    Vector3,
                    f"{prefix}fake_motion/kick_impulse",
                    lambda msg, i=idx: self._on_kick_impulse(i, msg),
                    1,
                )

        self.fakers: SimFakerManager | None = None
        if fakers_config.any_enabled and self.world.robots:
            adapters = [
                RobotFakerAdapter(
                    index=robot.index,
                    namespace=robot.namespace,
                    camera_info=self._cam_info_template,
                    set_cmd_vel=lambda vx, vy, wz, i=robot.index: self._set_cmd_vel_direct(i, vx, vy, wz),
                    set_head_angles=lambda yaw, pitch, i=robot.index: self._set_head_angles_direct(i, yaw, pitch),
                    apply_kick_impulse=lambda vx, vy, _vz, i=robot.index: self._set_kick_impulse_direct(i, vx, vy),
                )
                for robot in self.world.robots
            ]
            self.fakers = SimFakerManager(self, adapters, fakers_config)

        self.create_subscription(Float32, "real_time_factor", self._on_rtf, 1)
        self.create_service(Empty, "/reset_ball", self._on_reset_ball)
        self.create_service(MoveBall, "/move_ball", self._on_move_ball)

        # Automatic referee state (GameController + Autoreferee)
        self._robot_metadata: list[RobotMetadata] = compute_robot_metadata(
            self.world.teams, field_cfg.length, field_cfg.width
        )
        self._player_to_index: dict[tuple[Side, int], int] = {
            (meta.side, meta.bot_id): idx for idx, meta in enumerate(self._robot_metadata)
        }
        self._index_to_player: dict[int, tuple[Side, int]] = {
            idx: (meta.side, meta.bot_id) for idx, meta in enumerate(self._robot_metadata)
        }
        self._present_players: set[tuple[Side, int]] = set(self._player_to_index.keys())
        self._responded_players: set[tuple[Side, int]] = set()
        self._pending_auto_kickoff_at: float | None = None
        self._autoref_action_queue: queue.Queue[Callable[[Autoref], None]] = queue.Queue()
        self._last_autoref_packet: bytes | None = None
        self._last_autoref_snapshot: GameStateSnapshot | None = None

        self.field_dimensions = None
        self.autoref: Autoref | None = None
        self.autoref_broadcaster: GameControllerBroadcaster | None = None
        self.autoref_return_receiver: GameControllerReturnReceiver | None = None
        if use_autoref:
            self.field_dimensions = build_field_dimensions(
                field_name,
                ball_radius=self.world.ball.radius,
                goal_height=field_cfg.goal_height,
            )
            self.autoref = Autoref(
                self.field_dimensions,
                robot_metadata=self._robot_metadata,
                config=AutorefConfig(competition=autoref_competition),
            )
            self.autoref_broadcaster = GameControllerBroadcaster(host=broadcast_host, port=broadcast_port)
            if self._autoref_wait_for_robots:
                self.autoref_return_receiver = GameControllerReturnReceiver(port=return_port)
            self._register_autoref_services()
            self._update_autoref_snapshot()

    def _set_cmd_vel_direct(self, idx: int, vx: float, vy: float, wz: float) -> None:
        with self._lock:
            self.world.set_robot_cmd_vel(idx, vx, vy, wz)

    def _set_head_angles_direct(self, idx: int, yaw: float, pitch: float) -> None:
        with self._lock:
            self.world.set_robot_head(idx, yaw, pitch)

    def _set_kick_impulse_direct(self, idx: int, vx: float, vy: float) -> None:
        with self._lock:
            self._pending_kicks[idx] = (float(vx), float(vy))

    def _on_cmd_vel(self, idx: int, msg: Twist) -> None:
        self._set_cmd_vel_direct(idx, msg.linear.x, msg.linear.y, msg.angular.z)

    def _on_head_angles(self, idx: int, msg: Vector3) -> None:
        self._set_head_angles_direct(idx, msg.x, msg.y)

    def _on_kick_impulse(self, idx: int, msg: Vector3) -> None:
        self._set_kick_impulse_direct(idx, msg.x, msg.y)

    def _on_rtf(self, msg: Float32) -> None:
        self.real_time_factor = float(msg.data)

    def _on_reset_ball(self, _req: Empty.Request, resp: Empty.Response) -> Empty.Response:
        with self._lock:
            self.world.reset_ball()
            self._ball_trail.clear()
        return resp

    def _on_move_ball(self, req: MoveBall.Request, resp: MoveBall.Response) -> MoveBall.Response:
        with self._lock:
            self.world.move_ball(req.offset.x, req.offset.y)
            self._ball_trail.clear()
        return resp

    def _on_clicked_point(self, msg: PointStamped) -> None:
        with self._lock:
            self.world.set_ball_position(msg.point.x, msg.point.y)
            self._ball_trail.clear()

    def enqueue_autoref_action(self, action: Callable[[Autoref], None]) -> None:
        """Schedule a callback to run on the simulation thread that owns the GameController."""
        self._autoref_action_queue.put(action)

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
            resp.message = f"Timed out waiting for simulation step to apply {service_name}"
            return resp

        applied = result[0]
        resp.success = applied
        resp.message = f"Applied {service_name}" if applied else f"Action {service_name} is not legal in current state"
        if applied:
            self.get_logger().info(f"[Autoref] Service {service_name} applied")
        else:
            self.get_logger().debug(f"[Autoref] Service {service_name} rejected (not legal in current state)")
        return resp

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

    def _poll_robot_responses(self) -> None:
        if self.autoref is None or self.autoref_return_receiver is None:
            return
        team_to_side = {
            self.autoref.config.home_team_number: Side.HOME,
            self.autoref.config.away_team_number: Side.AWAY,
        }
        for team_number, player_number in self.autoref_return_receiver.poll():
            side = team_to_side.get(team_number)
            if side is None:
                continue
            key = (side, player_number)
            if key in self._present_players and key not in self._responded_players:
                self._responded_players.add(key)
                side_name = str(side).removeprefix("Side.")
                self.get_logger().info(
                    f"[Autoref] Robot {side_name} #{player_number} responded to GameController "
                    f"({len(self._responded_players)}/{len(self._present_players)})"
                )

    def _all_robots_responded(self) -> bool:
        return not self._autoref_wait_for_robots or self._present_players.issubset(self._responded_players)

    def _place_player_for_walk_in(self, side: Side, player: int) -> None:
        idx = self._player_to_index.get((side, player))
        if idx is None:
            self.get_logger().warn(f"[Autoref] Cannot place absent player {side} #{player} for walk-in")
            return
        x, y, yaw = self._robot_metadata[idx].walk_in_pose
        if self.autoref is not None and self.autoref.snapshot(true_data=True).home_defends_left_goal:
            x = -x
            y = -y
            yaw = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
        self.world.place_robot(idx, x, y, yaw)
        side_name = str(side).removeprefix("Side.")
        self.get_logger().info(f"[Autoref] PlaceForWalkIn {side_name} #{player} -> ({x:.2f}, {y:.2f}, {yaw:.2f})")

    def _execute_autoref_commands(self, commands: list[Command]) -> None:
        for command in commands:
            if isinstance(command, Command.PlaceBall):
                with self._lock:
                    self.world.place_ball(command.x, command.y, command.z)
                    self._ball_trail.clear()
                self.get_logger().info(f"[Autoref] PlaceBall ({command.x:.2f}, {command.y:.2f}, {command.z:.2f})")
            elif isinstance(command, Command.PlacePlayer):
                idx = self._player_to_index.get((command.side, command.player))
                if idx is None:
                    self.get_logger().warn(f"[Autoref] Cannot place absent player {command.side} #{command.player}")
                else:
                    with self._lock:
                        self.world.place_robot(idx, command.x, command.y, command.theta)
                    side_name = str(command.side).removeprefix("Side.")
                    self.get_logger().info(
                        f"[Autoref] PlacePlayer {side_name} #{command.player} -> "
                        f"({command.x:.2f}, {command.y:.2f}, {command.theta:.2f})"
                    )
            elif isinstance(command, Command.PlaceForWalkIn):
                with self._lock:
                    self._place_player_for_walk_in(command.side, command.player)
            elif isinstance(command, Command.WalkInComplete):
                if self._autoref_auto_start and self.autoref is not None:
                    self._pending_auto_kickoff_at = self.world.time + self._autoref_auto_start_delay
                    if self._autoref_auto_start_delay > 0.0:
                        self.get_logger().info(
                            f"[Autoref] Walk-in complete; scheduling kick-off in {self._autoref_auto_start_delay:.1f}s"
                        )
            elif isinstance(command, Command.Whistle):
                self.whistle_publisher.publish(self._time_msg)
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

    def _handle_autoref_lifecycle(self) -> None:
        if self.autoref is None:
            return
        if self._pending_auto_kickoff_at is not None and self.world.time + 1e-9 >= self._pending_auto_kickoff_at:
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

    def _broadcast_autoref_state(self, *, force: bool = False) -> None:
        if self.autoref is None or self.autoref_broadcaster is None:
            return
        stopped = self._last_autoref_snapshot.stopped if self._last_autoref_snapshot is not None else False
        try:
            self.autoref_broadcaster.maybe_send(self.world.time, self.autoref, stopped=stopped, force=force)
        except OSError as exc:
            self.get_logger().warn(
                f"Failed to broadcast GameController packet to "
                f"{self.autoref_broadcaster.host}:{self.autoref_broadcaster.port}: {exc}",
                throttle_duration_sec=5.0,
            )

    def _step_autoref(
        self,
        ball_pos: tuple[float, float, float],
        player_poses: dict[tuple[Side, int], PlayerPose],
        ball_contacts: list[tuple[Side, int]],
    ) -> None:
        if self.autoref is None:
            return
        self._poll_robot_responses()
        commands = self.autoref.step(
            self.world.timestep,
            ball_pos,
            player_poses,
            ball_contacts=ball_contacts,
        )
        self._execute_autoref_commands(commands)
        state_changed = self._update_autoref_snapshot()
        self._handle_autoref_lifecycle()
        state_changed |= self._update_autoref_snapshot()
        self._broadcast_autoref_state(force=state_changed)

    def step_once(self) -> None:
        self._drain_autoref_actions()

        with self._lock:
            for idx, pending in enumerate(self._pending_kicks):
                if pending is not None:
                    self.world.apply_kick(idx, pending[0], pending[1])
                    self._pending_kicks[idx] = None
            self.world.step()
            step_count = self.world.step_count
            ball_x, ball_y, ball_z = self.world.ball.x, self.world.ball.y, self.world.ball.z
            ball_contacts = [self._index_to_player[i] for i in self.world.last_step_ball_contacts]
            player_poses = {
                self._index_to_player[r.index]: PlayerPose(r.x, r.y, r.yaw, radius=self.robot_radius)
                for r in self.world.robots
            }

        step_ns = step_count * self._timestep_ns
        sec, nanosec = divmod(step_ns, 1_000_000_000)
        self._time_msg.sec = sec
        self._time_msg.nanosec = nanosec
        self._clock_msg.clock = self._time_msg
        self._clock_pub.publish(self._clock_msg)

        if self.autoref is not None:
            self._step_autoref((ball_x, ball_y, ball_z), player_poses, ball_contacts)

        if self.fakers is not None and self.fakers.motion_fakers:
            with self._lock:
                motion_poses_xyzyaw = [(r.x, r.y, r.z, r.yaw) for r in self.world.robots]
            self.fakers.step_motion_planar(step_ns, self._time_msg, motion_poses_xyzyaw)

        if step_count % GROUND_TRUTH_DIVIDER == 0:
            pub_gt_robots = self._gt_robots_pub.get_subscription_count() > 0
            pub_gt_ball = self._gt_ball_pub.get_subscription_count() > 0
            robot_gt_sub = [pub.get_subscription_count() > 0 for pub in self._robot_gt_pubs]
            robot_cam_sub = [pub.get_subscription_count() > 0 for pub in self._robot_cam_info_pubs]
            need_pose_msgs = pub_gt_robots or any(robot_gt_sub)
            pub_markers = self._markers_pub is not None and self._markers_pub.get_subscription_count() > 0

            with self._lock:
                poses_xyzyaw = [(r.x, r.y, r.z, r.yaw) for r in self.world.robots]
                robot_poses = [_robot_to_pose(robot) for robot in self.world.robots] if need_pose_msgs else []
                ball_x, ball_y, ball_z = self.world.ball.x, self.world.ball.y, self.world.ball.z
                ball_vx, ball_vy = self.world.ball.vx, self.world.ball.vy
                if self._markers_pub is not None:
                    if (
                        not self._ball_trail
                        or abs(self._ball_trail[-1][0] - ball_x) + abs(self._ball_trail[-1][1] - ball_y) > 0.01
                    ):
                        self._ball_trail.append((ball_x, ball_y))
                    robots_snapshot = (
                        [
                            Robot2D(
                                index=r.index,
                                x=r.x,
                                y=r.y,
                                yaw=r.yaw,
                                z=r.z,
                                head_yaw=r.head_yaw,
                                head_pitch=r.head_pitch,
                                team_color=r.team_color,
                                bot_id=r.bot_id,
                                is_goalie=r.is_goalie,
                            )
                            for r in self.world.robots
                        ]
                        if pub_markers
                        else []
                    )
                    trail_snapshot = list(self._ball_trail) if pub_markers else []
                else:
                    robots_snapshot = []
                    trail_snapshot = []

            if pub_gt_robots:
                robots_msg = PoseArray()
                robots_msg.header.stamp = self._time_msg
                robots_msg.header.frame_id = "world"
                robots_msg.poses = robot_poses
                self._gt_robots_pub.publish(robots_msg)

            if pub_gt_ball:
                ball_msg = PoseStamped()
                ball_msg.header.stamp = self._time_msg
                ball_msg.header.frame_id = "world"
                ball_msg.pose.position.x = ball_x
                ball_msg.pose.position.y = ball_y
                ball_msg.pose.position.z = ball_z
                ball_msg.pose.orientation.w = 1.0
                self._gt_ball_pub.publish(ball_msg)

            if any(robot_gt_sub) or any(robot_cam_sub):
                self._cam_info_template.header.stamp = self._time_msg
                for idx in range(len(poses_xyzyaw)):
                    if robot_gt_sub[idx]:
                        gt_msg = PoseStamped()
                        gt_msg.header.stamp = self._time_msg
                        gt_msg.header.frame_id = "world"
                        gt_msg.pose = robot_poses[idx]
                        self._robot_gt_pubs[idx].publish(gt_msg)
                    if robot_cam_sub[idx]:
                        self._robot_cam_info_pubs[idx].publish(self._cam_info_template)

            if self.fakers is not None:
                first_half = (
                    bool(self._last_autoref_snapshot.first_half) if self._last_autoref_snapshot is not None else None
                )
                self.fakers.step_perception_and_localization_planar(
                    step_ns,
                    self._time_msg,
                    poses_xyzyaw,
                    (ball_x, ball_y, ball_z),
                    first_half=first_half,
                )

            if pub_markers and self._markers_pub is not None:
                markers = build_dynamic_markers(
                    robots_snapshot,
                    self.world.robot_radius,
                    (ball_x, ball_y, ball_z),
                    (ball_vx, ball_vy),
                    self.world.ball.radius,
                    trail_snapshot,
                    self._time_msg,
                    autoref_snapshot=self._last_autoref_snapshot,
                    hud_y=self.world.outer_half_y + 0.35,
                )
                self._markers_pub.publish(markers)

    def destroy_node(self) -> bool:
        if self.fakers is not None:
            self.fakers.destroy()
            self.fakers = None
        if self.autoref_broadcaster is not None:
            self.autoref_broadcaster.close()
        if self.autoref_return_receiver is not None:
            self.autoref_return_receiver.close()
        return super().destroy_node()

    def run(self) -> None:
        next_wall = time.perf_counter()
        while self._running and rclpy.ok():
            self.step_once()
            rtf = self.real_time_factor
            if rtf > 0.0:
                next_wall += self.world.timestep / rtf
                now = time.perf_counter()
                sleep_s = next_wall - now
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                elif sleep_s < -0.5:
                    # Resync if significantly behind real time so we do not burst-catch-up.
                    next_wall = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Sim2DNode()
    executor = EventsExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.run()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node._running = False
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
